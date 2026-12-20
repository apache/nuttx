/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_i2c.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed to the Apache Software Foundation (ASF) under one or more
 * contributor license agreements.  See the NOTICE file distributed with
 * this work for additional information regarding copyright ownership.  The
 * ASF licenses this file to you under the Apache License, Version 2.0 (the
 * "License"); you may not use this file except in compliance with the
 * License.  You may obtain a copy of the License at
 *
 *   http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
 * License for the specific language governing permissions and limitations
 * under the License.
 *
 ****************************************************************************/

/****************************************************************************
 * The GD32H7 I2C is the "new" GigaDevice I2C IP (it is not the same IP
 * as the GD32F4 I2C).  The bit timing is programmed through the single
 * TIMING register and the transfer itself is driven by the hardware state
 * machine: the address, the direction and the number of bytes are loaded
 * into CTL1 and the hardware generates START, the address phase, the byte
 * count reload and, in automatic end mode, the STOP condition.
 *
 * This driver implements the I2C master interface only.
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/types.h>
#include <inttypes.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <assert.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/arch.h>
#include <nuttx/cache.h>
#include <nuttx/clock.h>
#include <nuttx/irq.h>
#include <nuttx/mutex.h>
#include <nuttx/semaphore.h>
#include <nuttx/i2c/i2c_master.h>

#include <arch/board/board.h>

#include "arm_internal.h"

#include "chip.h"
#include "gd32h7_clockconfig.h"
#include "gd32h7_dma.h"
#include "gd32h7_gpio.h"
#include "gd32h7_i2c.h"
#include "hardware/gd32h7_rcu.h"

#if defined(CONFIG_GD32H7_I2C0) || defined(CONFIG_GD32H7_I2C1) || \
    defined(CONFIG_GD32H7_I2C2) || defined(CONFIG_GD32H7_I2C3)

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Timeout for a complete transfer */

#ifndef CONFIG_GD32H7_I2C_TIMEOSEC
#  define CONFIG_GD32H7_I2C_TIMEOSEC   (0)
#endif

#ifndef CONFIG_GD32H7_I2C_TIMEOMS
#  define CONFIG_GD32H7_I2C_TIMEOMS    (500)
#endif

/* CONFIG_GD32H7_I2C_TIMEOTICKS overrides the seconds/milliseconds pair
 * only when non-zero (its Kconfig default is 0); otherwise the timeout is
 * derived from the seconds/milliseconds values.  Note the Kconfig symbol is
 * always defined, so a plain #ifndef would leave it at the useless 0.
 */

#if CONFIG_GD32H7_I2C_TIMEOTICKS != 0
#  define I2C_TIMEOUT_TICKS  CONFIG_GD32H7_I2C_TIMEOTICKS
#else
#  define I2C_TIMEOUT_TICKS \
     (SEC2TICK(CONFIG_GD32H7_I2C_TIMEOSEC) + \
      MSEC2TICK(CONFIG_GD32H7_I2C_TIMEOMS))
#endif

/* Timeout, in loop counts, used while waiting for the bus to become idle */

#define I2C_BUSY_TIMEOUT      (100000)

/* GPIO configuration used to bit-bang the bus in gd32_i2c_reset() */

#define I2C_OUTPUT            (GPIO_CFG_MODE_OUTPUT | GPIO_CFG_PUPD_NONE | \
                               GPIO_CFG_OD | GPIO_CFG_SPEED_12MHZ | \
                               GPIO_CFG_OUTPUT_SET)

#define MKI2C_OUTPUT(p)       (((p) & (GPIO_CFG_PORT_MASK | \
                                       GPIO_CFG_PIN_MASK)) | I2C_OUTPUT)

/* The interrupts that are used by this driver */

#define I2C_INT_MASK          (I2C_CTL0_TIE | I2C_CTL0_RBNEIE | \
                               I2C_CTL0_NACKIE | I2C_CTL0_STPDETIE | \
                               I2C_CTL0_TCIE | I2C_CTL0_ERRIE)

/* The data interrupts, which the DMA replaces */

#define I2C_INT_DATA          (I2C_CTL0_TIE | I2C_CTL0_RBNEIE)

/* DMA.  A message uses a DMA channel when it is at least
 * CONFIG_GD32H7_I2C_DMA_THRESHOLD bytes long and its buffer is reachable by
 * the DMA (not in the TCMs).  The shorter messages, such as the register
 * address of a memory, are moved by the interrupt handler.
 */

#ifdef CONFIG_GD32H7_I2C_DMA
#  define I2C_DMA_CTL_RX      (DMA_CHCTL_TM_P2M | DMA_CHCTL_MNAGA | \
                               DMA_CHCTL_PWIDTH_8BIT | \
                               DMA_CHCTL_MWIDTH_8BIT | DMA_CHCTL_PRIO_HIGH)
#  define I2C_DMA_CTL_TX      (DMA_CHCTL_TM_M2P | DMA_CHCTL_MNAGA | \
                               DMA_CHCTL_PWIDTH_8BIT | \
                               DMA_CHCTL_MWIDTH_8BIT | DMA_CHCTL_PRIO_HIGH)

/* Bound, in microseconds, of the wait for the last received byte to move
 * from RDATA to memory once the I2C reports the end of the message.
 */

#  define I2C_DMA_DRAIN_US    (100)
#endif

/* Bit timing.  The kernel clock of every I2C is CK_APB1, as in the
 * GigaDevice examples, which program PSC = 3, SCLDELY = 9 and SDADELY = 0
 * at 150 MHz.  The prescaler is the smallest one that keeps the prescaled
 * clock at or below I2C_PRESC_FREQ_MAX and SCLH/SCLL within 8 bits.  The
 * data setup time (SCLDELY) is computed from the minimum tSU;DAT of the
 * mode (250 ns standard, 100 ns fast, 50 ns fast plus); the data hold time
 * (SDADELY) is zero, as in the examples.
 */

#define I2C_PRESC_FREQ_MAX    (40000000)
#define I2C_SDADELY_VALUE     (0)

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* Interrupt state */

enum gd32_intstate_e
{
  INTSTATE_IDLE = 0,      /* No I2C activity */
  INTSTATE_WAITING,       /* Waiting for a transfer to complete */
  INTSTATE_DONE           /* Interrupt activity complete */
};

/* I2C hardware configuration */

struct gd32_i2c_config_s
{
  uint32_t i2c_base;      /* I2C base address */
  uint32_t clk_freq;      /* Frequency of the I2C source clock */
  uint32_t scl_pin;       /* GPIO configuration of SCL */
  uint32_t sda_pin;       /* GPIO configuration of SDA */
  uint32_t rcu_en;        /* RCU clock enable bit */
  uint32_t rcu_rst;       /* RCU reset bit */
#ifndef CONFIG_I2C_POLLED
  int      event_irq;     /* Event IRQ number */
  int      error_irq;     /* Error IRQ number */
#endif
#ifdef CONFIG_GD32H7_I2C_DMA
  uint8_t  dmareq_rx;     /* DMAMUX request of the receiver */
  uint8_t  dmareq_tx;     /* DMAMUX request of the transmitter */
#endif
};

/* I2C device state */

struct gd32_i2c_priv_s
{
  const struct i2c_ops_s *ops;           /* Standard I2C operations */
  const struct gd32_i2c_config_s *config;

  int      refs;                         /* Reference count */
  mutex_t  lock;                         /* Mutual exclusion mutex */
#ifndef CONFIG_I2C_POLLED
  sem_t    sem_isr;                      /* Interrupt wait semaphore */
#endif
  volatile uint8_t intstate;             /* Interrupt handshake */

  uint32_t frequency;                    /* Current bus frequency */

  struct i2c_msg_s *msgv;                /* Message vector */
  int      msgc;                         /* Number of messages */
  int      msgid;                        /* Index of the current message */

  uint8_t *ptr;                          /* Current buffer position */
  int      dcnt;                         /* Bytes left in the message.  When
                                          * the DMA moves the data, bytes
                                          * not yet given to BYTENUM */
  volatile int result;                   /* Result of the transfer */

#ifdef CONFIG_GD32H7_I2C_DMA
  DMA_HANDLE rxdma;                      /* Receive DMA channel */
  DMA_HANDLE txdma;                      /* Transmit DMA channel */
  DMA_HANDLE dma;                        /* Channel of the current message,
                                          * NULL when it is moved by the
                                          * interrupt handler */
#endif
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static inline uint32_t gd32_i2c_getreg(struct gd32_i2c_priv_s *priv,
                                       uint32_t offset);
static inline void gd32_i2c_putreg(struct gd32_i2c_priv_s *priv,
                                   uint32_t offset, uint32_t value);
static inline void gd32_i2c_modifyreg(struct gd32_i2c_priv_s *priv,
                                      uint32_t offset, uint32_t setbits,
                                      uint32_t clrbits);

static clock_t gd32_i2c_timeout(struct gd32_i2c_priv_s *priv);
static int  gd32_i2c_sem_waitdone(struct gd32_i2c_priv_s *priv);
static int  gd32_i2c_sem_waitidle(struct gd32_i2c_priv_s *priv);

static void gd32_i2c_setclock(struct gd32_i2c_priv_s *priv,
                              uint32_t frequency);
static void gd32_i2c_setbytenum(struct gd32_i2c_priv_s *priv);
static void gd32_i2c_msgmode(struct gd32_i2c_priv_s *priv);
static void gd32_i2c_startmsg(struct gd32_i2c_priv_s *priv);
static void gd32_i2c_finish(struct gd32_i2c_priv_s *priv, int result);

#ifdef CONFIG_GD32H7_I2C_DMA
static bool gd32_i2c_dma_usable(struct gd32_i2c_priv_s *priv,
                                const struct i2c_msg_s *msg);
static void gd32_i2c_dma_end(struct gd32_i2c_priv_s *priv);
static void gd32_i2c_dma_callback(DMA_HANDLE handle, uint8_t status,
                                  void *arg);
#endif

static int  gd32_i2c_isr_process(struct gd32_i2c_priv_s *priv);
#ifndef CONFIG_I2C_POLLED
static int  gd32_i2c_isr(int irq, void *context, void *arg);
#endif

static int  gd32_i2c_init(struct gd32_i2c_priv_s *priv);
static int  gd32_i2c_deinit(struct gd32_i2c_priv_s *priv);

static int  gd32_i2c_transfer(struct i2c_master_s *dev,
                              struct i2c_msg_s *msgs, int count);
#ifdef CONFIG_I2C_RESET
static int  gd32_i2c_reset(struct i2c_master_s *dev);
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct i2c_ops_s g_i2c_ops =
{
  .transfer = gd32_i2c_transfer,
#ifdef CONFIG_I2C_RESET
  .reset    = gd32_i2c_reset,
#endif
};

#ifdef CONFIG_GD32H7_I2C0
static const struct gd32_i2c_config_s g_i2c0_config =
{
  .i2c_base   = GD32H7_I2C0_BASE,
  .clk_freq   = BOARD_PCLK1_FREQUENCY,  /* CK_APB1 kernel clock */
  .scl_pin    = GPIO_I2C0_SCL,
  .sda_pin    = GPIO_I2C0_SDA,
  .rcu_en     = RCU_APB1EN_I2C0EN,
  .rcu_rst    = RCU_APB1RST_I2C0RST,
#ifndef CONFIG_I2C_POLLED
  .event_irq  = GD32H7_IRQ_I2C0_EV,
  .error_irq  = GD32H7_IRQ_I2C0_ER,
#endif
#ifdef CONFIG_GD32H7_I2C_DMA
  .dmareq_rx  = DMAMUX_REQ_I2C0_RX,
  .dmareq_tx  = DMAMUX_REQ_I2C0_TX,
#endif
};

static struct gd32_i2c_priv_s g_i2c0_priv =
{
  .ops        = &g_i2c_ops,
  .config     = &g_i2c0_config,
  .refs       = 0,
  .lock       = NXMUTEX_INITIALIZER,
#ifndef CONFIG_I2C_POLLED
  .sem_isr    = SEM_INITIALIZER(0),
#endif
  .intstate   = INTSTATE_IDLE,
  .msgv       = NULL,
  .msgc       = 0,
  .msgid      = 0,
  .ptr        = NULL,
  .dcnt       = 0,
  .result     = OK,
};
#endif

#ifdef CONFIG_GD32H7_I2C1
static const struct gd32_i2c_config_s g_i2c1_config =
{
  .i2c_base   = GD32H7_I2C1_BASE,
  .clk_freq   = BOARD_PCLK1_FREQUENCY,  /* CK_APB1 kernel clock */
  .scl_pin    = GPIO_I2C1_SCL,
  .sda_pin    = GPIO_I2C1_SDA,
  .rcu_en     = RCU_APB1EN_I2C1EN,
  .rcu_rst    = RCU_APB1RST_I2C1RST,
#ifndef CONFIG_I2C_POLLED
  .event_irq  = GD32H7_IRQ_I2C1_EV,
  .error_irq  = GD32H7_IRQ_I2C1_ER,
#endif
#ifdef CONFIG_GD32H7_I2C_DMA
  .dmareq_rx  = DMAMUX_REQ_I2C1_RX,
  .dmareq_tx  = DMAMUX_REQ_I2C1_TX,
#endif
};

static struct gd32_i2c_priv_s g_i2c1_priv =
{
  .ops        = &g_i2c_ops,
  .config     = &g_i2c1_config,
  .refs       = 0,
  .lock       = NXMUTEX_INITIALIZER,
#ifndef CONFIG_I2C_POLLED
  .sem_isr    = SEM_INITIALIZER(0),
#endif
  .intstate   = INTSTATE_IDLE,
  .msgv       = NULL,
  .msgc       = 0,
  .msgid      = 0,
  .ptr        = NULL,
  .dcnt       = 0,
  .result     = OK,
};
#endif

#ifdef CONFIG_GD32H7_I2C2
static const struct gd32_i2c_config_s g_i2c2_config =
{
  .i2c_base   = GD32H7_I2C2_BASE,
  .clk_freq   = BOARD_PCLK1_FREQUENCY,  /* CK_APB1 kernel clock */
  .scl_pin    = GPIO_I2C2_SCL,
  .sda_pin    = GPIO_I2C2_SDA,
  .rcu_en     = RCU_APB1EN_I2C2EN,
  .rcu_rst    = RCU_APB1RST_I2C2RST,
#ifndef CONFIG_I2C_POLLED
  .event_irq  = GD32H7_IRQ_I2C2_EV,
  .error_irq  = GD32H7_IRQ_I2C2_ER,
#endif
#ifdef CONFIG_GD32H7_I2C_DMA
  .dmareq_rx  = DMAMUX_REQ_I2C2_RX,
  .dmareq_tx  = DMAMUX_REQ_I2C2_TX,
#endif
};

static struct gd32_i2c_priv_s g_i2c2_priv =
{
  .ops        = &g_i2c_ops,
  .config     = &g_i2c2_config,
  .refs       = 0,
  .lock       = NXMUTEX_INITIALIZER,
#ifndef CONFIG_I2C_POLLED
  .sem_isr    = SEM_INITIALIZER(0),
#endif
  .intstate   = INTSTATE_IDLE,
  .msgv       = NULL,
  .msgc       = 0,
  .msgid      = 0,
  .ptr        = NULL,
  .dcnt       = 0,
  .result     = OK,
};
#endif

#ifdef CONFIG_GD32H7_I2C3
static const struct gd32_i2c_config_s g_i2c3_config =
{
  .i2c_base   = GD32H7_I2C3_BASE,
  .clk_freq   = BOARD_PCLK1_FREQUENCY,  /* CK_APB1 kernel clock */
  .scl_pin    = GPIO_I2C3_SCL,
  .sda_pin    = GPIO_I2C3_SDA,
  .rcu_en     = RCU_APB1EN_I2C3EN,
  .rcu_rst    = RCU_APB1RST_I2C3RST,
#ifndef CONFIG_I2C_POLLED
  .event_irq  = GD32H7_IRQ_I2C3_EV,
  .error_irq  = GD32H7_IRQ_I2C3_ER,
#endif
#ifdef CONFIG_GD32H7_I2C_DMA
  .dmareq_rx  = DMAMUX_REQ_I2C3_RX,
  .dmareq_tx  = DMAMUX_REQ_I2C3_TX,
#endif
};

static struct gd32_i2c_priv_s g_i2c3_priv =
{
  .ops        = &g_i2c_ops,
  .config     = &g_i2c3_config,
  .refs       = 0,
  .lock       = NXMUTEX_INITIALIZER,
#ifndef CONFIG_I2C_POLLED
  .sem_isr    = SEM_INITIALIZER(0),
#endif
  .intstate   = INTSTATE_IDLE,
  .msgv       = NULL,
  .msgc       = 0,
  .msgid      = 0,
  .ptr        = NULL,
  .dcnt       = 0,
  .result     = OK,
};
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_i2c_getreg
 *
 * Description:
 *   Get a 32-bit register value by offset
 *
 ****************************************************************************/

static inline uint32_t gd32_i2c_getreg(struct gd32_i2c_priv_s *priv,
                                       uint32_t offset)
{
  return getreg32(priv->config->i2c_base + offset);
}

/****************************************************************************
 * Name: gd32_i2c_putreg
 *
 * Description:
 *   Put a 32-bit register value by offset
 *
 ****************************************************************************/

static inline void gd32_i2c_putreg(struct gd32_i2c_priv_s *priv,
                                   uint32_t offset, uint32_t value)
{
  putreg32(value, priv->config->i2c_base + offset);
}

/****************************************************************************
 * Name: gd32_i2c_modifyreg
 *
 * Description:
 *   Modify a 32-bit register value by offset
 *
 ****************************************************************************/

static inline void gd32_i2c_modifyreg(struct gd32_i2c_priv_s *priv,
                                      uint32_t offset, uint32_t setbits,
                                      uint32_t clrbits)
{
  modifyreg32(priv->config->i2c_base + offset, clrbits, setbits);
}

/****************************************************************************
 * Name: gd32_i2c_timeout
 *
 * Description:
 *   Return the timeout of the transfer in progress: the configured timeout,
 *   which covers the START condition and the clock stretching, plus twice
 *   the time that the bytes of every message take on the bus (nine bits per
 *   byte, the address byte included) at the programmed frequency.  A fixed
 *   timeout would fail a long read, such as a whole EEPROM, at a low
 *   frequency.
 *
 ****************************************************************************/

static clock_t gd32_i2c_timeout(struct gd32_i2c_priv_s *priv)
{
  uint64_t bits = 0;
  uint32_t frequency;
  int i;

  for (i = 0; i < priv->msgc; i++)
    {
      bits += ((uint64_t)priv->msgv[i].length + 1) * 9;
    }

  frequency = priv->frequency != 0 ? priv->frequency : 100000;

  return I2C_TIMEOUT_TICKS +
         USEC2TICK(2 * bits * USEC_PER_SEC / frequency);
}

/****************************************************************************
 * Name: gd32_i2c_sem_waitdone
 *
 * Description:
 *   Wait for the transfer that is in progress to complete.  In the polled
 *   configuration the state machine is driven from this function.
 *
 * Returned Value:
 *   Zero (OK) if the transfer completed; a negated errno value on a
 *   timeout.
 *
 ****************************************************************************/

#ifndef CONFIG_I2C_POLLED
static int gd32_i2c_sem_waitdone(struct gd32_i2c_priv_s *priv)
{
  irqstate_t flags;
  int ret;

  flags = enter_critical_section();

  /* Signal the interrupt handler that we are waiting.  Interrupts are
   * currently disabled but will be re-enabled while
   * nxsem_tickwait_uninterruptible() sleeps.  Only arm the wait if the ISR
   * has not already completed the transfer between startmsg() and here --
   * otherwise WAITING would clobber a DONE that was already posted and the
   * wait would block until the timeout.
   */

  ret = OK;
  if (priv->intstate != INTSTATE_DONE)
    {
      priv->intstate = INTSTATE_WAITING;

      do
        {
          ret = nxsem_tickwait_uninterruptible(&priv->sem_isr,
                                               gd32_i2c_timeout(priv));
          if (ret < 0)
            {
              /* Break out of the loop on irrecoverable errors */

              break;
            }
        }
      while (priv->intstate != INTSTATE_DONE);
    }

  /* Disable the I2C interrupts */

  gd32_i2c_modifyreg(priv, GD32H7_I2C_CTL0_OFFSET, 0, I2C_INT_MASK);

  priv->intstate = INTSTATE_IDLE;
  leave_critical_section(flags);

  return ret;
}
#else
static int gd32_i2c_sem_waitdone(struct gd32_i2c_priv_s *priv)
{
  clock_t timeout;
  clock_t start;
  clock_t elapsed;

  timeout  = gd32_i2c_timeout(priv);
  start    = clock_systime_ticks();
  priv->intstate = INTSTATE_WAITING;

  do
    {
      /* Poll by simply calling the interrupt handler.  A short pause keeps
       * the polling from hammering the status register faster than the bus
       * can advance between events.
       */

      gd32_i2c_isr_process(priv);
      up_udelay(2);

      elapsed = clock_systime_ticks() - start;
    }
  while (priv->intstate != INTSTATE_DONE && elapsed < timeout);

  /* Disable the I2C interrupt sources */

  gd32_i2c_modifyreg(priv, GD32H7_I2C_CTL0_OFFSET, 0, I2C_INT_MASK);

  if (priv->intstate != INTSTATE_DONE)
    {
      priv->intstate = INTSTATE_IDLE;
      return -ETIMEDOUT;
    }

  priv->intstate = INTSTATE_IDLE;
  return OK;
}
#endif

/****************************************************************************
 * Name: gd32_i2c_sem_waitidle
 *
 * Description:
 *   Wait until the I2C bus is no longer busy
 *
 * Returned Value:
 *   Zero (OK) on success; -EBUSY if the bus never becomes idle
 *
 ****************************************************************************/

static int gd32_i2c_sem_waitidle(struct gd32_i2c_priv_s *priv)
{
  uint32_t timeout;

  for (timeout = 0; timeout < I2C_BUSY_TIMEOUT; timeout++)
    {
      if ((gd32_i2c_getreg(priv, GD32H7_I2C_STAT_OFFSET) &
           I2C_STAT_I2CBSY) == 0)
        {
          return OK;
        }
    }

  i2cerr("ERROR: The I2C bus is busy\n");
  return -EBUSY;
}

/****************************************************************************
 * Name: gd32_i2c_setclock
 *
 * Description:
 *   Set the I2C bit timing for the requested SCL frequency.
 *
 *   The SCL period is:
 *
 *     tSCL = (SCLL + 1 + SCLH + 1) x (PSC + 1) / fI2CCLK
 *
 *   A duty cycle of 50% is used in standard mode and of 33% (SCL high) in
 *   the fast and fast plus modes.
 *
 ****************************************************************************/

static void gd32_i2c_setclock(struct gd32_i2c_priv_s *priv,
                              uint32_t frequency)
{
  uint32_t i2cclk;
  uint32_t cycles;
  uint32_t regval;
  uint32_t sclh = 0;
  uint32_t scll = 0;
  uint32_t scldely;
  uint32_t tsu_ns;
  uint32_t psc;

  /* Has the frequency changed? */

  if (frequency == priv->frequency || frequency == 0)
    {
      return;
    }

  i2cclk = priv->config->clk_freq;

  /* Find the smallest prescaler that keeps SCLL and SCLH in range, but never
   * below the one that bounds the prescaled clock to I2C_PRESC_FREQ_MAX.
   */

  psc = 0;
  if (i2cclk > I2C_PRESC_FREQ_MAX)
    {
      psc = (i2cclk + I2C_PRESC_FREQ_MAX - 1) / I2C_PRESC_FREQ_MAX - 1;
    }

  for (; psc < 16; psc++)
    {
      cycles = (i2cclk / (psc + 1)) / frequency;

      if (cycles < 4)
        {
          /* The requested frequency is too high for this source clock */

          break;
        }

      if (frequency > 100000)
        {
          sclh = cycles / 3;
        }
      else
        {
          sclh = cycles / 2;
        }

      scll = cycles - sclh;

      /* The register fields hold the period minus one */

      sclh = (sclh > 0) ? sclh - 1 : 0;
      scll = (scll > 0) ? scll - 1 : 0;

      if (sclh <= 255 && scll <= 255)
        {
          break;
        }
    }

  if (psc > 15)
    {
      psc  = 15;
      sclh = 255;
      scll = 255;
    }

  /* Data setup time in prescaled clock ticks, rounded up */

  if (frequency > 400000)
    {
      tsu_ns = 50;
    }
  else if (frequency > 100000)
    {
      tsu_ns = 100;
    }
  else
    {
      tsu_ns = 250;
    }

  scldely = (uint32_t)(((uint64_t)tsu_ns * (i2cclk / (psc + 1)) +
                        999999999) / 1000000000);
  scldely = (scldely > 0) ? scldely - 1 : 0;
  if (scldely > 15)
    {
      scldely = 15;
    }

  regval = I2C_TIMING_PSC(psc) |
           I2C_TIMING_SCLDELY(scldely) |
           I2C_TIMING_SDADELY(I2C_SDADELY_VALUE) |
           I2C_TIMING_SCLH(sclh) |
           I2C_TIMING_SCLL(scll);

  /* The TIMING register can only be written while the peripheral is
   * disabled.
   */

  gd32_i2c_modifyreg(priv, GD32H7_I2C_CTL0_OFFSET, 0, I2C_CTL0_I2CEN);
  gd32_i2c_putreg(priv, GD32H7_I2C_TIMING_OFFSET, regval);
  gd32_i2c_modifyreg(priv, GD32H7_I2C_CTL0_OFFSET, I2C_CTL0_I2CEN, 0);

  i2cinfo("Frequency %" PRIu32 " Hz: TIMING=%08" PRIx32 "\n",
          frequency, regval);

  priv->frequency = frequency;
}

/****************************************************************************
 * Name: gd32_i2c_nostart_next
 *
 * Description:
 *   Check if the message that follows the current one continues the same
 *   transfer without a (repeated) START condition.
 *
 ****************************************************************************/

static bool gd32_i2c_nostart_next(struct gd32_i2c_priv_s *priv)
{
  if (priv->msgid + 1 >= priv->msgc)
    {
      return false;
    }

  return (priv->msgv[priv->msgid + 1].flags & I2C_M_NOSTART) != 0;
}

/****************************************************************************
 * Name: gd32_i2c_setbytenum
 *
 * Description:
 *   Program the number of bytes of the next chunk of the current message
 *   and select the reload or the automatic end mode.
 *
 *   A message that is longer than 255 bytes, or that is continued by a
 *   message with the I2C_M_NOSTART flag, is transferred in reload mode: a
 *   TCR interrupt is generated after each chunk.
 *
 ****************************************************************************/

static void gd32_i2c_setbytenum(struct gd32_i2c_priv_s *priv)
{
  uint32_t regval;
  uint32_t bytenum;
  bool reload;
  bool last;

  bytenum = (priv->dcnt > I2C_BYTENUM_MAX) ? I2C_BYTENUM_MAX : priv->dcnt;
  reload  = (priv->dcnt > I2C_BYTENUM_MAX) || gd32_i2c_nostart_next(priv);
  last    = (priv->msgid == priv->msgc - 1);

  regval  = gd32_i2c_getreg(priv, GD32H7_I2C_CTL1_OFFSET);
  regval &= ~(I2C_CTL1_BYTENUM_MASK | I2C_CTL1_RELOAD | I2C_CTL1_AUTOEND);
  regval |= I2C_CTL1_BYTENUM(bytenum);

  if (reload)
    {
      regval |= I2C_CTL1_RELOAD;
    }
  else if (last)
    {
      /* The hardware generates the STOP condition when the last byte of the
       * last message has been transferred.
       */

      regval |= I2C_CTL1_AUTOEND;
    }

  gd32_i2c_putreg(priv, GD32H7_I2C_CTL1_OFFSET, regval);

#ifdef CONFIG_GD32H7_I2C_DMA
  /* The DMA moves the data: count the bytes as given to the hardware */

  if (priv->dma != NULL)
    {
      priv->dcnt -= bytenum;
    }
#endif
}

/****************************************************************************
 * Name: gd32_i2c_msgmode
 *
 * Description:
 *   Select how the data of the message that priv->msgid refers to is
 *   moved: by a DMA channel or by the interrupt handler.  Enable the
 *   interrupts of that mode.
 *
 ****************************************************************************/

static void gd32_i2c_msgmode(struct gd32_i2c_priv_s *priv)
{
  uint32_t ints = I2C_INT_MASK;

#ifdef CONFIG_GD32H7_I2C_DMA
  struct i2c_msg_s *msg = &priv->msgv[priv->msgid];
  struct gd32_dma_config_s cfg;
  DMA_HANDLE dma;
  uintptr_t addr = (uintptr_t)msg->buffer;
  bool read = (msg->flags & I2C_M_READ) != 0;

  if (gd32_i2c_dma_usable(priv, msg))
    {
      dma       = read ? priv->rxdma : priv->txdma;
      cfg.paddr = priv->config->i2c_base +
                  (read ? GD32H7_I2C_RDATA_OFFSET : GD32H7_I2C_TDATA_OFFSET);
      cfg.maddr = addr;
      cfg.ndata = msg->length;
      cfg.ctl   = read ? I2C_DMA_CTL_RX : I2C_DMA_CTL_TX;
      cfg.fctl  = 0;

      if (!read)
        {
          up_clean_dcache(addr, addr + msg->length);
        }

      if (gd32_dma_setup(dma, &cfg) == OK)
        {
          priv->dma = dma;
          gd32_dma_start(dma, gd32_i2c_dma_callback, priv, false);
          gd32_i2c_modifyreg(priv, GD32H7_I2C_CTL0_OFFSET,
                             read ? I2C_CTL0_DENR : I2C_CTL0_DENT, 0);
          ints &= ~I2C_INT_DATA;
        }
    }
#endif

  gd32_i2c_modifyreg(priv, GD32H7_I2C_CTL0_OFFSET, ints,
                     I2C_INT_MASK & ~ints);
}

/****************************************************************************
 * Name: gd32_i2c_startmsg
 *
 * Description:
 *   Start the message that priv->msgid refers to: program the slave
 *   address, the direction and the byte count, and request a START (or a
 *   repeated START) condition.
 *
 ****************************************************************************/

static void gd32_i2c_startmsg(struct gd32_i2c_priv_s *priv)
{
  struct i2c_msg_s *msg = &priv->msgv[priv->msgid];
  uint32_t regval;

  priv->ptr  = msg->buffer;
  priv->dcnt = msg->length;

  /* Set the slave address and the transfer direction */

  regval = gd32_i2c_getreg(priv, GD32H7_I2C_CTL1_OFFSET);
  regval &= ~(I2C_CTL1_SADDRESS_MASK | I2C_CTL1_TRDIR | I2C_CTL1_ADD10EN |
              I2C_CTL1_HEAD10R | I2C_CTL1_BYTENUM_MASK | I2C_CTL1_RELOAD |
              I2C_CTL1_AUTOEND);

  if ((msg->flags & I2C_M_TEN) != 0)
    {
      regval |= I2C_CTL1_SADDRESS(msg->addr & 0x3ff);
      regval |= I2C_CTL1_ADD10EN;
    }
  else
    {
      regval |= I2C_CTL1_SADDRESS((msg->addr & 0x7f) << 1);
    }

  if ((msg->flags & I2C_M_READ) != 0)
    {
      regval |= I2C_CTL1_TRDIR_READ;
    }

  gd32_i2c_putreg(priv, GD32H7_I2C_CTL1_OFFSET, regval);

  /* Select the DMA or the interrupt handler and enable the interrupts.  The
   * START condition is not requested yet, so no interrupt can happen.
   */

  gd32_i2c_msgmode(priv);

  /* Program the byte count and the reload/automatic end mode */

  gd32_i2c_setbytenum(priv);

  /* Request the START condition */

  gd32_i2c_modifyreg(priv, GD32H7_I2C_CTL1_OFFSET, I2C_CTL1_START, 0);
}

/****************************************************************************
 * Name: gd32_i2c_finish
 *
 * Description:
 *   Terminate the transfer: save the result, disable the interrupts and
 *   wake up the waiting thread.
 *
 ****************************************************************************/

static void gd32_i2c_finish(struct gd32_i2c_priv_s *priv, int result)
{
  priv->result = result;

  /* Disable all of the interrupt sources */

  gd32_i2c_modifyreg(priv, GD32H7_I2C_CTL0_OFFSET, 0, I2C_INT_MASK);

#ifdef CONFIG_GD32H7_I2C_DMA
  gd32_i2c_dma_end(priv);
#endif

  priv->intstate = INTSTATE_DONE;

#ifndef CONFIG_I2C_POLLED
  nxsem_post(&priv->sem_isr);
#endif
}

#ifdef CONFIG_GD32H7_I2C_DMA
/****************************************************************************
 * Name: gd32_i2c_dma_usable
 *
 * Description:
 *   Check if the DMA can move the data of a message.  The data to send
 *   must not be in the SDRAM (see gd32_dma_narrow_read_ok()).
 *
 ****************************************************************************/

static bool gd32_i2c_dma_usable(struct gd32_i2c_priv_s *priv,
                                const struct i2c_msg_s *msg)
{
  uintptr_t addr = (uintptr_t)msg->buffer;
  bool read = (msg->flags & I2C_M_READ) != 0;

  if ((read ? priv->rxdma : priv->txdma) == NULL ||
      msg->length < CONFIG_GD32H7_I2C_DMA_THRESHOLD ||
      msg->length > 65535 || !gd32_dma_capable(addr, msg->length) ||
      (!read && !gd32_dma_narrow_read_ok(addr, msg->length)))
    {
      return false;
    }

#if defined(CONFIG_ARCH_DCACHE) && !defined(CONFIG_ARCH_DCACHE_WRITETHROUGH)
  /* With a write-back cache, invalidating a line that the buffer shares
   * with other data would lose the dirty data of the neighbours.
   */

  if (read && ((addr | msg->length) &
               (up_get_dcache_linesize() - 1)) != 0)
    {
      return false;
    }
#endif

  return true;
}

/****************************************************************************
 * Name: gd32_i2c_dma_end
 *
 * Description:
 *   Stop the DMA channel of the current message, if any.  When the message
 *   was received successfully, wait for the last byte to reach memory and
 *   discard the stale cache lines of the buffer.
 *
 ****************************************************************************/

static void gd32_i2c_dma_end(struct gd32_i2c_priv_s *priv)
{
  struct i2c_msg_s *msg;
  uintptr_t addr;
  int i;

  if (priv->dma == NULL)
    {
      return;
    }

  msg  = &priv->msgv[priv->msgid];
  addr = (uintptr_t)msg->buffer;

  if (priv->result >= 0)
    {
      for (i = 0; gd32_dma_residual(priv->dma) != 0; i++)
        {
          if (i >= I2C_DMA_DRAIN_US)
            {
              i2cerr("ERROR: DMA left %zu bytes\n",
                     gd32_dma_residual(priv->dma));
              priv->result = -EIO;
              break;
            }

          up_udelay(1);
        }
    }

  gd32_i2c_modifyreg(priv, GD32H7_I2C_CTL0_OFFSET, 0,
                     I2C_CTL0_DENR | I2C_CTL0_DENT);
  gd32_dma_stop(priv->dma);
  priv->dma = NULL;

  if ((msg->flags & I2C_M_READ) != 0)
    {
      up_invalidate_dcache(addr, addr + msg->length);
    }
}

/****************************************************************************
 * Name: gd32_i2c_dma_callback
 *
 * Description:
 *   DMA channel interrupt.  The end of the data is signalled by the I2C
 *   itself, so only a DMA error is handled here.
 *
 ****************************************************************************/

static void gd32_i2c_dma_callback(DMA_HANDLE handle, uint8_t status,
                                  void *arg)
{
  struct gd32_i2c_priv_s *priv = (struct gd32_i2c_priv_s *)arg;

  if ((status & DMA_STATUS_ERROR) != 0 && priv->dma == handle)
    {
      i2cerr("ERROR: DMA error, status=0x%02x\n", status);

      gd32_i2c_modifyreg(priv, GD32H7_I2C_CTL1_OFFSET, I2C_CTL1_STOP, 0);
      gd32_i2c_finish(priv, -EIO);
    }
}
#endif

/****************************************************************************
 * Name: gd32_i2c_isr_process
 *
 * Description:
 *   The common I2C interrupt logic.  It handles both the event and the
 *   error interrupts, and it is also called from the polled configuration.
 *
 ****************************************************************************/

static int gd32_i2c_isr_process(struct gd32_i2c_priv_s *priv)
{
  uint32_t status;

  status = gd32_i2c_getreg(priv, GD32H7_I2C_STAT_OFFSET);

  /* Check for a NACK from the slave */

  if ((status & I2C_STAT_NACK) != 0)
    {
      gd32_i2c_putreg(priv, GD32H7_I2C_STATC_OFFSET, I2C_STATC_NACKC);

      i2cinfo("NACK, addr=0x%02x\n", priv->msgv[priv->msgid].addr);

      /* Flush the byte that may be left in TDATA, otherwise it would be
       * sent at the start of the next transfer.
       */

      gd32_i2c_modifyreg(priv, GD32H7_I2C_STAT_OFFSET, 0, I2C_STAT_TBE);

      /* Request the STOP condition and complete the transfer only once it
       * is on the bus: starting the next transfer before that leaves the
       * bus busy.  If the automatic end mode is active the hardware has
       * already sent it, in which case this bit is ignored.
       */

      priv->result = -ENXIO;
      priv->dcnt   = 0;

#ifdef CONFIG_GD32H7_I2C_DMA
      gd32_i2c_dma_end(priv);
#endif

      if ((status & I2C_STAT_STPDET) == 0)
        {
          gd32_i2c_modifyreg(priv, GD32H7_I2C_CTL1_OFFSET,
                             I2C_CTL1_STOP, 0);
          return OK;
        }

      gd32_i2c_putreg(priv, GD32H7_I2C_STATC_OFFSET, I2C_STATC_STPDETC);
      gd32_i2c_finish(priv, priv->result);
      return OK;
    }

  /* A NACK has been handled: only wait for the STOP condition */

  if (priv->result == -ENXIO)
    {
      if ((status & I2C_STAT_STPDET) != 0)
        {
          gd32_i2c_putreg(priv, GD32H7_I2C_STATC_OFFSET,
                          I2C_STATC_STPDETC);
          gd32_i2c_finish(priv, priv->result);
        }

      return OK;
    }

  /* Check for any of the bus errors */

  if ((status & I2C_STAT_ERRORS) != 0)
    {
      gd32_i2c_putreg(priv, GD32H7_I2C_STATC_OFFSET, I2C_STATC_ERRORS);

      i2cerr("ERROR: I2C error, STAT=0x%08" PRIx32 "\n", status);

      gd32_i2c_modifyreg(priv, GD32H7_I2C_CTL1_OFFSET,
                         I2C_CTL1_STOP, 0);

      gd32_i2c_finish(priv, -EIO);
      return OK;
    }

#ifdef CONFIG_GD32H7_I2C_DMA
  if (priv->dma == NULL)
#endif
    {
      /* Transmit the next byte */

      if ((status & I2C_STAT_TI) != 0 && priv->dcnt > 0)
        {
          gd32_i2c_putreg(priv, GD32H7_I2C_TDATA_OFFSET, *priv->ptr++);
          priv->dcnt--;
        }

      /* Receive the next byte */

      if ((status & I2C_STAT_RBNE) != 0 && priv->dcnt > 0)
        {
          *priv->ptr++ = gd32_i2c_getreg(priv, GD32H7_I2C_RDATA_OFFSET) &
                         I2C_RDATA_MASK;
          priv->dcnt--;
        }
    }

  /* Reload: the byte count of the previous chunk has been reached but the
   * transfer is not complete.
   */

  if ((status & I2C_STAT_TCR) != 0)
    {
      if (priv->dcnt == 0)
        {
          /* The current message is complete.  It must be continued by a
           * message with the I2C_M_NOSTART flag.
           */

          struct i2c_msg_s *next;

          if (priv->msgid + 1 >= priv->msgc)
            {
              gd32_i2c_finish(priv, -EINVAL);
              return OK;
            }

          next = &priv->msgv[priv->msgid + 1];

          /* The direction cannot be changed without a repeated START */

          if (((next->flags ^ priv->msgv[priv->msgid].flags) &
               I2C_M_READ) != 0)
            {
              i2cerr("ERROR: I2C_M_NOSTART cannot change direction\n");
              gd32_i2c_modifyreg(priv, GD32H7_I2C_CTL1_OFFSET,
                                 I2C_CTL1_STOP, 0);
              gd32_i2c_finish(priv, -EINVAL);
              return OK;
            }

#ifdef CONFIG_GD32H7_I2C_DMA
          gd32_i2c_dma_end(priv);
#endif

          priv->msgid++;
          priv->ptr  = next->buffer;
          priv->dcnt = next->length;

          /* The next message may use the other data mode */

          gd32_i2c_msgmode(priv);
        }

      /* Program the byte count of the next chunk */

      gd32_i2c_setbytenum(priv);
    }

  /* Transfer complete: the current message has been transferred and the
   * automatic end mode is not active, so a repeated START is needed.
   */

  if ((status & I2C_STAT_TC) != 0)
    {
      if (priv->msgid + 1 < priv->msgc)
        {
#ifdef CONFIG_GD32H7_I2C_DMA
          gd32_i2c_dma_end(priv);
#endif
          priv->msgid++;
          gd32_i2c_startmsg(priv);
        }
      else
        {
          /* Nothing left to do: generate the STOP condition */

          gd32_i2c_modifyreg(priv, GD32H7_I2C_CTL1_OFFSET,
                             I2C_CTL1_STOP, 0);
        }
    }

  /* The STOP condition has been detected: the transfer is complete */

  if ((status & I2C_STAT_STPDET) != 0)
    {
      gd32_i2c_putreg(priv, GD32H7_I2C_STATC_OFFSET, I2C_STATC_STPDETC);
      gd32_i2c_finish(priv, priv->result);
    }

  return OK;
}

/****************************************************************************
 * Name: gd32_i2c_isr
 *
 * Description:
 *   The I2C event and error interrupt handler
 *
 ****************************************************************************/

#ifndef CONFIG_I2C_POLLED
static int gd32_i2c_isr(int irq, void *context, void *arg)
{
  struct gd32_i2c_priv_s *priv = (struct gd32_i2c_priv_s *)arg;

  DEBUGASSERT(priv != NULL);
  return gd32_i2c_isr_process(priv);
}
#endif

/****************************************************************************
 * Name: gd32_i2c_init
 *
 * Description:
 *   Set up the I2C hardware, so it is ready for use
 *
 ****************************************************************************/

static int gd32_i2c_init(struct gd32_i2c_priv_s *priv)
{
  const struct gd32_i2c_config_s *config = priv->config;

  /* Enable the I2C clock */

  modifyreg32(GD32H7_RCU_APB1EN, 0, config->rcu_en);

  /* Select CK_APB1 as the kernel clock (the reset value), as the
   * GigaDevice examples do: I2C0SEL is in RCU_CFG0, I2C1SEL to I2C3SEL in
   * RCU_CFG3.
   */

  if (config->i2c_base == GD32H7_I2C0_BASE)
    {
      modifyreg32(GD32H7_RCU_CFG0, RCU_CFG0_I2C0SEL_MASK, 0);
    }
  else if (config->i2c_base == GD32H7_I2C1_BASE)
    {
      modifyreg32(GD32H7_RCU_CFG3, RCU_CFG3_I2C1SEL_MASK, 0);
    }
  else if (config->i2c_base == GD32H7_I2C2_BASE)
    {
      modifyreg32(GD32H7_RCU_CFG3, RCU_CFG3_I2C2SEL_MASK, 0);
    }
  else
    {
      modifyreg32(GD32H7_RCU_CFG3, RCU_CFG3_I2C3SEL_MASK, 0);
    }

  /* Reset the peripheral to be sure that it is in a known state */

  modifyreg32(GD32H7_RCU_APB1RST, 0, config->rcu_rst);
  modifyreg32(GD32H7_RCU_APB1RST, config->rcu_rst, 0);

  /* Configure the SCL and SDA pins */

  if (gd32_gpio_config(config->scl_pin) < 0)
    {
      return -EINVAL;
    }

  if (gd32_gpio_config(config->sda_pin) < 0)
    {
      gd32_gpio_unconfig(config->scl_pin);
      return -EINVAL;
    }

#ifndef CONFIG_I2C_POLLED
  /* Attach and enable the event and the error interrupts */

  irq_attach(config->event_irq, gd32_i2c_isr, priv);
  irq_attach(config->error_irq, gd32_i2c_isr, priv);

  up_enable_irq(config->event_irq);
  up_enable_irq(config->error_irq);
#endif

#ifdef CONFIG_GD32H7_I2C_DMA
  /* Reserve one DMA channel per direction.  Without a channel the data of
   * that direction is moved by the interrupt handler.
   */

  priv->dma   = NULL;
  priv->rxdma = gd32_dma_channel_alloc(config->dmareq_rx);
  priv->txdma = gd32_dma_channel_alloc(config->dmareq_tx);

  if (priv->rxdma == NULL || priv->txdma == NULL)
    {
      i2cwarn("WARNING: No DMA channel, rx=%p tx=%p\n",
              priv->rxdma, priv->txdma);
    }
#endif

  /* The peripheral must be disabled while it is configured.  Use the
   * analog noise filter and no digital filter, and do not stretch the
   * clock in slave mode (this driver is master only).
   */

  gd32_i2c_putreg(priv, GD32H7_I2C_CTL0_OFFSET, 0);
  gd32_i2c_putreg(priv, GD32H7_I2C_CTL1_OFFSET, 0);

  /* Force the frequency to be re-programmed and set the default frequency
   * of 100 KHz.  This also enables the peripheral.
   */

  priv->frequency = 0;
  gd32_i2c_setclock(priv, 100000);

  return OK;
}

/****************************************************************************
 * Name: gd32_i2c_deinit
 *
 * Description:
 *   Shutdown the I2C hardware
 *
 ****************************************************************************/

static int gd32_i2c_deinit(struct gd32_i2c_priv_s *priv)
{
  const struct gd32_i2c_config_s *config = priv->config;

  /* Disable the peripheral */

  gd32_i2c_modifyreg(priv, GD32H7_I2C_CTL0_OFFSET, 0, I2C_CTL0_I2CEN);

  /* Unconfigure the GPIO pins */

  gd32_gpio_unconfig(config->scl_pin);
  gd32_gpio_unconfig(config->sda_pin);

#ifndef CONFIG_I2C_POLLED
  /* Disable and detach the interrupts */

  up_disable_irq(config->event_irq);
  up_disable_irq(config->error_irq);

  irq_detach(config->event_irq);
  irq_detach(config->error_irq);
#endif

#ifdef CONFIG_GD32H7_I2C_DMA
  /* Give the DMA channels back */

  if (priv->rxdma != NULL)
    {
      gd32_dma_channel_free(priv->rxdma);
      priv->rxdma = NULL;
    }

  if (priv->txdma != NULL)
    {
      gd32_dma_channel_free(priv->txdma);
      priv->txdma = NULL;
    }
#endif

  /* Disable the clock of the peripheral */

  modifyreg32(GD32H7_RCU_APB1EN, config->rcu_en, 0);

  priv->frequency = 0;

  return OK;
}

/****************************************************************************
 * Name: gd32_i2c_transfer
 *
 * Description:
 *   Generic I2C transfer function
 *
 * Input Parameters:
 *   dev   - Device-specific state data
 *   msgs  - The vector of the messages to be transferred
 *   count - The number of messages in the vector
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure
 *
 ****************************************************************************/

static int gd32_i2c_transfer(struct i2c_master_s *dev,
                             struct i2c_msg_s *msgs, int count)
{
  struct gd32_i2c_priv_s *priv = (struct gd32_i2c_priv_s *)dev;
  int ret;

  DEBUGASSERT(priv != NULL && msgs != NULL && count > 0);

  /* The first message cannot continue a previous transfer */

  if ((msgs[0].flags & I2C_M_NOSTART) != 0)
    {
      return -EINVAL;
    }

  /* Get exclusive access to the I2C bus */

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  /* Wait for the bus to become idle */

  ret = gd32_i2c_sem_waitidle(priv);
  if (ret < 0)
    {
      goto errout;
    }

  /* Set up the message vector */

  priv->msgv   = msgs;
  priv->msgc   = count;
  priv->msgid  = 0;
  priv->ptr    = NULL;
  priv->dcnt   = 0;
  priv->result = OK;

  /* Select the frequency of the first message */

  gd32_i2c_setclock(priv, msgs[0].frequency);

  /* Clear any pending status flags */

  gd32_i2c_putreg(priv, GD32H7_I2C_STATC_OFFSET,
                  I2C_STATC_ERRORS | I2C_STATC_NACKC | I2C_STATC_STPDETC);

  /* Start the first message and wait for the transfer to complete */

  gd32_i2c_startmsg(priv);

  ret = gd32_i2c_sem_waitdone(priv);
  if (ret < 0)
    {
      i2cerr("ERROR: Timed out: STAT=0x%08" PRIx32 "\n",
             gd32_i2c_getreg(priv, GD32H7_I2C_STAT_OFFSET));

#ifdef CONFIG_GD32H7_I2C_DMA
      /* Stop the DMA without waiting for the data */

      priv->result = -ETIMEDOUT;
      gd32_i2c_dma_end(priv);
#endif

      /* Reset the peripheral to abort the transfer */

      gd32_i2c_deinit(priv);
      gd32_i2c_init(priv);

      ret = -ETIMEDOUT;
    }
  else
    {
      ret = priv->result;
    }

errout:
  priv->msgv = NULL;
  priv->msgc = 0;

  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Name: gd32_i2c_reset
 *
 * Description:
 *   Perform an I2C bus reset in an attempt to break loose stuck I2C devices
 *
 * Input Parameters:
 *   dev - Device-specific state data
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure
 *
 ****************************************************************************/

#ifdef CONFIG_I2C_RESET
static int gd32_i2c_reset(struct i2c_master_s *dev)
{
  struct gd32_i2c_priv_s *priv = (struct gd32_i2c_priv_s *)dev;
  unsigned int clock_count;
  unsigned int stretch_count;
  uint32_t scl_gpio;
  uint32_t sda_gpio;
  uint32_t frequency;
  int ret;

  DEBUGASSERT(priv != NULL && priv->refs > 0);

  /* Lock out other clients */

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  ret = -EIO;

  /* Save the current frequency */

  frequency = priv->frequency;

  /* De-init the port */

  gd32_i2c_deinit(priv);

  /* Use a GPIO configuration to un-wedge the bus */

  scl_gpio = MKI2C_OUTPUT(priv->config->scl_pin);
  sda_gpio = MKI2C_OUTPUT(priv->config->sda_pin);

  gd32_gpio_config(scl_gpio);
  gd32_gpio_config(sda_gpio);

  /* Let SDA go high */

  gd32_gpio_write(sda_gpio, 1);

  /* Clock the bus until any slaves currently driving it let it go */

  clock_count = 0;
  while (!gd32_gpio_read(sda_gpio))
    {
      /* Give up if we have tried too hard */

      if (clock_count++ > 10)
        {
          goto out;
        }

      /* Sniff to make sure that the clock stretching has finished.  If the
       * bus never relaxes, the reset has failed.
       */

      stretch_count = 0;
      while (!gd32_gpio_read(scl_gpio))
        {
          if (stretch_count++ > 10)
            {
              goto out;
            }

          up_udelay(10);
        }

      /* Drive SCL low */

      gd32_gpio_write(scl_gpio, 0);
      up_udelay(10);

      /* Drive SCL high again */

      gd32_gpio_write(scl_gpio, 1);
      up_udelay(10);
    }

  /* Generate a START followed by a STOP to reset the slave state
   * machines.
   */

  gd32_gpio_write(sda_gpio, 0);
  up_udelay(10);
  gd32_gpio_write(scl_gpio, 0);
  up_udelay(10);
  gd32_gpio_write(scl_gpio, 1);
  up_udelay(10);
  gd32_gpio_write(sda_gpio, 1);
  up_udelay(10);

  /* Revert the GPIO configuration */

  gd32_gpio_unconfig(sda_gpio);
  gd32_gpio_unconfig(scl_gpio);

  /* Re-init the port and restore the frequency */

  gd32_i2c_init(priv);
  gd32_i2c_setclock(priv, frequency);

  ret = OK;

out:
  nxmutex_unlock(&priv->lock);
  return ret;
}
#endif /* CONFIG_I2C_RESET */

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_i2cbus_initialize
 *
 * Description:
 *   Initialize the selected I2C port and return a unique instance of
 *   struct i2c_master_s
 *
 * Input Parameters:
 *   port - The I2C port number: 0 (I2C0) to 3 (I2C3)
 *
 * Returned Value:
 *   Valid I2C device structure reference on success; a NULL on failure
 *
 ****************************************************************************/

struct i2c_master_s *gd32_i2cbus_initialize(int port)
{
  struct gd32_i2c_priv_s *priv = NULL;
  irqstate_t flags;

  switch (port)
    {
#ifdef CONFIG_GD32H7_I2C0
      case 0:
        priv = &g_i2c0_priv;
        break;
#endif
#ifdef CONFIG_GD32H7_I2C1
      case 1:
        priv = &g_i2c1_priv;
        break;
#endif
#ifdef CONFIG_GD32H7_I2C2
      case 2:
        priv = &g_i2c2_priv;
        break;
#endif
#ifdef CONFIG_GD32H7_I2C3
      case 3:
        priv = &g_i2c3_priv;
        break;
#endif
      default:
        i2cerr("ERROR: Unsupported I2C port: %d\n", port);
        return NULL;
    }

  /* Initialize the private data of the device, if it has not been done */

  flags = enter_critical_section();

  if (priv->refs++ == 0)
    {
      if (gd32_i2c_init(priv) < 0)
        {
          priv->refs--;
          leave_critical_section(flags);
          return NULL;
        }
    }

  leave_critical_section(flags);

  return (struct i2c_master_s *)priv;
}

/****************************************************************************
 * Name: gd32_i2cbus_uninitialize
 *
 * Description:
 *   De-initialize the selected I2C port and power down the device
 *
 * Input Parameters:
 *   dev - Device structure as returned by gd32_i2cbus_initialize()
 *
 * Returned Value:
 *   OK on success; ERROR when the internal reference count mismatches or
 *   the dev pointer is invalid
 *
 ****************************************************************************/

int gd32_i2cbus_uninitialize(struct i2c_master_s *dev)
{
  struct gd32_i2c_priv_s *priv = (struct gd32_i2c_priv_s *)dev;
  irqstate_t flags;

  DEBUGASSERT(priv != NULL);

  if (priv->refs == 0)
    {
      return ERROR;
    }

  flags = enter_critical_section();

  if (--priv->refs > 0)
    {
      leave_critical_section(flags);
      return OK;
    }

  leave_critical_section(flags);

  /* Disable power and other HW resources (GPIO pins) */

  gd32_i2c_deinit(priv);

  return OK;
}

#endif /* CONFIG_GD32H7_I2C0 .. CONFIG_GD32H7_I2C3 */
