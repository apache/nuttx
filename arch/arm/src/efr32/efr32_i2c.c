/****************************************************************************
 * arch/arm/src/efr32/efr32_i2c.c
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
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <inttypes.h>
#include <stdint.h>
#include <stdbool.h>
#include <errno.h>
#include <assert.h>

#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/debug.h>
#include <nuttx/irq.h>
#include <nuttx/mutex.h>
#include <nuttx/semaphore.h>
#include <nuttx/i2c/i2c_master.h>

#include <arch/board/board.h>

#include "arm_internal.h"
#include "hardware/efr32_cmu.h"
#include "hardware/efr32_gpio.h"
#include "hardware/efr32_i2c.h"
#include "hardware/efr32_memorymap.h"
#include "efr32_gpio.h"
#include "efr32_i2c.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Peripheral clocks (I2CCLK): I2C0 runs from LSPCLK, which is always
 * PCLK / 2; I2C1 runs from PCLK.
 */

#ifndef BOARD_PCLK_FREQUENCY
#  error "BOARD_PCLK_FREQUENCY must be defined in board.h"
#endif

#define EFR32_I2C0_CLKFREQ   (BOARD_PCLK_FREQUENCY / 2)
#define EFR32_I2C1_CLKFREQ   BOARD_PCLK_FREQUENCY

/* Fastest bus speed a leader supports for a given I2CCLK: above 20 MHz
 * for Fast-mode Plus, above 9 MHz for Fast-mode and above 2 MHz for
 * Standard-mode.
 */

#define EFR32_I2C_MAXFREQ(clk) \
  ((clk) > 20000000 ? I2C_SPEED_FAST_PLUS : \
   (clk) > 9000000  ? I2C_SPEED_FAST : \
   (clk) > 2000000  ? I2C_SPEED_STANDARD : 0)

#if defined(CONFIG_EFR32_I2C0) && EFR32_I2C_MAXFREQ(EFR32_I2C0_CLKFREQ) == 0
#  error "I2C0 needs LSPCLK above 2 MHz to operate as a leader"
#endif

#if defined(CONFIG_EFR32_I2C1) && EFR32_I2C_MAXFREQ(EFR32_I2C1_CLKFREQ) == 0
#  error "I2C1 needs PCLK above 2 MHz to operate as a leader"
#endif

/* The board routes each enabled instance to two pins */

#ifdef CONFIG_EFR32_I2C0
#  if !defined(GPIO_I2C0_SCL) || !defined(GPIO_I2C0_SDA)
#    error "GPIO_I2C0_SCL and GPIO_I2C0_SDA must be defined in board.h"
#  endif
#endif

#ifdef CONFIG_EFR32_I2C1
#  if !defined(GPIO_I2C1_SCL) || !defined(GPIO_I2C1_SDA)
#    error "GPIO_I2C1_SCL and GPIO_I2C1_SDA must be defined in board.h"
#  endif
#endif

/* Interrupts used during a transfer */

#define I2C_INT_XFER   (I2C_INT_ACK | I2C_INT_NACK | I2C_INT_RXDATAV | \
                        I2C_INT_MSTOP | I2C_INT_ARBLOST | I2C_INT_BUSERR | \
                        I2C_INT_CLERR)

/* Software timeout of a transfer: twice the time on the bus plus a margin
 * for clock stretching by the follower.  It also ends a transfer on a bus
 * whose SCL is held low; the clock low timeout of the module is not used,
 * since its longest setting (1024 bit-clock periods) is shorter than the
 * stretching of some followers.
 */

#define I2C_TIMEOUT_MARGIN_US  20000

/* Bus recovery: SCL half period and how long a follower may stretch SCL */

#define I2C_RESET_DELAY_US     5
#define I2C_RESET_STRETCH_US   10
#define I2C_RESET_STRETCH_MAX  100

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* Transfer state, driven by the interrupt handler */

enum efr32_i2cstate_e
{
  I2CSTATE_IDLE = 0,          /* No transfer in progress */
  I2CSTATE_ADDR,              /* Address (or 10-bit header) sent */
  I2CSTATE_ADDR10,            /* Low byte of a 10-bit address sent */
  I2CSTATE_ADDR10R,           /* 10-bit header with the read bit sent */
  I2CSTATE_WRITE,             /* Data byte sent */
  I2CSTATE_READ,              /* Waiting for a data byte */
  I2CSTATE_STOP               /* STOP requested, waiting for it */
};

/* Instance configuration */

struct efr32_i2c_config_s
{
  uintptr_t     base;         /* I2C register base */
  uint32_t      clkenbit;     /* Bus clock bit in CLKEN0 */
  uint32_t      clkfreq;      /* I2CCLK frequency */
  uint32_t      maxfreq;      /* Fastest supported bus speed */
  gpio_pinset_t scl;          /* SCL pin (open drain) */
  gpio_pinset_t sda;          /* SDA pin (open drain) */
  uint8_t       port;         /* Instance number */
  uint8_t       irq;          /* Interrupt number */
};

/* Instance state */

struct efr32_i2c_priv_s
{
  struct i2c_master_s dev;    /* Generic interface, must be first */
  FAR const struct efr32_i2c_config_s *config;
  mutex_t       lock;         /* Serializes transfers */
  sem_t         waitsem;      /* Signals the end of a transfer */
  int           refs;         /* Reference count */
  uint32_t      frequency;    /* Current bus speed */

  /* Transfer in progress, shared with the interrupt handler */

  FAR struct i2c_msg_s *msgs; /* Messages */
  int           nmsgs;        /* Number of messages */
  int           msgidx;       /* Current message */
  FAR uint8_t  *ptr;          /* Next byte of the current message */
  ssize_t       dcnt;         /* Bytes left in the current message */
  int           result;       /* OK or a negated errno value */
  volatile uint8_t state;     /* enum efr32_i2cstate_e */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int efr32_i2c_transfer(FAR struct i2c_master_s *dev,
                              FAR struct i2c_msg_s *msgs, int count);
#ifdef CONFIG_I2C_RESET
static int efr32_i2c_reset(FAR struct i2c_master_s *dev);
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct i2c_ops_s g_i2c_ops =
{
  .transfer = efr32_i2c_transfer,
#ifdef CONFIG_I2C_RESET
  .reset    = efr32_i2c_reset,
#endif
};

#ifdef CONFIG_EFR32_I2C0
static const struct efr32_i2c_config_s g_i2c0config =
{
  .base     = EFR32_I2C0_BASE,
  .clkenbit = CMU_CLKEN0_I2C0,
  .clkfreq  = EFR32_I2C0_CLKFREQ,
  .maxfreq  = EFR32_I2C_MAXFREQ(EFR32_I2C0_CLKFREQ),
  .scl      = GPIO_I2C0_SCL,
  .sda      = GPIO_I2C0_SDA,
  .port     = 0,
  .irq      = EFR32_IRQ_I2C0,
};

static struct efr32_i2c_priv_s g_i2c0priv =
{
  .dev      =
  {
    .ops    = &g_i2c_ops,
  },
  .config   = &g_i2c0config,
  .lock     = NXMUTEX_INITIALIZER,
  .waitsem  = SEM_INITIALIZER(0),
};
#endif

#ifdef CONFIG_EFR32_I2C1
static const struct efr32_i2c_config_s g_i2c1config =
{
  .base     = EFR32_I2C1_BASE,
  .clkenbit = CMU_CLKEN0_I2C1,
  .clkfreq  = EFR32_I2C1_CLKFREQ,
  .maxfreq  = EFR32_I2C_MAXFREQ(EFR32_I2C1_CLKFREQ),
  .scl      = GPIO_I2C1_SCL,
  .sda      = GPIO_I2C1_SDA,
  .port     = 1,
  .irq      = EFR32_IRQ_I2C1,
};

static struct efr32_i2c_priv_s g_i2c1priv =
{
  .dev      =
  {
    .ops    = &g_i2c_ops,
  },
  .config   = &g_i2c1config,
  .lock     = NXMUTEX_INITIALIZER,
  .waitsem  = SEM_INITIALIZER(0),
};
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: efr32_i2c_getreg / efr32_i2c_putreg / efr32_i2c_clrint
 ****************************************************************************/

static inline uint32_t efr32_i2c_getreg(FAR struct efr32_i2c_priv_s *priv,
                                        int offset)
{
  return getreg32(priv->config->base + offset);
}

static inline void efr32_i2c_putreg(FAR struct efr32_i2c_priv_s *priv,
                                    int offset, uint32_t value)
{
  putreg32(value, priv->config->base + offset);
}

static inline void efr32_i2c_clrint(FAR struct efr32_i2c_priv_s *priv,
                                    uint32_t mask)
{
  putreg32(mask, priv->config->base + EFR32_I2C_IF_OFFSET +
                 EFR32_CLR_OFFSET);
}

/****************************************************************************
 * Name: efr32_i2c_clkdiv
 *
 * Description:
 *   Compute CLKDIV and the clock low/high ratio for a bus speed, with
 *
 *     fSCL = I2CCLK / ((Nlow + Nhigh) * (DIV + 1) + 8)
 *
 *   rounded so that the bus never runs faster than requested.
 *   Standard-mode uses the 4:4 ratio, faster speeds the 6:3 ratio.
 *
 * Returned Value:
 *   The DIV value, or -EINVAL if the speed is out of range.
 *
 ****************************************************************************/

static int efr32_i2c_clkdiv(FAR const struct efr32_i2c_config_s *config,
                            uint32_t frequency, FAR uint32_t *clhr)
{
  uint32_t nsum;
  uint32_t div;

  if (frequency == 0 || frequency > config->maxfreq)
    {
      return -EINVAL;
    }

  if (frequency <= I2C_SPEED_STANDARD)
    {
      nsum  = 8;
      *clhr = I2C_CTRL_CLHR_STANDARD;
    }
  else
    {
      nsum  = 9;
      *clhr = I2C_CTRL_CLHR_ASYMMETRIC;
    }

  /* DIV + 1 = ceil((I2CCLK - 8 * fSCL) / (nsum * fSCL)) */

  div = (config->clkfreq - 8 * frequency + nsum * frequency - 1) /
        (nsum * frequency);
  if (div == 0 || div - 1 > I2C_CLKDIV_DIV_MAX)
    {
      return -EINVAL;
    }

  return div - 1;
}

/****************************************************************************
 * Name: efr32_i2c_setfrequency
 *
 * Description:
 *   Program the bus speed.  The bus must be idle (no transfer running).
 *
 ****************************************************************************/

static int efr32_i2c_setfrequency(FAR struct efr32_i2c_priv_s *priv,
                                  uint32_t frequency)
{
  uint32_t clhr;
  uint32_t ctrl;
  int div;

  div = efr32_i2c_clkdiv(priv->config, frequency, &clhr);
  if (div < 0)
    {
      return div;
    }

  ctrl  = efr32_i2c_getreg(priv, EFR32_I2C_CTRL_OFFSET);
  ctrl &= ~I2C_CTRL_CLHR_MASK;
  efr32_i2c_putreg(priv, EFR32_I2C_CTRL_OFFSET, ctrl | clhr);
  efr32_i2c_putreg(priv, EFR32_I2C_CLKDIV_OFFSET, I2C_CLKDIV_DIV(div));

  priv->frequency = frequency;
  return OK;
}

/****************************************************************************
 * Name: efr32_i2c_finish
 *
 * Description:
 *   End the transfer with a result and wake up the waiting task.  Called
 *   from the interrupt handler.
 *
 ****************************************************************************/

static void efr32_i2c_finish(FAR struct efr32_i2c_priv_s *priv, int result)
{
  efr32_i2c_putreg(priv, EFR32_I2C_IEN_OFFSET, 0);
  priv->result = result;
  priv->state  = I2CSTATE_IDLE;
  nxsem_post(&priv->waitsem);
}

/****************************************************************************
 * Name: efr32_i2c_stop
 *
 * Description:
 *   Send a STOP and end the transfer with a result once it is on the bus.
 *
 ****************************************************************************/

static void efr32_i2c_stop(FAR struct efr32_i2c_priv_s *priv, uint32_t cmd,
                           int result)
{
  priv->result = result;
  priv->state  = I2CSTATE_STOP;
  efr32_i2c_putreg(priv, EFR32_I2C_CMD_OFFSET, cmd | I2C_CMD_STOP);
}

/****************************************************************************
 * Name: efr32_i2c_abort
 *
 * Description:
 *   Make the module forget the transfer, release the bus lines and go
 *   idle.
 *
 ****************************************************************************/

static void efr32_i2c_abort(FAR struct efr32_i2c_priv_s *priv)
{
  efr32_i2c_putreg(priv, EFR32_I2C_CMD_OFFSET,
                   I2C_CMD_ABORT | I2C_CMD_CLEARTX | I2C_CMD_CLEARPC);
}

/****************************************************************************
 * Name: efr32_i2c_startmsg
 *
 * Description:
 *   Start the current message: issue the commands in cmd (a START, alone
 *   or with a NACK and/or a STOP before it) and queue the address byte,
 *   which the module sends right after the (repeated) START.  The command
 *   goes first: a byte already in the transmit buffer would otherwise be
 *   sent as data when the bus is held after an ACK.
 *
 ****************************************************************************/

static void efr32_i2c_startmsg(FAR struct efr32_i2c_priv_s *priv,
                               uint32_t cmd)
{
  FAR struct i2c_msg_s *msg = &priv->msgs[priv->msgidx];
  uint32_t addr;

  priv->ptr  = msg->buffer;
  priv->dcnt = msg->length;

  /* A 10-bit address always starts with a write of the header and the low
   * byte; a read then repeats the header with the read bit.
   */

  if ((msg->flags & I2C_M_TEN) != 0)
    {
      addr = I2C_WRITEADDR10H(msg->addr);
    }
  else if ((msg->flags & I2C_M_READ) != 0)
    {
      addr = I2C_READADDR8(msg->addr);
    }
  else
    {
      addr = I2C_WRITEADDR8(msg->addr);
    }

  priv->state = I2CSTATE_ADDR;
  efr32_i2c_putreg(priv, EFR32_I2C_CMD_OFFSET, cmd);
  efr32_i2c_putreg(priv, EFR32_I2C_TXDATA_OFFSET, addr);
}

/****************************************************************************
 * Name: efr32_i2c_continue
 *
 * Description:
 *   When the current message is done, move to the next one if it
 *   continues it (I2C_M_NOSTART) and still has data.
 *
 * Returned Value:
 *   True if there is more data in the same direction without a new
 *   START.
 *
 ****************************************************************************/

static bool efr32_i2c_continue(FAR struct efr32_i2c_priv_s *priv)
{
  while (priv->msgidx + 1 < priv->nmsgs &&
         (priv->msgs[priv->msgidx + 1].flags & I2C_M_NOSTART) != 0)
    {
      priv->msgidx++;
      priv->ptr  = priv->msgs[priv->msgidx].buffer;
      priv->dcnt = priv->msgs[priv->msgidx].length;
      if (priv->dcnt > 0)
        {
          return true;
        }
    }

  return false;
}

/****************************************************************************
 * Name: efr32_i2c_endmsg
 *
 * Description:
 *   The current message is complete and the bus is held.  Start the next
 *   message (after a STOP, or with a repeated START if the message has
 *   I2C_M_NOSTOP), or end the transfer.  cmd is I2C_CMD_NACK after a read,
 *   to NACK the last byte, and 0 after a write.
 *
 ****************************************************************************/

static void efr32_i2c_endmsg(FAR struct efr32_i2c_priv_s *priv,
                             uint32_t cmd)
{
  bool nostop = (priv->msgs[priv->msgidx].flags & I2C_M_NOSTOP) != 0;

  if (priv->msgidx + 1 < priv->nmsgs)
    {
      priv->msgidx++;
      efr32_i2c_startmsg(priv, cmd | I2C_CMD_START |
                               (nostop ? 0 : I2C_CMD_STOP));
    }
  else if (nostop)
    {
      /* Keep the bus: the next transfer starts with a repeated START */

      if (cmd != 0)
        {
          efr32_i2c_putreg(priv, EFR32_I2C_CMD_OFFSET, cmd);
        }

      efr32_i2c_finish(priv, OK);
    }
  else
    {
      efr32_i2c_stop(priv, cmd, OK);
    }
}

/****************************************************************************
 * Name: efr32_i2c_writenext
 *
 * Description:
 *   Send the next byte of a write, or end the message.
 *
 ****************************************************************************/

static void efr32_i2c_writenext(FAR struct efr32_i2c_priv_s *priv)
{
  if (priv->dcnt == 0 && !efr32_i2c_continue(priv))
    {
      efr32_i2c_endmsg(priv, 0);
      return;
    }

  priv->state = I2CSTATE_WRITE;
  priv->dcnt--;
  efr32_i2c_putreg(priv, EFR32_I2C_TXDATA_OFFSET, *priv->ptr++);
}

/****************************************************************************
 * Name: efr32_i2c_readnext
 *
 * Description:
 *   Store a received byte.  ACK it if more bytes follow; otherwise NACK
 *   it and end the message.
 *
 ****************************************************************************/

static void efr32_i2c_readnext(FAR struct efr32_i2c_priv_s *priv)
{
  *priv->ptr++ = (uint8_t)efr32_i2c_getreg(priv, EFR32_I2C_RXDATA_OFFSET);
  priv->dcnt--;

  /* The flag is cleared once the buffer is empty; the next byte only
   * comes after the ACK below.
   */

  efr32_i2c_clrint(priv, I2C_INT_RXDATAV);

  if (priv->dcnt > 0 || efr32_i2c_continue(priv))
    {
      efr32_i2c_putreg(priv, EFR32_I2C_CMD_OFFSET, I2C_CMD_ACK);
    }
  else
    {
      efr32_i2c_endmsg(priv, I2C_CMD_NACK);
    }
}

/****************************************************************************
 * Name: efr32_i2c_addrdone
 *
 * Description:
 *   The follower acknowledged the whole address: move to the data phase.
 *
 ****************************************************************************/

static void efr32_i2c_addrdone(FAR struct efr32_i2c_priv_s *priv)
{
  if ((priv->msgs[priv->msgidx].flags & I2C_M_READ) != 0)
    {
      /* The module receives the first byte by itself */

      priv->state = I2CSTATE_READ;
    }
  else
    {
      efr32_i2c_writenext(priv);
    }
}

/****************************************************************************
 * Name: efr32_i2c_interrupt
 *
 * Description:
 *   I2C interrupt handler.  The module holds SCL low whenever it waits for
 *   software, so each event is answered here.
 *
 ****************************************************************************/

static int efr32_i2c_interrupt(int irq, FAR void *context, FAR void *arg)
{
  FAR struct efr32_i2c_priv_s *priv = arg;
  FAR struct i2c_msg_s *msg;
  uint32_t pending;

  pending = efr32_i2c_getreg(priv, EFR32_I2C_IF_OFFSET) &
            efr32_i2c_getreg(priv, EFR32_I2C_IEN_OFFSET);
  efr32_i2c_clrint(priv, pending);

  if (priv->state == I2CSTATE_IDLE)
    {
      return OK;
    }

  /* Lost arbitration: the module has already released the bus */

  if ((pending & I2C_INT_ARBLOST) != 0)
    {
      efr32_i2c_putreg(priv, EFR32_I2C_CMD_OFFSET,
                       I2C_CMD_CLEARTX | I2C_CMD_CLEARPC);
      efr32_i2c_finish(priv, -EAGAIN);
      return OK;
    }

  /* Misplaced START/STOP or SCL pulled low by another device */

  if ((pending & (I2C_INT_BUSERR | I2C_INT_CLERR)) != 0)
    {
      i2cerr("I2C%d bus error: IF %08" PRIx32 "\n",
             priv->config->port, pending);
      efr32_i2c_abort(priv);
      efr32_i2c_finish(priv, -EIO);
      return OK;
    }

  msg = &priv->msgs[priv->msgidx];

  switch (priv->state)
    {
      case I2CSTATE_ADDR:
      case I2CSTATE_ADDR10:
      case I2CSTATE_ADDR10R:
        if ((pending & I2C_INT_NACK) != 0)
          {
            efr32_i2c_stop(priv, 0, -ENXIO);
          }
        else if ((pending & I2C_INT_ACK) != 0)
          {
            if (priv->state == I2CSTATE_ADDR &&
                (msg->flags & I2C_M_TEN) != 0)
              {
                priv->state = I2CSTATE_ADDR10;
                efr32_i2c_putreg(priv, EFR32_I2C_TXDATA_OFFSET,
                                 I2C_ADDR10L(msg->addr));
              }
            else if (priv->state == I2CSTATE_ADDR10 &&
                     (msg->flags & I2C_M_READ) != 0)
              {
                priv->state = I2CSTATE_ADDR10R;
                efr32_i2c_putreg(priv, EFR32_I2C_CMD_OFFSET,
                                 I2C_CMD_START);
                efr32_i2c_putreg(priv, EFR32_I2C_TXDATA_OFFSET,
                                 I2C_READADDR10H(msg->addr));
              }
            else
              {
                efr32_i2c_addrdone(priv);
              }
          }
        break;

      case I2CSTATE_WRITE:
        if ((pending & I2C_INT_NACK) != 0)
          {
            efr32_i2c_stop(priv, 0, -EIO);
          }
        else if ((pending & I2C_INT_ACK) != 0)
          {
            efr32_i2c_writenext(priv);
          }
        break;

      case I2CSTATE_STOP:
        if ((pending & I2C_INT_MSTOP) != 0)
          {
            efr32_i2c_finish(priv, priv->result);
          }
        break;

      default:
        break;
    }

  /* A byte may already wait, also right after the address ACK */

  if (priv->state == I2CSTATE_READ &&
      (efr32_i2c_getreg(priv, EFR32_I2C_STATUS_OFFSET) &
       I2C_STATUS_RXDATAV) != 0)
    {
      efr32_i2c_readnext(priv);
    }

  return OK;
}

/****************************************************************************
 * Name: efr32_i2c_checkmsgs
 *
 * Description:
 *   Reject what the hardware or the START/STOP rules cannot do.
 *
 ****************************************************************************/

static int efr32_i2c_checkmsgs(FAR struct efr32_i2c_priv_s *priv,
                               FAR struct i2c_msg_s *msgs, int count)
{
  uint32_t clhr;
  int i;

  if (msgs == NULL || count <= 0 ||
      (msgs[0].flags & I2C_M_NOSTART) != 0 ||
      efr32_i2c_clkdiv(priv->config, msgs[0].frequency, &clhr) < 0)
    {
      return -EINVAL;
    }

  for (i = 0; i < count; i++)
    {
      if (msgs[i].length < 0 ||
          (msgs[i].length > 0 && msgs[i].buffer == NULL) ||
          msgs[i].addr > (((msgs[i].flags & I2C_M_TEN) != 0) ?
                          0x3ff : 0x7f))
        {
          return -EINVAL;
        }

      if ((msgs[i].flags & I2C_M_NOSTART) != 0)
        {
          /* A continuation keeps the follower and the direction */

          if (msgs[i].addr != msgs[i - 1].addr ||
              ((msgs[i].flags ^ msgs[i - 1].flags) &
               (I2C_M_READ | I2C_M_TEN)) != 0)
            {
              return -EINVAL;
            }
        }
      else if ((msgs[i].flags & I2C_M_READ) != 0 && msgs[i].length == 0)
        {
          /* A read clocks at least one byte from the follower */

          return -EINVAL;
        }
    }

  return OK;
}

/****************************************************************************
 * Name: efr32_i2c_timeout
 *
 * Description:
 *   Time limit of a transfer, in clock ticks.
 *
 ****************************************************************************/

static clock_t efr32_i2c_timeout(FAR struct i2c_msg_s *msgs, int count,
                                 uint32_t frequency)
{
  uint64_t bits = 0;
  uint64_t usec;
  int i;

  /* Nine bits per byte, plus the address bytes and START/STOP */

  for (i = 0; i < count; i++)
    {
      bits += 9 * ((uint64_t)msgs[i].length + 3) + 2;
    }

  usec = 2 * bits * USEC_PER_SEC / frequency + I2C_TIMEOUT_MARGIN_US;
  return USEC2TICK(usec) + 1;
}

/****************************************************************************
 * Name: efr32_i2c_transfer
 *
 * Description:
 *   Perform a sequence of messages as one transfer (i2c_ops_s).  The bus
 *   speed is the one of the first message.
 *
 ****************************************************************************/

static int efr32_i2c_transfer(FAR struct i2c_master_s *dev,
                              FAR struct i2c_msg_s *msgs, int count)
{
  FAR struct efr32_i2c_priv_s *priv = (FAR struct efr32_i2c_priv_s *)dev;
  irqstate_t flags;
  clock_t timeout;
  uint32_t state = 0;
  uint32_t status = 0;
  bool timedout = false;
  int ret;
  int i;

  DEBUGASSERT(priv != NULL && priv->refs > 0);

  ret = efr32_i2c_checkmsgs(priv, msgs, count);
  if (ret < 0)
    {
      return ret;
    }

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  if (msgs[0].frequency != priv->frequency)
    {
      efr32_i2c_setfrequency(priv, msgs[0].frequency);
    }

  /* Start from empty buffers and no pending command */

  efr32_i2c_putreg(priv, EFR32_I2C_CMD_OFFSET,
                   I2C_CMD_CLEARTX | I2C_CMD_CLEARPC);
  for (i = 0; i < 3 &&
              (efr32_i2c_getreg(priv, EFR32_I2C_STATUS_OFFSET) &
               I2C_STATUS_RXDATAV) != 0; i++)
    {
      efr32_i2c_getreg(priv, EFR32_I2C_RXDATA_OFFSET);
    }

  efr32_i2c_clrint(priv, I2C_INT_ALL);
  nxsem_reset(&priv->waitsem, 0);
  timeout = efr32_i2c_timeout(msgs, count, msgs[0].frequency);

  flags = enter_critical_section();
  priv->msgs   = msgs;
  priv->nmsgs  = count;
  priv->msgidx = 0;
  priv->result = OK;
  efr32_i2c_putreg(priv, EFR32_I2C_IEN_OFFSET, I2C_INT_XFER);
  efr32_i2c_startmsg(priv, I2C_CMD_START);
  leave_critical_section(flags);

  nxsem_tickwait_uninterruptible(&priv->waitsem, timeout);

  flags = enter_critical_section();
  if (priv->state != I2CSTATE_IDLE)
    {
      /* No answer in time: give the bus up */

      timedout = true;
      state    = efr32_i2c_getreg(priv, EFR32_I2C_STATE_OFFSET);
      status   = efr32_i2c_getreg(priv, EFR32_I2C_STATUS_OFFSET);

      efr32_i2c_putreg(priv, EFR32_I2C_IEN_OFFSET, 0);
      efr32_i2c_abort(priv);
      priv->state = I2CSTATE_IDLE;
      ret = priv->result < 0 ? priv->result : -ETIMEDOUT;
    }
  else
    {
      ret = priv->result;
    }

  efr32_i2c_clrint(priv, I2C_INT_ALL);
  priv->msgs = NULL;
  leave_critical_section(flags);

  if (timedout)
    {
      i2cerr("I2C%d timeout: STATE %02" PRIx32 " STATUS %03" PRIx32 "\n",
             priv->config->port, state, status);
    }

  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Name: efr32_i2c_hwenable / efr32_i2c_hwdisable
 *
 * Description:
 *   Route the pins and enable the module as a leader, or undo it.
 *
 ****************************************************************************/

static void efr32_i2c_hwenable(FAR struct efr32_i2c_priv_s *priv)
{
  FAR const struct efr32_i2c_config_s *config = priv->config;
  uint32_t clhr = I2C_CTRL_CLHR_STANDARD;
  int div;

  putreg32(GPIO_ROUTE(GPIO_PORTNO(config->scl), GPIO_PINNO(config->scl)),
           EFR32_GPIO_I2C_SCLROUTE(config->port));
  putreg32(GPIO_ROUTE(GPIO_PORTNO(config->sda), GPIO_PINNO(config->sda)),
           EFR32_GPIO_I2C_SDAROUTE(config->port));
  putreg32(GPIO_I2C_ROUTEEN_SCLPEN | GPIO_I2C_ROUTEEN_SDAPEN,
           EFR32_GPIO_I2C_ROUTEEN(config->port));

  /* Leader only.  A bus idle timeout frees a bus left busy by another
   * leader.
   */

  div = efr32_i2c_clkdiv(config, priv->frequency, &clhr);
  DEBUGASSERT(div >= 0);

  efr32_i2c_putreg(priv, EFR32_I2C_CTRL_OFFSET,
                   clhr | I2C_CTRL_BITO_160PCC | I2C_CTRL_GIBITO);
  efr32_i2c_putreg(priv, EFR32_I2C_CLKDIV_OFFSET, I2C_CLKDIV_DIV(div));
  efr32_i2c_putreg(priv, EFR32_I2C_IEN_OFFSET, 0);
  efr32_i2c_putreg(priv, EFR32_I2C_EN_OFFSET, I2C_EN_EN);

  /* The module comes out of reset thinking that the bus is busy: tell it
   * that the bus is idle.  TXBL is set when the module is enabled.
   */

  efr32_i2c_abort(priv);
  efr32_i2c_clrint(priv, I2C_INT_ALL);
}

static void efr32_i2c_hwdisable(FAR struct efr32_i2c_priv_s *priv)
{
  efr32_i2c_putreg(priv, EFR32_I2C_IEN_OFFSET, 0);
  efr32_i2c_putreg(priv, EFR32_I2C_EN_OFFSET, 0);
  efr32_i2c_clrint(priv, I2C_INT_ALL);
  putreg32(0, EFR32_GPIO_I2C_ROUTEEN(priv->config->port));
}

/****************************************************************************
 * Name: efr32_i2c_init / efr32_i2c_deinit
 ****************************************************************************/

static int efr32_i2c_init(FAR struct efr32_i2c_priv_s *priv)
{
  FAR const struct efr32_i2c_config_s *config = priv->config;
  int ret;

  putreg32(config->clkenbit, EFR32_CMU_CLKEN0_SET);

  /* Released (DOUT = 1) open-drain pins */

  efr32_configgpio(config->scl | GPIO_DOUT);
  efr32_configgpio(config->sda | GPIO_DOUT);

  priv->frequency = I2C_SPEED_STANDARD;
  efr32_i2c_hwenable(priv);

  ret = irq_attach(config->irq, efr32_i2c_interrupt, priv);
  if (ret < 0)
    {
      efr32_i2c_hwdisable(priv);
      efr32_unconfiggpio(config->scl);
      efr32_unconfiggpio(config->sda);
      putreg32(config->clkenbit, EFR32_CMU_CLKEN0_CLR);
      return ret;
    }

  up_enable_irq(config->irq);
  return OK;
}

static void efr32_i2c_deinit(FAR struct efr32_i2c_priv_s *priv)
{
  FAR const struct efr32_i2c_config_s *config = priv->config;

  up_disable_irq(config->irq);
  irq_detach(config->irq);

  efr32_i2c_hwdisable(priv);
  efr32_unconfiggpio(config->scl);
  efr32_unconfiggpio(config->sda);
  putreg32(config->clkenbit, EFR32_CMU_CLKEN0_CLR);
}

/****************************************************************************
 * Name: efr32_i2c_reset
 *
 * Description:
 *   Recover a bus held by a follower (i2c_ops_s): with the module off and
 *   the pins driven as GPIOs, clock SCL until the follower releases SDA,
 *   at most nine times, then send a START and a STOP.
 *
 * Returned Value:
 *   OK, or -EIO if SCL or SDA stays low.
 *
 ****************************************************************************/

#ifdef CONFIG_I2C_RESET
static bool efr32_i2c_sclhigh(gpio_pinset_t scl)
{
  int i;

  /* Let a follower that stretches the clock finish */

  for (i = 0; i < I2C_RESET_STRETCH_MAX; i++)
    {
      if (efr32_gpioread(scl))
        {
          return true;
        }

      up_udelay(I2C_RESET_STRETCH_US);
    }

  return false;
}

static int efr32_i2c_reset(FAR struct i2c_master_s *dev)
{
  FAR struct efr32_i2c_priv_s *priv = (FAR struct efr32_i2c_priv_s *)dev;
  gpio_pinset_t scl;
  gpio_pinset_t sda;
  int clocks;
  int ret;

  DEBUGASSERT(priv != NULL && priv->refs > 0);

  scl = priv->config->scl;
  sda = priv->config->sda;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  /* Without the route the pins follow their GPIO DOUT */

  efr32_i2c_hwdisable(priv);
  efr32_gpiowrite(sda, true);
  efr32_gpiowrite(scl, true);
  up_udelay(I2C_RESET_DELAY_US);

  ret = -EIO;
  if (!efr32_i2c_sclhigh(scl))
    {
      goto out;
    }

  for (clocks = 0; clocks < 9 && !efr32_gpioread(sda); clocks++)
    {
      efr32_gpiowrite(scl, false);
      up_udelay(I2C_RESET_DELAY_US);
      efr32_gpiowrite(scl, true);
      up_udelay(I2C_RESET_DELAY_US);

      if (!efr32_i2c_sclhigh(scl))
        {
          goto out;
        }
    }

  if (!efr32_gpioread(sda))
    {
      goto out;
    }

  /* START then STOP, to reset the followers' state machines */

  efr32_gpiowrite(sda, false);
  up_udelay(I2C_RESET_DELAY_US);
  efr32_gpiowrite(scl, false);
  up_udelay(I2C_RESET_DELAY_US);
  efr32_gpiowrite(scl, true);
  up_udelay(I2C_RESET_DELAY_US);
  efr32_gpiowrite(sda, true);
  up_udelay(I2C_RESET_DELAY_US);
  ret = OK;

out:
  if (ret < 0)
    {
      i2cerr("I2C%d bus recovery failed: SCL %d SDA %d\n",
             priv->config->port, efr32_gpioread(scl),
             efr32_gpioread(sda));
    }

  efr32_gpiowrite(sda, true);
  efr32_gpiowrite(scl, true);
  efr32_i2c_hwenable(priv);

  nxmutex_unlock(&priv->lock);
  return ret;
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: efr32_i2cbus_initialize
 *
 * Description:
 *   Initialize one I2C bus as a leader and return its interface.
 *
 ****************************************************************************/

FAR struct i2c_master_s *efr32_i2cbus_initialize(int port)
{
  FAR struct efr32_i2c_priv_s *priv;
  int ret;

  switch (port)
    {
#ifdef CONFIG_EFR32_I2C0
      case 0:
        priv = &g_i2c0priv;
        break;
#endif
#ifdef CONFIG_EFR32_I2C1
      case 1:
        priv = &g_i2c1priv;
        break;
#endif
      default:
        i2cerr("I2C%d is not enabled\n", port);
        return NULL;
    }

  nxmutex_lock(&priv->lock);
  if (priv->refs == 0)
    {
      ret = efr32_i2c_init(priv);
      if (ret < 0)
        {
          nxmutex_unlock(&priv->lock);
          return NULL;
        }
    }

  priv->refs++;
  nxmutex_unlock(&priv->lock);
  return &priv->dev;
}

/****************************************************************************
 * Name: efr32_i2cbus_uninitialize
 *
 * Description:
 *   Release one reference to an I2C bus.
 *
 ****************************************************************************/

int efr32_i2cbus_uninitialize(FAR struct i2c_master_s *dev)
{
  FAR struct efr32_i2c_priv_s *priv = (FAR struct efr32_i2c_priv_s *)dev;

  DEBUGASSERT(priv != NULL);

  nxmutex_lock(&priv->lock);
  if (priv->refs == 0)
    {
      nxmutex_unlock(&priv->lock);
      return -ENODEV;
    }

  if (--priv->refs == 0)
    {
      efr32_i2c_deinit(priv);
    }

  nxmutex_unlock(&priv->lock);
  return OK;
}
