/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_spi.c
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
 * The GD32H7 SPI has the register layout of the STM32H7 SPI: a 16 x 32-bit
 * FIFO per direction and the master transfer started by CTL0.MSTART.
 * This driver uses the SPI as a full-duplex master with the chip selects
 * driven by the board, by polling.
 *
 * Each exchange programs CTL1.TXSIZE with its number of frames, keeps up
 * to GD32_SPI_INFLIGHT frames in flight and waits for STAT.ET.  An
 * endless transfer stopped by CTL0.MSPDR is not used: the suspend never
 * completed (MSTART stayed set, STAT.SPD never rose) after a one-frame
 * exchange.  The SPI is briefly disabled to load each TXSIZE.
 *
 * With CONFIG_GD32H7_SPI_DMA, an exchange of at least
 * CONFIG_GD32H7_SPI_DMA_THRESHOLD frames is moved by two DMA channels and
 * the caller sleeps until the receive channel has stored the last frame.
 * CFG0 and CFG1 are write protected while the SPI is enabled, so a change
 * of the frequency, the mode or the frame size briefly disables it.
 * CFG1.AFCTL is left clear: with it set, the SPI drives the MISO pin too
 * (measured on SPI3/PE13), which fights the slave.  The chip selects are
 * inactive while the SPI is reconfigured, so a floating SCK is harmless.
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/types.h>
#include <inttypes.h>
#include <stdint.h>
#include <stdbool.h>
#include <assert.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/arch.h>
#include <nuttx/cache.h>
#include <nuttx/clock.h>
#include <nuttx/mutex.h>
#include <nuttx/semaphore.h>
#include <nuttx/spi/spi.h>

#include <arch/board/board.h>

#include "arm_internal.h"

#include "chip.h"
#include "gd32h7_gpio.h"
#include "gd32h7_spi.h"
#ifdef CONFIG_GD32H7_SPI_DMA
#  include "gd32h7_dma.h"
#endif
#include "hardware/gd32h7_rcu.h"

#if defined(CONFIG_GD32H7_SPI0) || defined(CONFIG_GD32H7_SPI1) || \
    defined(CONFIG_GD32H7_SPI2) || defined(CONFIG_GD32H7_SPI3) || \
    defined(CONFIG_GD32H7_SPI4) || defined(CONFIG_GD32H7_SPI5)

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Frames written to the TxFIFO and not yet read back from the RxFIFO.  The
 * FIFOs hold 16 frames of up to 16 bits (Table 27-4); half of that keeps
 * the RxFIFO from overflowing.
 */

#define GD32_SPI_INFLIGHT  8

/* Largest message: CTL1.TXSIZE is 16 bits wide */

#define GD32_SPI_MAXFRAMES 0xffff

/* DMA.  The memory address increments only when there is a buffer: a NULL
 * transmit buffer sends the all-ones frame dmaones, a NULL receive buffer
 * discards the frames into dmasink.  The wait for the end of a message is
 * twice its time on the bus plus GD32_SPI_DMA_MARGIN_MS.
 */

#ifdef CONFIG_GD32H7_SPI_DMA
#  define SPI_DMA_CTL_RX          (DMA_CHCTL_TM_P2M | DMA_CHCTL_PRIO_HIGH)
#  define SPI_DMA_CTL_TX          (DMA_CHCTL_TM_M2P | DMA_CHCTL_PRIO_HIGH)
#  define SPI_DMA_CTL_8BIT        (DMA_CHCTL_PWIDTH_8BIT | \
                                   DMA_CHCTL_MWIDTH_8BIT)
#  define SPI_DMA_CTL_16BIT       (DMA_CHCTL_PWIDTH_16BIT | \
                                   DMA_CHCTL_MWIDTH_16BIT)
#  define GD32_SPI_DMA_MARGIN_MS  (100)
#  define GD32_SPI_ET_WAIT_US     (100)
#endif

/* Kernel clock of each SPI.  The board selects it with BOARD_SPIn_CLKSEL,
 * the value of the SPIn field of RCU_CFG5, and gives its frequency in
 * BOARD_SPIn_FREQUENCY.  The default is the reset value: CK_PLL0Q for
 * SPI0..SPI2 and CK_APB2 for SPI3..SPI5.  The prescaler divides it by 2 to
 * 256, so the kernel clock bounds the slowest SCK: an SD card in SPI mode
 * needs 400 kHz or less while it is initialized.
 */

/* CK_PLL0Q, from the PLL0 output that drives CK_SYS (CK_PLL0P) */

#define GD32_SPI_PLL0Q_FREQUENCY \
  (BOARD_SYSCLK_FREQUENCY * BOARD_PLL0_P / BOARD_PLL0_Q)

#ifdef CONFIG_GD32H7_SPI0
#  ifndef BOARD_SPI0_CLKSEL
#    define BOARD_SPI0_CLKSEL      0
#    define BOARD_SPI0_FREQUENCY   GD32_SPI_PLL0Q_FREQUENCY
#  endif
#endif

#ifdef CONFIG_GD32H7_SPI1
#  ifndef BOARD_SPI1_CLKSEL
#    define BOARD_SPI1_CLKSEL      0
#    define BOARD_SPI1_FREQUENCY   GD32_SPI_PLL0Q_FREQUENCY
#  endif
#endif

#ifdef CONFIG_GD32H7_SPI2
#  ifndef BOARD_SPI2_CLKSEL
#    define BOARD_SPI2_CLKSEL      0
#    define BOARD_SPI2_FREQUENCY   GD32_SPI_PLL0Q_FREQUENCY
#  endif
#endif

#ifdef CONFIG_GD32H7_SPI3
#  ifndef BOARD_SPI3_CLKSEL
#    define BOARD_SPI3_CLKSEL      0
#    define BOARD_SPI3_FREQUENCY   BOARD_PCLK2_FREQUENCY
#  endif
#endif

#ifdef CONFIG_GD32H7_SPI4
#  ifndef BOARD_SPI4_CLKSEL
#    define BOARD_SPI4_CLKSEL      0
#    define BOARD_SPI4_FREQUENCY   BOARD_PCLK2_FREQUENCY
#  endif
#endif

#ifdef CONFIG_GD32H7_SPI5
#  ifndef BOARD_SPI5_CLKSEL
#    define BOARD_SPI5_CLKSEL      0
#    define BOARD_SPI5_FREQUENCY   BOARD_PCLK2_FREQUENCY
#  endif
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gd32_spidev_s
{
  struct spi_dev_s dev;     /* Externally visible part of the SPI interface */
  uint32_t base;            /* SPI register base address */
  uint32_t kerclk;          /* Kernel clock frequency */
  uint32_t en_reg;          /* RCU clock enable register */
  uint32_t rst_reg;         /* RCU reset register */
  uint32_t rcu_bit;         /* Bit of the SPI in en_reg and rst_reg */
  uint32_t sel_mask;        /* Kernel clock selection field in RCU_CFG5 */
  uint32_t sel_val;         /* Kernel clock selection value */
  uint32_t sck_pin;         /* GPIO configuration of SCK */
  uint32_t miso_pin;        /* GPIO configuration of MISO */
  uint32_t mosi_pin;        /* GPIO configuration of MOSI */
  mutex_t  lock;            /* Held while the bus is locked */
  bool     initialized;     /* The bus has been initialized */
  uint32_t frequency;       /* Requested frequency */
  uint32_t actual;          /* Actual frequency */
  uint8_t  nbits;           /* Width of the frames, 4..16 */
  uint8_t  mode;            /* Mode 0..3 */
#ifdef CONFIG_GD32H7_SPI_DMA
  uint8_t  dmareq_rx;       /* DMAMUX request of the receiver */
  uint8_t  dmareq_tx;       /* DMAMUX request of the transmitter */
  DMA_HANDLE rxdma;         /* Receive DMA channel */
  DMA_HANDLE txdma;         /* Transmit DMA channel */
  sem_t    dmawait;         /* Posted at the end of a DMA message */
  volatile bool dmadone;    /* dmawait was posted for this message */
  volatile uint8_t dmaerr;  /* DMA_STATUS_ERROR bits of this message */
  uint16_t dmaones;         /* Frame sent for a NULL transmit buffer */
  uint16_t dmasink;         /* Frames received into a NULL buffer */
#endif
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static inline uint32_t gd32_spi_getreg(struct gd32_spidev_s *priv,
                                       uint32_t offset);
static inline void gd32_spi_putreg(struct gd32_spidev_s *priv,
                                   uint32_t offset, uint32_t value);
static void gd32_spi_reconfig(struct gd32_spidev_s *priv, uint32_t offset,
                              uint32_t clrbits, uint32_t setbits);

static int      gd32_spi_lock(struct spi_dev_s *dev, bool lock);
static uint32_t gd32_spi_setfrequency(struct spi_dev_s *dev,
                                      uint32_t frequency);
static void     gd32_spi_setmode(struct spi_dev_s *dev,
                                 enum spi_mode_e mode);
static void     gd32_spi_setbits(struct spi_dev_s *dev, int nbits);
static uint32_t gd32_spi_send(struct spi_dev_s *dev, uint32_t wd);
#ifdef CONFIG_SPI_EXCHANGE
static int      gd32_spi_exchange(struct spi_dev_s *dev,
                                  const void *txbuffer, void *rxbuffer,
                                  size_t nwords);
#else
static void     gd32_spi_sndblock(struct spi_dev_s *dev,
                                  const void *txbuffer, size_t nwords);
static void     gd32_spi_recvblock(struct spi_dev_s *dev, void *rxbuffer,
                                   size_t nwords);
#endif
static int      gd32_spi_transfer(struct gd32_spidev_s *priv,
                                  const void *txbuffer, void *rxbuffer,
                                  size_t nwords);

#ifdef CONFIG_GD32H7_SPI_DMA
static bool     gd32_spi_dma_usable(struct gd32_spidev_s *priv,
                                    const void *txbuffer, void *rxbuffer,
                                    size_t nwords);
static int      gd32_spi_dma_transfer(struct gd32_spidev_s *priv,
                                      const void *txbuffer, void *rxbuffer,
                                      size_t nwords);
static void     gd32_spi_dma_callback(DMA_HANDLE handle, uint8_t status,
                                      void *arg);
#endif

static void     gd32_spi_bus_initialize(struct gd32_spidev_s *priv);

/****************************************************************************
 * Private Data
 ****************************************************************************/

#ifdef CONFIG_GD32H7_SPI0
static const struct spi_ops_s g_spi0ops =
{
  .lock              = gd32_spi_lock,
  .select            = gd32_spi0select,
  .setfrequency      = gd32_spi_setfrequency,
  .setmode           = gd32_spi_setmode,
  .setbits           = gd32_spi_setbits,
  .status            = gd32_spi0status,
#ifdef CONFIG_SPI_CMDDATA
  .cmddata           = gd32_spi0cmddata,
#endif
  .send              = gd32_spi_send,
#ifdef CONFIG_SPI_EXCHANGE
  .exchange          = gd32_spi_exchange,
#else
  .sndblock          = gd32_spi_sndblock,
  .recvblock         = gd32_spi_recvblock,
#endif
  .registercallback  = NULL,
};

static struct gd32_spidev_s g_spi0dev =
{
  .dev               =
  {
    .ops             = &g_spi0ops,
  },
  .base              = GD32H7_SPI0_BASE,
  .kerclk            = BOARD_SPI0_FREQUENCY,
  .en_reg            = GD32H7_RCU_APB2EN,
  .rst_reg           = GD32H7_RCU_APB2RST,
  .rcu_bit           = RCU_APB2EN_SPI0EN,
  .sel_mask          = RCU_CFG5_SPI0SEL_MASK,
  .sel_val           = BOARD_SPI0_CLKSEL << RCU_CFG5_SPI0SEL_SHIFT,
  .sck_pin           = GPIO_SPI0_SCK,
  .miso_pin          = GPIO_SPI0_MISO,
  .mosi_pin          = GPIO_SPI0_MOSI,
  .lock              = NXMUTEX_INITIALIZER,
#ifdef CONFIG_GD32H7_SPI_DMA
  .dmareq_rx         = DMAMUX_REQ_SPI0_RX,
  .dmareq_tx         = DMAMUX_REQ_SPI0_TX,
#endif
};
#endif

#ifdef CONFIG_GD32H7_SPI1
static const struct spi_ops_s g_spi1ops =
{
  .lock              = gd32_spi_lock,
  .select            = gd32_spi1select,
  .setfrequency      = gd32_spi_setfrequency,
  .setmode           = gd32_spi_setmode,
  .setbits           = gd32_spi_setbits,
  .status            = gd32_spi1status,
#ifdef CONFIG_SPI_CMDDATA
  .cmddata           = gd32_spi1cmddata,
#endif
  .send              = gd32_spi_send,
#ifdef CONFIG_SPI_EXCHANGE
  .exchange          = gd32_spi_exchange,
#else
  .sndblock          = gd32_spi_sndblock,
  .recvblock         = gd32_spi_recvblock,
#endif
  .registercallback  = NULL,
};

static struct gd32_spidev_s g_spi1dev =
{
  .dev               =
  {
    .ops             = &g_spi1ops,
  },
  .base              = GD32H7_SPI1_BASE,
  .kerclk            = BOARD_SPI1_FREQUENCY,
  .en_reg            = GD32H7_RCU_APB1EN,
  .rst_reg           = GD32H7_RCU_APB1RST,
  .rcu_bit           = RCU_APB1EN_SPI1EN,
  .sel_mask          = RCU_CFG5_SPI1SEL_MASK,
  .sel_val           = BOARD_SPI1_CLKSEL << RCU_CFG5_SPI1SEL_SHIFT,
  .sck_pin           = GPIO_SPI1_SCK,
  .miso_pin          = GPIO_SPI1_MISO,
  .mosi_pin          = GPIO_SPI1_MOSI,
  .lock              = NXMUTEX_INITIALIZER,
#ifdef CONFIG_GD32H7_SPI_DMA
  .dmareq_rx         = DMAMUX_REQ_SPI1_RX,
  .dmareq_tx         = DMAMUX_REQ_SPI1_TX,
#endif
};
#endif

#ifdef CONFIG_GD32H7_SPI2
static const struct spi_ops_s g_spi2ops =
{
  .lock              = gd32_spi_lock,
  .select            = gd32_spi2select,
  .setfrequency      = gd32_spi_setfrequency,
  .setmode           = gd32_spi_setmode,
  .setbits           = gd32_spi_setbits,
  .status            = gd32_spi2status,
#ifdef CONFIG_SPI_CMDDATA
  .cmddata           = gd32_spi2cmddata,
#endif
  .send              = gd32_spi_send,
#ifdef CONFIG_SPI_EXCHANGE
  .exchange          = gd32_spi_exchange,
#else
  .sndblock          = gd32_spi_sndblock,
  .recvblock         = gd32_spi_recvblock,
#endif
  .registercallback  = NULL,
};

static struct gd32_spidev_s g_spi2dev =
{
  .dev               =
  {
    .ops             = &g_spi2ops,
  },
  .base              = GD32H7_SPI2_BASE,
  .kerclk            = BOARD_SPI2_FREQUENCY,
  .en_reg            = GD32H7_RCU_APB1EN,
  .rst_reg           = GD32H7_RCU_APB1RST,
  .rcu_bit           = RCU_APB1EN_SPI2EN,
  .sel_mask          = RCU_CFG5_SPI2SEL_MASK,
  .sel_val           = BOARD_SPI2_CLKSEL << RCU_CFG5_SPI2SEL_SHIFT,
  .sck_pin           = GPIO_SPI2_SCK,
  .miso_pin          = GPIO_SPI2_MISO,
  .mosi_pin          = GPIO_SPI2_MOSI,
  .lock              = NXMUTEX_INITIALIZER,
#ifdef CONFIG_GD32H7_SPI_DMA
  .dmareq_rx         = DMAMUX_REQ_SPI2_RX,
  .dmareq_tx         = DMAMUX_REQ_SPI2_TX,
#endif
};
#endif

#ifdef CONFIG_GD32H7_SPI3
static const struct spi_ops_s g_spi3ops =
{
  .lock              = gd32_spi_lock,
  .select            = gd32_spi3select,
  .setfrequency      = gd32_spi_setfrequency,
  .setmode           = gd32_spi_setmode,
  .setbits           = gd32_spi_setbits,
  .status            = gd32_spi3status,
#ifdef CONFIG_SPI_CMDDATA
  .cmddata           = gd32_spi3cmddata,
#endif
  .send              = gd32_spi_send,
#ifdef CONFIG_SPI_EXCHANGE
  .exchange          = gd32_spi_exchange,
#else
  .sndblock          = gd32_spi_sndblock,
  .recvblock         = gd32_spi_recvblock,
#endif
  .registercallback  = NULL,
};

static struct gd32_spidev_s g_spi3dev =
{
  .dev               =
  {
    .ops             = &g_spi3ops,
  },
  .base              = GD32H7_SPI3_BASE,
  .kerclk            = BOARD_SPI3_FREQUENCY,
  .en_reg            = GD32H7_RCU_APB2EN,
  .rst_reg           = GD32H7_RCU_APB2RST,
  .rcu_bit           = RCU_APB2EN_SPI3EN,
  .sel_mask          = RCU_CFG5_SPI3SEL_MASK,
  .sel_val           = BOARD_SPI3_CLKSEL << RCU_CFG5_SPI3SEL_SHIFT,
  .sck_pin           = GPIO_SPI3_SCK,
  .miso_pin          = GPIO_SPI3_MISO,
  .mosi_pin          = GPIO_SPI3_MOSI,
  .lock              = NXMUTEX_INITIALIZER,
#ifdef CONFIG_GD32H7_SPI_DMA
  .dmareq_rx         = DMAMUX_REQ_SPI3_RX,
  .dmareq_tx         = DMAMUX_REQ_SPI3_TX,
#endif
};
#endif

#ifdef CONFIG_GD32H7_SPI4
static const struct spi_ops_s g_spi4ops =
{
  .lock              = gd32_spi_lock,
  .select            = gd32_spi4select,
  .setfrequency      = gd32_spi_setfrequency,
  .setmode           = gd32_spi_setmode,
  .setbits           = gd32_spi_setbits,
  .status            = gd32_spi4status,
#ifdef CONFIG_SPI_CMDDATA
  .cmddata           = gd32_spi4cmddata,
#endif
  .send              = gd32_spi_send,
#ifdef CONFIG_SPI_EXCHANGE
  .exchange          = gd32_spi_exchange,
#else
  .sndblock          = gd32_spi_sndblock,
  .recvblock         = gd32_spi_recvblock,
#endif
  .registercallback  = NULL,
};

static struct gd32_spidev_s g_spi4dev =
{
  .dev               =
  {
    .ops             = &g_spi4ops,
  },
  .base              = GD32H7_SPI4_BASE,
  .kerclk            = BOARD_SPI4_FREQUENCY,
  .en_reg            = GD32H7_RCU_APB2EN,
  .rst_reg           = GD32H7_RCU_APB2RST,
  .rcu_bit           = RCU_APB2EN_SPI4EN,
  .sel_mask          = RCU_CFG5_SPI4SEL_MASK,
  .sel_val           = BOARD_SPI4_CLKSEL << RCU_CFG5_SPI4SEL_SHIFT,
  .sck_pin           = GPIO_SPI4_SCK,
  .miso_pin          = GPIO_SPI4_MISO,
  .mosi_pin          = GPIO_SPI4_MOSI,
  .lock              = NXMUTEX_INITIALIZER,
#ifdef CONFIG_GD32H7_SPI_DMA
  .dmareq_rx         = DMAMUX_REQ_SPI4_RX,
  .dmareq_tx         = DMAMUX_REQ_SPI4_TX,
#endif
};
#endif

#ifdef CONFIG_GD32H7_SPI5
static const struct spi_ops_s g_spi5ops =
{
  .lock              = gd32_spi_lock,
  .select            = gd32_spi5select,
  .setfrequency      = gd32_spi_setfrequency,
  .setmode           = gd32_spi_setmode,
  .setbits           = gd32_spi_setbits,
  .status            = gd32_spi5status,
#ifdef CONFIG_SPI_CMDDATA
  .cmddata           = gd32_spi5cmddata,
#endif
  .send              = gd32_spi_send,
#ifdef CONFIG_SPI_EXCHANGE
  .exchange          = gd32_spi_exchange,
#else
  .sndblock          = gd32_spi_sndblock,
  .recvblock         = gd32_spi_recvblock,
#endif
  .registercallback  = NULL,
};

static struct gd32_spidev_s g_spi5dev =
{
  .dev               =
  {
    .ops             = &g_spi5ops,
  },
  .base              = GD32H7_SPI5_BASE,
  .kerclk            = BOARD_SPI5_FREQUENCY,
  .en_reg            = GD32H7_RCU_APB2EN,
  .rst_reg           = GD32H7_RCU_APB2RST,
  .rcu_bit           = RCU_APB2EN_SPI5EN,
  .sel_mask          = RCU_CFG5_SPI5SEL_MASK,
  .sel_val           = BOARD_SPI5_CLKSEL << RCU_CFG5_SPI5SEL_SHIFT,
  .sck_pin           = GPIO_SPI5_SCK,
  .miso_pin          = GPIO_SPI5_MISO,
  .mosi_pin          = GPIO_SPI5_MOSI,
  .lock              = NXMUTEX_INITIALIZER,
#ifdef CONFIG_GD32H7_SPI_DMA
  .dmareq_rx         = DMAMUX_REQ_SPI5_RX,
  .dmareq_tx         = DMAMUX_REQ_SPI5_TX,
#endif
};
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_spi_getreg
 ****************************************************************************/

static inline uint32_t gd32_spi_getreg(struct gd32_spidev_s *priv,
                                       uint32_t offset)
{
  return getreg32(priv->base + offset);
}

/****************************************************************************
 * Name: gd32_spi_putreg
 ****************************************************************************/

static inline void gd32_spi_putreg(struct gd32_spidev_s *priv,
                                   uint32_t offset, uint32_t value)
{
  putreg32(value, priv->base + offset);
}

/****************************************************************************
 * Name: gd32_spi_reconfig
 *
 * Description:
 *   Modify CFG0 or CFG1, which are write protected while the SPI is
 *   enabled: disable the SPI, modify the register and enable it again.
 *   Disabling the SPI also flushes both FIFOs.
 *
 ****************************************************************************/

static void gd32_spi_reconfig(struct gd32_spidev_s *priv, uint32_t offset,
                              uint32_t clrbits, uint32_t setbits)
{
  modifyreg32(priv->base + GD32H7_SPI_CTL0_OFFSET, SPI_CTL0_SPIEN, 0);
  modifyreg32(priv->base + offset, clrbits, setbits);
  modifyreg32(priv->base + GD32H7_SPI_CTL0_OFFSET, 0, SPI_CTL0_SPIEN);
}

/****************************************************************************
 * Name: gd32_spi_lock
 *
 * Description:
 *   Lock or unlock the bus for the exclusive use of one device driver
 *   across several transfers.
 *
 ****************************************************************************/

static int gd32_spi_lock(struct spi_dev_s *dev, bool lock)
{
  struct gd32_spidev_s *priv = (struct gd32_spidev_s *)dev;

  if (lock)
    {
      return nxmutex_lock(&priv->lock);
    }

  return nxmutex_unlock(&priv->lock);
}

/****************************************************************************
 * Name: gd32_spi_setfrequency
 *
 * Description:
 *   Select the fastest SCK that does not exceed the requested frequency:
 *   the kernel clock divided by 2, 4, ... 256.  A request below the kernel
 *   clock divided by 256 gets that slowest SCK.
 *
 * Returned Value:
 *   The actual frequency
 *
 ****************************************************************************/

static uint32_t gd32_spi_setfrequency(struct spi_dev_s *dev,
                                      uint32_t frequency)
{
  struct gd32_spidev_s *priv = (struct gd32_spidev_s *)dev;
  uint32_t psc;

  if (frequency == priv->frequency)
    {
      return priv->actual;
    }

  for (psc = 0; psc < 7; psc++)
    {
      if ((priv->kerclk >> (psc + 1)) <= frequency)
        {
          break;
        }
    }

  gd32_spi_reconfig(priv, GD32H7_SPI_CFG0_OFFSET, SPI_CFG0_PSC_MASK,
                    SPI_CFG0_PSC(psc));

  priv->frequency = frequency;
  priv->actual    = priv->kerclk >> (psc + 1);

  spiinfo("Frequency %" PRIu32 "->%" PRIu32 "\n", frequency, priv->actual);
  return priv->actual;
}

/****************************************************************************
 * Name: gd32_spi_setmode
 ****************************************************************************/

static void gd32_spi_setmode(struct spi_dev_s *dev, enum spi_mode_e mode)
{
  struct gd32_spidev_s *priv = (struct gd32_spidev_s *)dev;
  uint32_t setbits;

  if (mode == priv->mode)
    {
      return;
    }

  switch (mode)
    {
      case SPIDEV_MODE0: /* CPOL=0; CPHA=0 */
        setbits = 0;
        break;

      case SPIDEV_MODE1: /* CPOL=0; CPHA=1 */
        setbits = SPI_CFG1_CKPH;
        break;

      case SPIDEV_MODE2: /* CPOL=1; CPHA=0 */
        setbits = SPI_CFG1_CKPL;
        break;

      case SPIDEV_MODE3: /* CPOL=1; CPHA=1 */
        setbits = SPI_CFG1_CKPL | SPI_CFG1_CKPH;
        break;

      default:
        return;
    }

  gd32_spi_reconfig(priv, GD32H7_SPI_CFG1_OFFSET,
                    SPI_CFG1_CKPL | SPI_CFG1_CKPH, setbits);
  priv->mode = mode;
}

/****************************************************************************
 * Name: gd32_spi_setbits
 *
 * Description:
 *   Set the width of the frames, 4 to 16 bits.  Frames of up to 8 bits are
 *   accessed by byte (CFG0.BYTEN), wider ones by half-word: a wider access
 *   would pack several frames into one FIFO access.
 *
 ****************************************************************************/

static void gd32_spi_setbits(struct spi_dev_s *dev, int nbits)
{
  struct gd32_spidev_s *priv = (struct gd32_spidev_s *)dev;
  uint32_t setbits;

  if (nbits == priv->nbits || nbits < 4 || nbits > 16)
    {
      return;
    }

  setbits = SPI_CFG0_DZ(nbits);
  if (nbits <= 8)
    {
      setbits |= SPI_CFG0_BYTEN;
    }

  gd32_spi_reconfig(priv, GD32H7_SPI_CFG0_OFFSET,
                    SPI_CFG0_DZ_MASK | SPI_CFG0_FIFOLVL_MASK |
                    SPI_CFG0_BYTEN | SPI_CFG0_WORDEN, setbits);
  priv->nbits = nbits;
}

/****************************************************************************
 * Name: gd32_spi_transfer
 *
 * Description:
 *   Exchange nwords frames.  A NULL txbuffer sends all ones; a NULL
 *   rxbuffer discards the received frames.
 *
 ****************************************************************************/

static int gd32_spi_transfer(struct gd32_spidev_s *priv,
                             const void *txbuffer, void *rxbuffer,
                             size_t nwords)
{
  const uint8_t *src8 = txbuffer;
  const uint16_t *src16 = txbuffer;
  uint8_t *dst8 = rxbuffer;
  uint16_t *dst16 = rxbuffer;
  uintptr_t tdata = priv->base + GD32H7_SPI_TDATA_OFFSET;
  uintptr_t rdata = priv->base + GD32H7_SPI_RDATA_OFFSET;
  bool wide = priv->nbits > 8;
  size_t ntx = 0;
  size_t nrx = 0;
  size_t end;
  uint32_t stat;
  uint32_t err = 0;
  uint16_t word;

#ifdef CONFIG_GD32H7_SPI_DMA
  if (gd32_spi_dma_usable(priv, txbuffer, rxbuffer, nwords))
    {
      return gd32_spi_dma_transfer(priv, txbuffer, rxbuffer, nwords);
    }
#endif

  while (nrx < nwords)
    {
      /* One message of at most GD32_SPI_MAXFRAMES frames; the master
       * stops by itself (ET) when TXSIZE frames were exchanged.  The
       * frame counter only takes a new TXSIZE while the SPI is disabled:
       * written with SPIEN set, a 512-frame message still ended after one
       * frame, the size of the message before it.
       */

      end = nwords - nrx;
      if (end > GD32_SPI_MAXFRAMES)
        {
          end = GD32_SPI_MAXFRAMES;
        }

      modifyreg32(priv->base + GD32H7_SPI_CTL0_OFFSET, SPI_CTL0_SPIEN, 0);
      gd32_spi_putreg(priv, GD32H7_SPI_CTL1_OFFSET, end);
      modifyreg32(priv->base + GD32H7_SPI_CTL0_OFFSET, 0, SPI_CTL0_SPIEN);
      end += nrx;

      gd32_spi_putreg(priv, GD32H7_SPI_STATC_OFFSET, SPI_STATC_ALL);
      modifyreg32(priv->base + GD32H7_SPI_CTL0_OFFSET, 0, SPI_CTL0_MSTART);

      while (nrx < end)
        {
          stat = gd32_spi_getreg(priv, GD32H7_SPI_STAT_OFFSET);

          /* Feed the TxFIFO while there is room and not too many frames
           * in flight.
           */

          if (ntx < end && ntx - nrx < GD32_SPI_INFLIGHT &&
              (stat & SPI_STAT_TP) != 0)
            {
              if (wide)
                {
                  putreg16(src16 != NULL ? src16[ntx] : 0xffff, tdata);
                }
              else
                {
                  putreg8(src8 != NULL ? src8[ntx] : 0xff, tdata);
                }

              ntx++;
            }

          /* Drain the RxFIFO */

          if ((stat & SPI_STAT_RP) != 0)
            {
              if (wide)
                {
                  word = getreg16(rdata);
                  if (dst16 != NULL)
                    {
                      dst16[nrx] = word;
                    }
                }
              else
                {
                  word = getreg8(rdata);
                  if (dst8 != NULL)
                    {
                      dst8[nrx] = (uint8_t)word;
                    }
                }

              nrx++;
            }
        }

      /* Every frame was received, so the end of the message is close */

      do
        {
          stat = gd32_spi_getreg(priv, GD32H7_SPI_STAT_OFFSET);
        }
      while ((stat & SPI_STAT_ET) == 0);

      err |= stat & (SPI_STAT_RXORERR | SPI_STAT_CONFERR);
      gd32_spi_putreg(priv, GD32H7_SPI_STATC_OFFSET, SPI_STATC_ALL);
    }

  if (err != 0)
    {
      spierr("ERROR: STAT=0x%08" PRIx32 "\n", err);
      return -EIO;
    }

  return OK;
}

#ifdef CONFIG_GD32H7_SPI_DMA
/****************************************************************************
 * Name: gd32_spi_dma_usable
 *
 * Description:
 *   Check if the DMA can move an exchange: long enough, buffers reachable
 *   by the DMA, no transmit buffer of 8-bit words in the SDRAM (see
 *   gd32_dma_narrow_read_ok()) and a caller that can sleep.
 *
 ****************************************************************************/

static bool gd32_spi_dma_usable(struct gd32_spidev_s *priv,
                                const void *txbuffer, void *rxbuffer,
                                size_t nwords)
{
  size_t nbytes = priv->nbits > 8 ? nwords * 2 : nwords;

  if (priv->rxdma == NULL || nwords < CONFIG_GD32H7_SPI_DMA_THRESHOLD ||
      up_interrupt_context())
    {
      return false;
    }

  if ((txbuffer != NULL &&
       !gd32_dma_capable((uintptr_t)txbuffer, nbytes)) ||
      (txbuffer != NULL && priv->nbits <= 8 &&
       !gd32_dma_narrow_read_ok((uintptr_t)txbuffer, nbytes)) ||
      (rxbuffer != NULL &&
       !gd32_dma_capable((uintptr_t)rxbuffer, nbytes)))
    {
      return false;
    }

#if defined(CONFIG_ARCH_DCACHE) && \
    !defined(CONFIG_ARCH_DCACHE_WRITETHROUGH)
  /* With a write-back cache, invalidating a line that the receive buffer
   * shares with other data would lose the dirty data of the neighbours.
   */

  if (rxbuffer != NULL &&
      (((uintptr_t)rxbuffer | nbytes) & (up_get_dcache_linesize() - 1)) != 0)
    {
      return false;
    }
#endif

  return true;
}

/****************************************************************************
 * Name: gd32_spi_dma_transfer
 *
 * Description:
 *   Exchange nwords frames by DMA, in messages of at most
 *   GD32_SPI_MAXFRAMES frames.  The receive channel is started before the
 *   SPI is enabled (UM 27.3.8), the transmit channel after it, then the
 *   master is started and the caller sleeps until the receive channel is
 *   done.
 *
 ****************************************************************************/

static int gd32_spi_dma_transfer(struct gd32_spidev_s *priv,
                                 const void *txbuffer, void *rxbuffer,
                                 size_t nwords)
{
  struct gd32_dma_config_s rxcfg;
  struct gd32_dma_config_s txcfg;
  const uint8_t *src = txbuffer;
  uint8_t *dst = rxbuffer;
  uintptr_t ctl0 = priv->base + GD32H7_SPI_CTL0_OFFSET;
  uintptr_t cfg0 = priv->base + GD32H7_SPI_CFG0_OFFSET;
  size_t size = priv->nbits > 8 ? 2 : 1;
  uint32_t width = size == 2 ? SPI_DMA_CTL_16BIT : SPI_DMA_CTL_8BIT;
  uint32_t stat = 0;
  uint64_t us;
  size_t n;
  int ret = OK;
  int i;

  if (src != NULL)
    {
      up_clean_dcache((uintptr_t)src, (uintptr_t)src + nwords * size);
    }

  while (nwords > 0 && ret >= 0)
    {
      n = nwords > GD32_SPI_MAXFRAMES ? GD32_SPI_MAXFRAMES : nwords;

      rxcfg.paddr = priv->base + GD32H7_SPI_RDATA_OFFSET;
      rxcfg.maddr = dst != NULL ? (uintptr_t)dst :
                                  (uintptr_t)&priv->dmasink;
      rxcfg.ndata = n;
      rxcfg.ctl   = SPI_DMA_CTL_RX | width |
                    (dst != NULL ? DMA_CHCTL_MNAGA : 0);
      rxcfg.fctl  = 0;

      txcfg.paddr = priv->base + GD32H7_SPI_TDATA_OFFSET;
      txcfg.maddr = src != NULL ? (uintptr_t)src :
                                  (uintptr_t)&priv->dmaones;
      txcfg.ndata = n;
      txcfg.ctl   = SPI_DMA_CTL_TX | width |
                    (src != NULL ? DMA_CHCTL_MNAGA : 0);
      txcfg.fctl  = 0;

      if (dst != NULL)
        {
          up_invalidate_dcache((uintptr_t)dst, (uintptr_t)dst + n * size);
        }

      ret = gd32_dma_setup(priv->rxdma, &rxcfg);
      if (ret >= 0)
        {
          ret = gd32_dma_setup(priv->txdma, &txcfg);
        }

      if (ret < 0)
        {
          spierr("ERROR: DMA setup failed: %d\n", ret);
          break;
        }

      priv->dmadone = false;
      priv->dmaerr  = 0;

      /* TXSIZE is loaded while the SPI is disabled (see
       * gd32_spi_transfer); DMATEN and DMAREN may be changed at any time.
       * The transmit requests are enabled only once the SPI is enabled:
       * the frames that the DMA wrote to TDATA before were lost (CTXSIZE
       * stayed at 3 after the transmit channel was done).
       */

      modifyreg32(ctl0, SPI_CTL0_SPIEN, 0);
      gd32_spi_putreg(priv, GD32H7_SPI_CTL1_OFFSET, n);
      modifyreg32(cfg0, 0, SPI_CFG0_DMAREN);
      gd32_dma_start(priv->rxdma, gd32_spi_dma_callback, priv, false);
      modifyreg32(ctl0, 0, SPI_CTL0_SPIEN);
      gd32_dma_start(priv->txdma, gd32_spi_dma_callback, priv, false);
      modifyreg32(cfg0, 0, SPI_CFG0_DMATEN);
      gd32_spi_putreg(priv, GD32H7_SPI_STATC_OFFSET, SPI_STATC_ALL);
      modifyreg32(ctl0, 0, SPI_CTL0_MSTART);

      /* Sleep until the receive channel stored the last frame */

      us  = (uint64_t)n * priv->nbits * 2 * USEC_PER_SEC /
            (priv->actual != 0 ? priv->actual : 1) +
            GD32_SPI_DMA_MARGIN_MS * USEC_PER_MSEC;
      ret = nxsem_tickwait_uninterruptible(&priv->dmawait, USEC2TICK(us));
      if (ret < 0)
        {
          spierr("ERROR: DMA timeout, rx %zu tx %zu left, STAT=0x%08"
                 PRIx32 "\n", gd32_dma_residual(priv->rxdma),
                 gd32_dma_residual(priv->txdma),
                 gd32_spi_getreg(priv, GD32H7_SPI_STAT_OFFSET));
        }
      else if (priv->dmaerr != 0)
        {
          spierr("ERROR: DMA error, status=0x%02x\n", priv->dmaerr);
          ret = -EIO;
        }
      else
        {
          /* Every frame was received, so the end of the message is
           * close.
           */

          for (i = 0; ; i++)
            {
              stat = gd32_spi_getreg(priv, GD32H7_SPI_STAT_OFFSET);
              if ((stat & SPI_STAT_ET) != 0)
                {
                  break;
                }

              if (i >= GD32_SPI_ET_WAIT_US)
                {
                  spierr("ERROR: no end of transfer, STAT=0x%08" PRIx32
                         "\n", stat);
                  ret = -EIO;
                  break;
                }

              up_udelay(1);
            }

          if ((stat & (SPI_STAT_RXORERR | SPI_STAT_CONFERR)) != 0)
            {
              spierr("ERROR: STAT=0x%08" PRIx32 "\n", stat);
              ret = -EIO;
            }
        }

      /* Stop the DMA.  After a failure the master may still run: disabling
       * the SPI stops it and flushes the FIFOs.
       */

      modifyreg32(cfg0, SPI_CFG0_DMATEN | SPI_CFG0_DMAREN, 0);
      gd32_dma_stop(priv->txdma);
      gd32_dma_stop(priv->rxdma);

      if (ret < 0)
        {
          modifyreg32(ctl0, SPI_CTL0_SPIEN, 0);
          modifyreg32(ctl0, 0, SPI_CTL0_SPIEN);
        }

      gd32_spi_putreg(priv, GD32H7_SPI_STATC_OFFSET, SPI_STATC_ALL);

      if (dst != NULL)
        {
          up_invalidate_dcache((uintptr_t)dst, (uintptr_t)dst + n * size);
          dst += n * size;
        }

      if (src != NULL)
        {
          src += n * size;
        }

      nwords -= n;
    }

  return ret < 0 ? ret : OK;
}

/****************************************************************************
 * Name: gd32_spi_dma_callback
 *
 * Description:
 *   DMA channel interrupt: wake up the caller when the receive channel is
 *   done or when either channel fails.
 *
 ****************************************************************************/

static void gd32_spi_dma_callback(DMA_HANDLE handle, uint8_t status,
                                  void *arg)
{
  struct gd32_spidev_s *priv = arg;

  if ((status & DMA_STATUS_ERROR) != 0)
    {
      priv->dmaerr |= status & DMA_STATUS_ERROR;
    }
  else if (handle != priv->rxdma || (status & DMA_STATUS_FULL) == 0)
    {
      return;
    }

  if (!priv->dmadone)
    {
      priv->dmadone = true;
      nxsem_post(&priv->dmawait);
    }
}
#endif /* CONFIG_GD32H7_SPI_DMA */

/****************************************************************************
 * Name: gd32_spi_send
 ****************************************************************************/

static uint32_t gd32_spi_send(struct spi_dev_s *dev, uint32_t wd)
{
  struct gd32_spidev_s *priv = (struct gd32_spidev_s *)dev;
  uint16_t txword = (uint16_t)wd;
  uint16_t rxword = 0;
  uint8_t txbyte = (uint8_t)wd;
  uint8_t rxbyte = 0;

  if (priv->nbits > 8)
    {
      gd32_spi_transfer(priv, &txword, &rxword, 1);
      return rxword;
    }

  gd32_spi_transfer(priv, &txbyte, &rxbyte, 1);
  return rxbyte;
}

#ifdef CONFIG_SPI_EXCHANGE
/****************************************************************************
 * Name: gd32_spi_exchange
 ****************************************************************************/

static int gd32_spi_exchange(struct spi_dev_s *dev, const void *txbuffer,
                             void *rxbuffer, size_t nwords)
{
  return gd32_spi_transfer((struct gd32_spidev_s *)dev, txbuffer, rxbuffer,
                           nwords);
}
#else
/****************************************************************************
 * Name: gd32_spi_sndblock
 ****************************************************************************/

static void gd32_spi_sndblock(struct spi_dev_s *dev, const void *txbuffer,
                              size_t nwords)
{
  gd32_spi_transfer((struct gd32_spidev_s *)dev, txbuffer, NULL, nwords);
}

/****************************************************************************
 * Name: gd32_spi_recvblock
 ****************************************************************************/

static void gd32_spi_recvblock(struct spi_dev_s *dev, void *rxbuffer,
                               size_t nwords)
{
  gd32_spi_transfer((struct gd32_spidev_s *)dev, NULL, rxbuffer, nwords);
}
#endif

/****************************************************************************
 * Name: gd32_spi_bus_initialize
 *
 * Description:
 *   Clock, reset and configure the SPI: full-duplex master, mode 0, 8-bit
 *   frames, MSB first and NSS managed by software (NSSI = 1).  With
 *   CONFIG_GD32H7_SPI_DMA, reserve the two DMA channels.
 *
 ****************************************************************************/

static void gd32_spi_bus_initialize(struct gd32_spidev_s *priv)
{
  /* Select the kernel clock, then enable and reset the SPI */

  modifyreg32(GD32H7_RCU_CFG5, priv->sel_mask, priv->sel_val);
  modifyreg32(priv->en_reg, 0, priv->rcu_bit);
  modifyreg32(priv->rst_reg, 0, priv->rcu_bit);
  modifyreg32(priv->rst_reg, priv->rcu_bit, 0);

  /* Configure the pins */

  gd32_gpio_config(priv->sck_pin);
  gd32_gpio_config(priv->miso_pin);
  gd32_gpio_config(priv->mosi_pin);

  /* SPI mode (not I2S), master, NSS by software */

  modifyreg32(priv->base + GD32H7_SPI_I2SCTL_OFFSET, SPI_I2SCTL_I2SSEL, 0);
  gd32_spi_putreg(priv, GD32H7_SPI_CTL0_OFFSET, SPI_CTL0_NSSI);
  gd32_spi_putreg(priv, GD32H7_SPI_CTL1_OFFSET, 0);
  gd32_spi_putreg(priv, GD32H7_SPI_CFG0_OFFSET,
                  SPI_CFG0_DZ(8) | SPI_CFG0_BYTEN | SPI_CFG0_PSC(7));
  gd32_spi_putreg(priv, GD32H7_SPI_CFG1_OFFSET,
                  SPI_CFG1_NSSIM | SPI_CFG1_MSTMOD);
  gd32_spi_putreg(priv, GD32H7_SPI_INT_OFFSET, 0);

  priv->nbits     = 8;
  priv->mode      = SPIDEV_MODE0;
  priv->frequency = 0;
  priv->actual    = 0;

#ifdef CONFIG_GD32H7_SPI_DMA
  /* Without both channels every exchange is moved by polling */

  nxsem_init(&priv->dmawait, 0, 0);
  priv->dmaones = 0xffff;
  up_clean_dcache((uintptr_t)&priv->dmaones,
                  (uintptr_t)&priv->dmaones + sizeof(priv->dmaones));

  if (gd32_dma_capable((uintptr_t)priv, sizeof(*priv)))
    {
      priv->rxdma = gd32_dma_channel_alloc(priv->dmareq_rx);
      priv->txdma = gd32_dma_channel_alloc(priv->dmareq_tx);
    }

  if (priv->rxdma == NULL || priv->txdma == NULL)
    {
      spiwarn("WARNING: SPI at 0x%08" PRIx32 " without DMA\n", priv->base);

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
    }
#endif

  /* Enable the SPI and select about 400 kHz */

  modifyreg32(priv->base + GD32H7_SPI_CTL0_OFFSET, 0, SPI_CTL0_SPIEN);
  gd32_spi_setfrequency(&priv->dev, 400000);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_spibus_initialize
 *
 * Description:
 *   Initialize the selected SPI bus
 *
 * Input Parameters:
 *   bus - The SPI bus number: 0 (SPI0) to 5 (SPI5)
 *
 * Returned Value:
 *   Valid SPI device structure reference on success; NULL on failure
 *
 ****************************************************************************/

struct spi_dev_s *gd32_spibus_initialize(int bus)
{
  struct gd32_spidev_s *priv = NULL;
  irqstate_t flags;

  switch (bus)
    {
#ifdef CONFIG_GD32H7_SPI0
      case 0:
        priv = &g_spi0dev;
        break;
#endif
#ifdef CONFIG_GD32H7_SPI1
      case 1:
        priv = &g_spi1dev;
        break;
#endif
#ifdef CONFIG_GD32H7_SPI2
      case 2:
        priv = &g_spi2dev;
        break;
#endif
#ifdef CONFIG_GD32H7_SPI3
      case 3:
        priv = &g_spi3dev;
        break;
#endif
#ifdef CONFIG_GD32H7_SPI4
      case 4:
        priv = &g_spi4dev;
        break;
#endif
#ifdef CONFIG_GD32H7_SPI5
      case 5:
        priv = &g_spi5dev;
        break;
#endif
      default:
        spierr("ERROR: Unsupported SPI bus: %d\n", bus);
        return NULL;
    }

  flags = enter_critical_section();

  if (!priv->initialized)
    {
      gd32_spi_bus_initialize(priv);
      priv->initialized = true;
    }

  leave_critical_section(flags);
  return &priv->dev;
}

#endif /* CONFIG_GD32H7_SPI0 .. CONFIG_GD32H7_SPI5 */
