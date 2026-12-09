/****************************************************************************
 * arch/arm/src/efr32/efr32_spi.c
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
#include <nuttx/mutex.h>
#include <nuttx/spi/spi.h>

#include <arch/board/board.h>

#include "arm_internal.h"
#include "hardware/efr32_cmu.h"
#include "hardware/efr32_eusart.h"
#include "hardware/efr32_gpio.h"
#include "hardware/efr32_memorymap.h"
#include "efr32_gpio.h"
#include "efr32_spi.h"

#ifdef CONFIG_EFR32_EUSART_SPI

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* EUSART1 runs from EM01GRPCCLK, which the board must describe */

#ifdef CONFIG_EFR32_EUSART1_ISSPI
#  ifndef BOARD_EM01GRPCCLK_FREQUENCY
#    error "BOARD_EM01GRPCCLK_FREQUENCY must be defined in board.h"
#  endif
#  if !defined(GPIO_EUSART1_SCLK) || !defined(GPIO_EUSART1_TX) || \
      !defined(GPIO_EUSART1_RX)
#    error "GPIO_EUSART1_SCLK, _TX and _RX must be defined in board.h"
#  endif
#endif

/* Fastest SCLK of a master (reference manual, EUSART features) */

#define SPI_MAXFREQ        20000000

/* Depth of the receive FIFO.  The master clocks a word only while the
 * transmit FIFO holds one, so with no more than this many words sent and
 * not yet read, the receive FIFO cannot overflow, even if the task is
 * preempted in the middle of a transfer.
 */

#define SPI_FIFO_DEPTH     16

/* An exchange that has not finished after twice its time on the bus plus
 * this margin fails with -ETIMEDOUT.
 */

#define SPI_TIMEOUT_MARGIN_US 10000

/* Errors checked at the end of an exchange */

#define SPI_INT_ERRORS     (EUSART_INT_RXOF | EUSART_INT_RXUF | \
                            EUSART_INT_TXOF)

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* Instance configuration */

struct efr32_spiconfig_s
{
  uintptr_t     base;         /* EUSART register base */
  uint32_t      clkenbit;     /* Bus clock bit in CLKEN1 */
  uint32_t      clkfreq;      /* EUSART clock frequency */
  gpio_pinset_t sclk;         /* SCLK pin (output) */
  gpio_pinset_t mosi;         /* TX (MOSI) pin (output) */
  gpio_pinset_t miso;         /* RX (MISO) pin (input) */
  uint8_t       port;         /* EUSART instance number */

  /* Board-specific chip select, status and command/data control */

  CODE void (*select)(FAR struct spi_dev_s *dev, uint32_t devid,
                      bool selected);
  CODE uint8_t (*status)(FAR struct spi_dev_s *dev, uint32_t devid);
#ifdef CONFIG_SPI_CMDDATA
  CODE int (*cmddata)(FAR struct spi_dev_s *dev, uint32_t devid,
                      bool cmd);
#endif
};

/* Instance state */

struct efr32_spidev_s
{
  struct spi_dev_s spidev;    /* Generic interface, must be first */
  FAR const struct efr32_spiconfig_s *config;
  mutex_t       lock;         /* Serializes users of the bus */
  bool          initialized;  /* Hardware set up */
  uint32_t      frequency;    /* Requested frequency */
  uint32_t      actual;       /* Resulting frequency */
  uint32_t      cfg0;         /* Shadow of CFG0 */
  uint32_t      cfg2;         /* Shadow of CFG2 */
  uint32_t      framecfg;     /* Shadow of FRAMECFG */
  uint8_t       mode;         /* enum spi_mode_e */
  uint8_t       nbits;        /* Bits per word, 0 if the last was invalid */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int      spi_lock(FAR struct spi_dev_s *dev, bool lock);
static void     spi_select(FAR struct spi_dev_s *dev, uint32_t devid,
                           bool selected);
static uint32_t spi_setfrequency(FAR struct spi_dev_s *dev,
                                 uint32_t frequency);
static void     spi_setmode(FAR struct spi_dev_s *dev,
                            enum spi_mode_e mode);
static void     spi_setbits(FAR struct spi_dev_s *dev, int nbits);
#ifdef CONFIG_SPI_HWFEATURES
static int      spi_hwfeatures(FAR struct spi_dev_s *dev,
                               spi_hwfeatures_t features);
#endif
static uint8_t  spi_status(FAR struct spi_dev_s *dev, uint32_t devid);
#ifdef CONFIG_SPI_CMDDATA
static int      spi_cmddata(FAR struct spi_dev_s *dev, uint32_t devid,
                            bool cmd);
#endif
static uint32_t spi_send(FAR struct spi_dev_s *dev, uint32_t wd);
#ifdef CONFIG_SPI_EXCHANGE
static int      spi_exchange(FAR struct spi_dev_s *dev,
                             FAR const void *txbuffer, FAR void *rxbuffer,
                             size_t nwords);
#else
static void     spi_sndblock(FAR struct spi_dev_s *dev,
                             FAR const void *buffer, size_t nwords);
static void     spi_recvblock(FAR struct spi_dev_s *dev,
                              FAR void *buffer, size_t nwords);
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct spi_ops_s g_spiops =
{
  .lock              = spi_lock,
  .select            = spi_select,
  .setfrequency      = spi_setfrequency,
  .setmode           = spi_setmode,
  .setbits           = spi_setbits,
#ifdef CONFIG_SPI_HWFEATURES
  .hwfeatures        = spi_hwfeatures,
#endif
  .status            = spi_status,
#ifdef CONFIG_SPI_CMDDATA
  .cmddata           = spi_cmddata,
#endif
  .send              = spi_send,
#ifdef CONFIG_SPI_EXCHANGE
  .exchange          = spi_exchange,
#else
  .sndblock          = spi_sndblock,
  .recvblock         = spi_recvblock,
#endif
  .registercallback  = NULL,
};

#ifdef CONFIG_EFR32_EUSART1_ISSPI
static const struct efr32_spiconfig_s g_spi1config =
{
  .base     = EFR32_EUSART1_BASE,
  .clkenbit = CMU_CLKEN1_EUSART1,
  .clkfreq  = BOARD_EM01GRPCCLK_FREQUENCY,
  .sclk     = GPIO_EUSART1_SCLK,
  .mosi     = GPIO_EUSART1_TX,
  .miso     = GPIO_EUSART1_RX,
  .port     = 1,
  .select   = efr32_spi1_select,
  .status   = efr32_spi1_status,
#ifdef CONFIG_SPI_CMDDATA
  .cmddata  = efr32_spi1_cmddata,
#endif
};

static struct efr32_spidev_s g_spi1dev =
{
  .spidev   =
  {
    .ops    = &g_spiops,
  },
  .config   = &g_spi1config,
  .lock     = NXMUTEX_INITIALIZER,
};
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: spi_getreg / spi_putreg
 ****************************************************************************/

static inline uint32_t spi_getreg(FAR struct efr32_spidev_s *priv,
                                  int offset)
{
  return getreg32(priv->config->base + offset);
}

static inline void spi_putreg(FAR struct efr32_spidev_s *priv, int offset,
                              uint32_t value)
{
  putreg32(value, priv->config->base + offset);
}

/****************************************************************************
 * Name: spi_command
 *
 * Description:
 *   Write CMD, which is synchronized to the EUSART clock: a write must not
 *   be issued while the previous one is still pending.
 *
 ****************************************************************************/

static void spi_command(FAR struct efr32_spidev_s *priv, uint32_t cmd)
{
  while ((spi_getreg(priv, EFR32_EUSART_SYNCBUSY_OFFSET) &
          EUSART_SYNCBUSY_MASK) != 0)
    {
    }

  spi_putreg(priv, EFR32_EUSART_CMD_OFFSET, cmd);

  while ((spi_getreg(priv, EFR32_EUSART_SYNCBUSY_OFFSET) &
          EUSART_SYNCBUSY_MASK) != 0)
    {
    }
}

/****************************************************************************
 * Name: spi_rxflush
 *
 * Description:
 *   Discard the words left in the receive FIFO.
 *
 ****************************************************************************/

static void spi_rxflush(FAR struct efr32_spidev_s *priv)
{
  while ((spi_getreg(priv, EFR32_EUSART_STATUS_OFFSET) &
          EUSART_STATUS_RXFL) != 0)
    {
      spi_getreg(priv, EFR32_EUSART_RXDATA_OFFSET);
    }
}

/****************************************************************************
 * Name: spi_configure
 *
 * Description:
 *   Write the shadow CFG0, CFG2 and FRAMECFG to the EUSART.  These
 *   registers may only be written while the module is disabled, and a
 *   write while it is enabled is a bus fault.  The module stays in
 *   synchronous master mode, so EUSART_E302 (lockup when leaving that
 *   mode) does not apply.
 *
 ****************************************************************************/

static void spi_configure(FAR struct efr32_spidev_s *priv)
{
  spi_putreg(priv, EFR32_EUSART_EN_OFFSET, 0);
  while ((spi_getreg(priv, EFR32_EUSART_EN_OFFSET) &
          EUSART_EN_DISABLING) != 0)
    {
    }

  spi_putreg(priv, EFR32_EUSART_CFG0_OFFSET, priv->cfg0);
  spi_putreg(priv, EFR32_EUSART_CFG2_OFFSET, priv->cfg2);
  spi_putreg(priv, EFR32_EUSART_FRAMECFG_OFFSET, priv->framecfg);

  spi_putreg(priv, EFR32_EUSART_EN_OFFSET, EUSART_EN_EN);
  spi_command(priv, EUSART_CMD_RXEN | EUSART_CMD_TXEN);
}

/****************************************************************************
 * Name: spi_lock
 *
 * Description:
 *   Lock or unlock the bus for a sequence of transfers (spi_ops_s).
 *
 ****************************************************************************/

static int spi_lock(FAR struct spi_dev_s *dev, bool lock)
{
  FAR struct efr32_spidev_s *priv = (FAR struct efr32_spidev_s *)dev;

  if (lock)
    {
      return nxmutex_lock(&priv->lock);
    }

  return nxmutex_unlock(&priv->lock);
}

/****************************************************************************
 * Name: spi_select / spi_status / spi_cmddata
 *
 * Description:
 *   Hand the chip select, status and command/data control to the board.
 *
 ****************************************************************************/

static void spi_select(FAR struct spi_dev_s *dev, uint32_t devid,
                       bool selected)
{
  FAR struct efr32_spidev_s *priv = (FAR struct efr32_spidev_s *)dev;

  spiinfo("devid: %08" PRIx32 " CS: %s\n",
          devid, selected ? "assert" : "de-assert");
  priv->config->select(dev, devid, selected);
}

static uint8_t spi_status(FAR struct spi_dev_s *dev, uint32_t devid)
{
  FAR struct efr32_spidev_s *priv = (FAR struct efr32_spidev_s *)dev;

  return priv->config->status(dev, devid);
}

#ifdef CONFIG_SPI_CMDDATA
static int spi_cmddata(FAR struct spi_dev_s *dev, uint32_t devid,
                       bool cmd)
{
  FAR struct efr32_spidev_s *priv = (FAR struct efr32_spidev_s *)dev;

  return priv->config->cmddata(dev, devid, cmd);
}
#endif

/****************************************************************************
 * Name: spi_setfrequency
 *
 * Description:
 *   Set the SCLK frequency (spi_ops_s): the EUSART clock divided by
 *   SDIV + 1, never above the request or 20 MHz.  A request below the
 *   slowest rate (EUSART clock / 256) gets the slowest rate.
 *
 * Returned Value:
 *   The frequency actually set.
 *
 ****************************************************************************/

static uint32_t spi_setfrequency(FAR struct spi_dev_s *dev,
                                 uint32_t frequency)
{
  FAR struct efr32_spidev_s *priv = (FAR struct efr32_spidev_s *)dev;
  uint32_t clkfreq = priv->config->clkfreq;
  uint32_t sdivmin;
  uint32_t sdiv;

  if (frequency == priv->frequency && priv->actual != 0)
    {
      return priv->actual;
    }

  sdivmin = (clkfreq + SPI_MAXFREQ - 1) / SPI_MAXFREQ - 1;

  if (frequency == 0)
    {
      sdiv = EUSART_CFG2_SDIV_MAX;
    }
  else
    {
      sdiv = (clkfreq + frequency - 1) / frequency - 1;
    }

  if (sdiv < sdivmin)
    {
      sdiv = sdivmin;
    }
  else if (sdiv > EUSART_CFG2_SDIV_MAX)
    {
      sdiv = EUSART_CFG2_SDIV_MAX;
      spiwarn("%" PRIu32 " Hz is below the slowest rate, %" PRIu32 " Hz\n",
              frequency, clkfreq / (EUSART_CFG2_SDIV_MAX + 1));
    }

  priv->cfg2 = (priv->cfg2 & ~EUSART_CFG2_SDIV_MASK) |
               EUSART_CFG2_SDIV(sdiv);
  spi_configure(priv);

  priv->frequency = frequency;
  priv->actual    = clkfreq / (sdiv + 1);

  spiinfo("Frequency %" PRIu32 "->%" PRIu32 "\n", frequency, priv->actual);
  return priv->actual;
}

/****************************************************************************
 * Name: spi_setmode
 *
 * Description:
 *   Set the SPI mode (spi_ops_s): clock polarity and phase.
 *
 ****************************************************************************/

static void spi_setmode(FAR struct spi_dev_s *dev, enum spi_mode_e mode)
{
  FAR struct efr32_spidev_s *priv = (FAR struct efr32_spidev_s *)dev;
  uint32_t cfg2;

  if (mode == priv->mode)
    {
      return;
    }

  cfg2 = priv->cfg2 & ~(EUSART_CFG2_CLKPOL | EUSART_CFG2_CLKPHA);

  switch (mode)
    {
      case SPIDEV_MODE0:
        break;

      case SPIDEV_MODE1:
        cfg2 |= EUSART_CFG2_CLKPHA;
        break;

      case SPIDEV_MODE2:
        cfg2 |= EUSART_CFG2_CLKPOL;
        break;

      case SPIDEV_MODE3:
        cfg2 |= EUSART_CFG2_CLKPOL | EUSART_CFG2_CLKPHA;
        break;

      default:
        spierr("Unsupported mode %d\n", mode);
        return;
    }

  priv->cfg2 = cfg2;
  spi_configure(priv);
  priv->mode = mode;

  spiinfo("Mode %d\n", mode);
}

/****************************************************************************
 * Name: spi_setbits
 *
 * Description:
 *   Set the number of bits per word (spi_ops_s), 8 to 16.  After any other
 *   value, exchanges fail with -EINVAL until a valid one is set.
 *
 ****************************************************************************/

static void spi_setbits(FAR struct spi_dev_s *dev, int nbits)
{
  FAR struct efr32_spidev_s *priv = (FAR struct efr32_spidev_s *)dev;

  if (nbits == priv->nbits)
    {
      return;
    }

  if (nbits < 8 || nbits > 16)
    {
      spierr("Unsupported word size %d\n", nbits);
      priv->nbits = 0;
      return;
    }

  priv->framecfg = (priv->framecfg & ~EUSART_FRAMECFG_DATABITS_MASK) |
                   EUSART_FRAMECFG_DATABITS(nbits);
  spi_configure(priv);
  priv->nbits = nbits;

  spiinfo("Bits %d\n", nbits);
}

/****************************************************************************
 * Name: spi_hwfeatures
 *
 * Description:
 *   Set hardware features (spi_ops_s).  Only the bit order is supported.
 *
 ****************************************************************************/

#ifdef CONFIG_SPI_HWFEATURES
static int spi_hwfeatures(FAR struct spi_dev_s *dev,
                          spi_hwfeatures_t features)
{
#ifdef CONFIG_SPI_BITORDER
  FAR struct efr32_spidev_s *priv = (FAR struct efr32_spidev_s *)dev;
  uint32_t cfg0;

  if ((features & HWFEAT_LSBFIRST) != 0)
    {
      cfg0 = priv->cfg0 & ~EUSART_CFG0_MSBF;
    }
  else
    {
      cfg0 = priv->cfg0 | EUSART_CFG0_MSBF;
    }

  if (cfg0 != priv->cfg0)
    {
      priv->cfg0 = cfg0;
      spi_configure(priv);
    }

  features &= ~HWFEAT_LSBFIRST;
#endif

  return features == 0 ? OK : -ENOSYS;
}
#endif

/****************************************************************************
 * Name: spi_transfer
 *
 * Description:
 *   Exchange words by programmed I/O: keep the transmit FIFO fed and read
 *   the receive FIFO as words arrive, with at most SPI_FIFO_DEPTH words
 *   in flight.
 *
 * Returned Value:
 *   OK; -EINVAL if the word size is invalid; -ETIMEDOUT if the transfer
 *   does not finish in time; -EIO on a FIFO overflow or underflow.
 *
 ****************************************************************************/

static int spi_transfer(FAR struct efr32_spidev_s *priv,
                        FAR const void *txbuffer, FAR void *rxbuffer,
                        size_t nwords)
{
  FAR const uint8_t *src8  = txbuffer;
  FAR const uint16_t *src16 = txbuffer;
  FAR uint8_t *dest8  = rxbuffer;
  FAR uint16_t *dest16 = rxbuffer;
  clock_t timeout;
  clock_t start;
  uint64_t usec;
  uint32_t mask;
  uint32_t word;
  uint32_t flags;
  size_t sent = 0;
  size_t recvd = 0;
  bool progress;

  if (priv->nbits == 0)
    {
      return -EINVAL;
    }

  spiinfo("txbuffer=%p rxbuffer=%p nwords=%zu\n",
          txbuffer, rxbuffer, nwords);

  /* Twice the time on the bus, plus a margin */

  usec    = (uint64_t)nwords * priv->nbits * 2 * USEC_PER_SEC /
            priv->actual + SPI_TIMEOUT_MARGIN_US;
  timeout = USEC2TICK(usec) + 1;
  start   = clock_systime_ticks();

  mask = (1u << priv->nbits) - 1;

  spi_rxflush(priv);
  spi_putreg(priv, EFR32_EUSART_IF_OFFSET + EFR32_CLR_OFFSET,
             SPI_INT_ERRORS);

  while (recvd < nwords)
    {
      progress = false;

      /* Feed the transmit FIFO */

      while (sent < nwords && sent - recvd < SPI_FIFO_DEPTH &&
             (spi_getreg(priv, EFR32_EUSART_STATUS_OFFSET) &
              EUSART_STATUS_TXFL) != 0)
        {
          if (txbuffer == NULL)
            {
              word = mask;
            }
          else if (priv->nbits > 8)
            {
              word = src16[sent];
            }
          else
            {
              word = src8[sent];
            }

          spi_putreg(priv, EFR32_EUSART_TXDATA_OFFSET, word & mask);
          sent++;
          progress = true;
        }

      /* Empty the receive FIFO */

      while (recvd < sent &&
             (spi_getreg(priv, EFR32_EUSART_STATUS_OFFSET) &
              EUSART_STATUS_RXFL) != 0)
        {
          word = spi_getreg(priv, EFR32_EUSART_RXDATA_OFFSET) & mask;

          if (rxbuffer != NULL)
            {
              if (priv->nbits > 8)
                {
                  dest16[recvd] = (uint16_t)word;
                }
              else
                {
                  dest8[recvd] = (uint8_t)word;
                }
            }

          recvd++;
          progress = true;
        }

      if (!progress && recvd < nwords &&
          clock_systime_ticks() - start > timeout)
        {
          spierr("Timeout: %zu of %zu words received\n", recvd, nwords);

          spi_command(priv, EUSART_CMD_CLEARTX);
          while ((spi_getreg(priv, EFR32_EUSART_STATUS_OFFSET) &
                  EUSART_STATUS_CLEARTXBUSY) != 0)
            {
            }

          spi_rxflush(priv);
          return -ETIMEDOUT;
        }
    }

  flags = spi_getreg(priv, EFR32_EUSART_IF_OFFSET) & SPI_INT_ERRORS;
  if (flags != 0)
    {
      spierr("FIFO error, IF=%08" PRIx32 "\n", flags);
      spi_putreg(priv, EFR32_EUSART_IF_OFFSET + EFR32_CLR_OFFSET, flags);
      return -EIO;
    }

  return OK;
}

/****************************************************************************
 * Name: spi_send
 *
 * Description:
 *   Exchange one word (spi_ops_s).
 *
 * Returned Value:
 *   The word received, or all ones if the exchange failed.
 *
 ****************************************************************************/

static uint32_t spi_send(FAR struct spi_dev_s *dev, uint32_t wd)
{
  FAR struct efr32_spidev_s *priv = (FAR struct efr32_spidev_s *)dev;
  uint16_t txword = (uint16_t)wd;
  uint16_t rxword = 0xffff;
  uint8_t tx8 = (uint8_t)wd;
  uint8_t rx8 = 0xff;
  int ret;

  if (priv->nbits > 8)
    {
      ret = spi_transfer(priv, &txword, &rxword, 1);
      return ret < 0 ? 0xffff : rxword;
    }

  ret = spi_transfer(priv, &tx8, &rx8, 1);
  return ret < 0 ? 0xff : rx8;
}

/****************************************************************************
 * Name: spi_exchange / spi_sndblock / spi_recvblock
 *
 * Description:
 *   Exchange, send or receive a block of words (spi_ops_s).  Words of more
 *   than 8 bits are packed in uint16_t, others in uint8_t.  A NULL
 *   transmit buffer sends all ones; a NULL receive buffer discards the
 *   data received.
 *
 ****************************************************************************/

#ifdef CONFIG_SPI_EXCHANGE
static int spi_exchange(FAR struct spi_dev_s *dev,
                        FAR const void *txbuffer, FAR void *rxbuffer,
                        size_t nwords)
{
  return spi_transfer((FAR struct efr32_spidev_s *)dev, txbuffer,
                      rxbuffer, nwords);
}
#else
static void spi_sndblock(FAR struct spi_dev_s *dev,
                         FAR const void *buffer, size_t nwords)
{
  spi_transfer((FAR struct efr32_spidev_s *)dev, buffer, NULL, nwords);
}

static void spi_recvblock(FAR struct spi_dev_s *dev,
                          FAR void *buffer, size_t nwords)
{
  spi_transfer((FAR struct efr32_spidev_s *)dev, NULL, buffer, nwords);
}
#endif

/****************************************************************************
 * Name: spi_hwinitialize
 *
 * Description:
 *   Clock, pins and route of one EUSART, then synchronous master mode:
 *   mode 0, 8 bits, MSB first, slowest rate, chip select left to the
 *   board.
 *
 ****************************************************************************/

static void spi_hwinitialize(FAR struct efr32_spidev_s *priv)
{
  FAR const struct efr32_spiconfig_s *config = priv->config;

  putreg32(config->clkenbit, EFR32_CMU_CLKEN1_SET);

  efr32_configgpio(config->sclk);
  efr32_configgpio(config->mosi);
  efr32_configgpio(config->miso);

  putreg32(GPIO_ROUTE(GPIO_PORTNO(config->sclk), GPIO_PINNO(config->sclk)),
           EFR32_GPIO_EUSART_SCLKROUTE(config->port));
  putreg32(GPIO_ROUTE(GPIO_PORTNO(config->mosi), GPIO_PINNO(config->mosi)),
           EFR32_GPIO_EUSART_TXROUTE(config->port));
  putreg32(GPIO_ROUTE(GPIO_PORTNO(config->miso), GPIO_PINNO(config->miso)),
           EFR32_GPIO_EUSART_RXROUTE(config->port));
  putreg32(GPIO_EUSART_ROUTEEN_SCLKPEN | GPIO_EUSART_ROUTEEN_TXPEN |
           GPIO_EUSART_ROUTEEN_RXPEN,
           EFR32_GPIO_EUSART_ROUTEEN(config->port));

  /* CFG2 resets with AUTOCS set: clear it, the CS pin is not routed */

  priv->cfg0 = EUSART_CFG0_SYNC | EUSART_CFG0_MSBF;
#ifdef CONFIG_EFR32_EUSART_SPI_LOOPBACK
  priv->cfg0 |= EUSART_CFG0_LOOPBK;
#endif
  priv->cfg2 = EUSART_CFG2_MASTER | EUSART_CFG2_SDIV(EUSART_CFG2_SDIV_MAX);
  priv->framecfg = (spi_getreg(priv, EFR32_EUSART_FRAMECFG_OFFSET) &
                    ~EUSART_FRAMECFG_DATABITS_MASK) |
                   EUSART_FRAMECFG_DATABITS(8);

  spi_putreg(priv, EFR32_EUSART_IEN_OFFSET, 0);
  spi_configure(priv);
  spi_putreg(priv, EFR32_EUSART_IF_OFFSET + EFR32_CLR_OFFSET,
             EUSART_INT_ALL);

  priv->frequency = 0;
  priv->actual    = config->clkfreq / (EUSART_CFG2_SDIV_MAX + 1);
  priv->mode      = SPIDEV_MODE0;
  priv->nbits     = 8;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: efr32_spibus_initialize
 *
 * Description:
 *   Initialize one EUSART as an SPI master and return its spi_dev_s
 *   interface.
 *
 * Input Parameters:
 *   port - The EUSART instance (only 1 is supported)
 *
 * Returned Value:
 *   The SPI interface on success; NULL if the instance is not enabled as
 *   SPI.
 *
 ****************************************************************************/

FAR struct spi_dev_s *efr32_spibus_initialize(int port)
{
  FAR struct efr32_spidev_s *priv;

  switch (port)
    {
#ifdef CONFIG_EFR32_EUSART1_ISSPI
      case 1:
        priv = &g_spi1dev;
        break;
#endif

      default:
        spierr("EUSART%d is not enabled as SPI\n", port);
        return NULL;
    }

  nxmutex_lock(&priv->lock);
  if (!priv->initialized)
    {
      spi_hwinitialize(priv);
      priv->initialized = true;
    }

  nxmutex_unlock(&priv->lock);
  return &priv->spidev;
}

#endif /* CONFIG_EFR32_EUSART_SPI */
