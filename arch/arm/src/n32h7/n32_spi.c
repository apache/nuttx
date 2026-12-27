/****************************************************************************
 * arch/arm/src/n32h7/n32_spi.c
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

/* N32H7 SPI master driver.
 *
 * The N32H7 SPI has an 8-entry TX FIFO and an 8-entry RX FIFO, enabled
 * with SPI_CTRL2.FIFOEN.  This driver always uses the FIFOs and drives
 * them by polling their levels; interrupts and DMA are not used.
 *
 * Supports:
 *  - Master mode with 8- or 16-bit words, modes 0-3, MSB first
 *  - Multiple instances (shared bus)
 *  - Transfers of any length without losing data, even when the calling
 *    thread is preempted in the middle of a transfer
 *
 * The SPI is clocked by the APB clock of its bus.  The driver takes that
 * clock to be N32_APB_FREQUENCY for every bus, which holds as long as the
 * APB prescalers are set alike.
 *
 * Chip select:
 *
 *  NSS is managed in software and the NSS pin is left to the board: the
 *  board provides n32_spiNselect(), which drives the chip select of the
 *  device with the hardware of its choice.
 *
 * Transfer engine:
 *
 *  A word is queued only while the TX and the RX FIFO together hold less
 *  than SPI_FIFO_DEPTH - 1 words.  Everything queued then fits the RX
 *  FIFO even if the calling thread does not run again before the hardware
 *  has shifted it all out, so the RX FIFO cannot overrun.  The reserved
 *  word covers the word in the shift register, which the TX FIFO level
 *  may or may not count.  Received words are always read, with or without
 *  an RX buffer.
 *
 * Configuration:
 *
 *  CONFIG_N32H7_SPI               - enables the driver
 *  CONFIG_N32H7_SPIn (n = 1..7)   - enables instance n
 *
 *  The board defines the following in board.h for each enabled instance:
 *
 *  GPIO_SPIn_SCK, GPIO_SPIn_MISO, GPIO_SPIn_MOSI
 *      GPIO configurations of the pins, taken from the pinmap of the chip.
 *      A bus without MISO defines GPIO_SPIn_MISO as 0.
 *  SPIn_REMAP
 *      Optional AFIO_RMP_CFG bits that select the SPI function on a pin
 *      the chip shares with I2S, such as PB5 for SPI1_MOSI.  No remap if
 *      undefined.
 *  n32_spiNselect()
 *      Chip select method of the bus, see struct spi_ops_s.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>
#include <stdbool.h>
#include <assert.h>
#include <errno.h>

#include <nuttx/compiler.h>
#include <nuttx/mutex.h>
#include <nuttx/kmalloc.h>
#include <nuttx/spi/spi.h>

#include <arch/board/board.h>

#include "chip.h"
#include "arm_internal.h"
#include "n32_gpio.h"
#include "n32_spi.h"
#include "hardware/n32h7_spi.h"
#include "hardware/n32h7_rcc.h"

/* At least one SPI peripheral must be enabled */

#if defined(CONFIG_N32H7_SPI1) || defined(CONFIG_N32H7_SPI2) || \
    defined(CONFIG_N32H7_SPI3) || defined(CONFIG_N32H7_SPI4) || \
    defined(CONFIG_N32H7_SPI5) || defined(CONFIG_N32H7_SPI6) || \
    defined(CONFIG_N32H7_SPI7)

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Depth of each FIFO in FIFO mode, in words */

#define SPI_FIFO_DEPTH           8

/* Loop iterations without progress after which a transfer is given up.
 * A working master shifts another word within microseconds, even at the
 * lowest bus frequency of fPCLK/256 with 16-bit words, which takes a few
 * thousand polling iterations at most.
 */

#define SPI_TIMEOUT              1000000

/* Loop iterations after a reset within which the peripheral has to answer
 * with SPI_STS_TE, which its reset value sets.
 */

#define SPI_RESET_TIMEOUT        1000

/* Words sent when a transfer has no TX buffer */

#define SPI_DUMMY8               0xff
#define SPI_DUMMY16              0xffff

/* A bus on pins that the chip does not share with I2S needs no remap */

#ifndef SPI1_REMAP
#  define SPI1_REMAP             0
#endif

#ifndef SPI2_REMAP
#  define SPI2_REMAP             0
#endif

#ifndef SPI3_REMAP
#  define SPI3_REMAP             0
#endif

#ifndef SPI4_REMAP
#  define SPI4_REMAP             0
#endif

#ifndef SPI5_REMAP
#  define SPI5_REMAP             0
#endif

#ifndef SPI6_REMAP
#  define SPI6_REMAP             0
#endif

#ifndef SPI7_REMAP
#  define SPI7_REMAP             0
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* SPI device hardware configuration */

struct n32_spi_config_s
{
  uint32_t base;              /* Base address of the instance */
  uint32_t rst_reg;           /* RCC reset register of the instance */
  uint32_t rst_bit;           /* RCC reset bit of the instance */
  uint32_t sck_pin;           /* GPIO configuration for SCK */
  uint32_t miso_pin;          /* GPIO configuration for MISO, 0 if none */
  uint32_t mosi_pin;          /* GPIO configuration for MOSI, 0 if none */
  uint32_t remap;             /* AFIO_RMP_CFG bits, see SPIn_REMAP */
  CODE void (*select)(FAR struct spi_dev_s *dev, uint32_t devid,
                      bool selected);
#ifdef CONFIG_SPI_CMDDATA
  CODE int (*cmddata)(FAR struct spi_dev_s *dev, uint32_t devid, bool cmd);
#endif
};

/* SPI device private data */

struct n32_spi_priv_s
{
  /* Port configuration */

  FAR const struct n32_spi_config_s *config;

  mutex_t lock;               /* Held while a client uses the bus */
  int refs;                   /* Reference count */
  uint16_t ctrl1;             /* Value of CTRL1 */
  uint32_t frequency;         /* Current bus frequency in Hz */
  uint8_t mode;               /* Current SPI mode, see enum spi_mode_e */
  uint8_t nbits;              /* Current word width, 8 or 16 */
};

/* SPI device, instance */

struct n32_spi_inst_s
{
  FAR const struct spi_ops_s *ops;    /* Standard SPI operations */
  FAR struct n32_spi_priv_s *priv;    /* Common driver private data structure */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static inline uint16_t n32_spi_getreg16(FAR struct n32_spi_priv_s *priv,
                                        uint16_t offset);
static inline void n32_spi_putreg16(FAR struct n32_spi_priv_s *priv,
                                    uint16_t offset, uint16_t value);
static void n32_spi_hwinit(FAR struct n32_spi_priv_s *priv);
static void n32_spi_configure(FAR struct n32_spi_priv_s *priv);
static uint16_t n32_spi_getword(FAR const uint8_t *buffer, size_t width);
static void n32_spi_putword(FAR uint8_t *buffer, size_t width,
                            uint16_t word);

static int n32_spi_lock(FAR struct spi_dev_s *dev, bool lock);
static void n32_spi_select(FAR struct spi_dev_s *dev, uint32_t devid,
                           bool selected);
static uint32_t n32_spi_setfrequency(FAR struct spi_dev_s *dev,
                                     uint32_t frequency);
static void n32_spi_setmode(FAR struct spi_dev_s *dev,
                            enum spi_mode_e mode);
static void n32_spi_setbits(FAR struct spi_dev_s *dev, int nbits);
#ifdef CONFIG_SPI_CMDDATA
static int n32_spi_cmddata(FAR struct spi_dev_s *dev, uint32_t devid,
                           bool cmd);
#endif
static uint32_t n32_spi_send(FAR struct spi_dev_s *dev, uint32_t wd);
static int n32_spi_exchange(FAR struct spi_dev_s *dev,
                            FAR const void *txbuffer, FAR void *rxbuffer,
                            size_t nwords);
static int n32_spi_init(FAR struct n32_spi_priv_s *priv);
static int n32_spi_deinit(FAR struct n32_spi_priv_s *priv);

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* The SPI operations supported by the driver */

static const struct spi_ops_s g_spi_ops =
{
  .lock         = n32_spi_lock,
  .select       = n32_spi_select,
  .setfrequency = n32_spi_setfrequency,
  .setmode      = n32_spi_setmode,
  .setbits      = n32_spi_setbits,
#ifdef CONFIG_SPI_CMDDATA
  .cmddata      = n32_spi_cmddata,
#endif
  .send         = n32_spi_send,
  .exchange     = n32_spi_exchange,
};

#ifdef CONFIG_N32H7_SPI1
static const struct n32_spi_config_s n32_spi1_config =
{
  .base         = N32_SPI1_BASE,
  .rst_reg      = N32_RCC_APB2RST2,
  .rst_bit      = RCC_APB2RST2_SPI1RST,
  .sck_pin      = GPIO_SPI1_SCK,
  .miso_pin     = GPIO_SPI1_MISO,
  .mosi_pin     = GPIO_SPI1_MOSI,
  .remap        = SPI1_REMAP,
  .select       = n32_spi1select,
#ifdef CONFIG_SPI_CMDDATA
  .cmddata      = n32_spi1cmddata,
#endif
};

static struct n32_spi_priv_s n32_spi1_priv =
{
  .config       = &n32_spi1_config,
  .lock         = NXMUTEX_INITIALIZER,
};
#endif

#ifdef CONFIG_N32H7_SPI2
static const struct n32_spi_config_s n32_spi2_config =
{
  .base         = N32_SPI2_BASE,
  .rst_reg      = N32_RCC_APB2RST2,
  .rst_bit      = RCC_APB2RST2_SPI2RST,
  .sck_pin      = GPIO_SPI2_SCK,
  .miso_pin     = GPIO_SPI2_MISO,
  .mosi_pin     = GPIO_SPI2_MOSI,
  .remap        = SPI2_REMAP,
  .select       = n32_spi2select,
#ifdef CONFIG_SPI_CMDDATA
  .cmddata      = n32_spi2cmddata,
#endif
};

static struct n32_spi_priv_s n32_spi2_priv =
{
  .config       = &n32_spi2_config,
  .lock         = NXMUTEX_INITIALIZER,
};
#endif

#ifdef CONFIG_N32H7_SPI3
static const struct n32_spi_config_s n32_spi3_config =
{
  .base         = N32_SPI3_BASE,
  .rst_reg      = N32_RCC_APB1RST2,
  .rst_bit      = RCC_APB1RST2_SPI3RST,
  .sck_pin      = GPIO_SPI3_SCK,
  .miso_pin     = GPIO_SPI3_MISO,
  .mosi_pin     = GPIO_SPI3_MOSI,
  .remap        = SPI3_REMAP,
  .select       = n32_spi3select,
#ifdef CONFIG_SPI_CMDDATA
  .cmddata      = n32_spi3cmddata,
#endif
};

static struct n32_spi_priv_s n32_spi3_priv =
{
  .config       = &n32_spi3_config,
  .lock         = NXMUTEX_INITIALIZER,
};
#endif

#ifdef CONFIG_N32H7_SPI4
static const struct n32_spi_config_s n32_spi4_config =
{
  .base         = N32_SPI4_BASE,
  .rst_reg      = N32_RCC_APB5RST1,
  .rst_bit      = RCC_APB5RST1_SPI4RST,
  .sck_pin      = GPIO_SPI4_SCK,
  .miso_pin     = GPIO_SPI4_MISO,
  .mosi_pin     = GPIO_SPI4_MOSI,
  .remap        = SPI4_REMAP,
  .select       = n32_spi4select,
#ifdef CONFIG_SPI_CMDDATA
  .cmddata      = n32_spi4cmddata,
#endif
};

static struct n32_spi_priv_s n32_spi4_priv =
{
  .config       = &n32_spi4_config,
  .lock         = NXMUTEX_INITIALIZER,
};
#endif

#ifdef CONFIG_N32H7_SPI5
static const struct n32_spi_config_s n32_spi5_config =
{
  .base         = N32_SPI5_BASE,
  .rst_reg      = N32_RCC_APB5RST1,
  .rst_bit      = RCC_APB5RST1_SPI5RST,
  .sck_pin      = GPIO_SPI5_SCK,
  .miso_pin     = GPIO_SPI5_MISO,
  .mosi_pin     = GPIO_SPI5_MOSI,
  .remap        = SPI5_REMAP,
  .select       = n32_spi5select,
#ifdef CONFIG_SPI_CMDDATA
  .cmddata      = n32_spi5cmddata,
#endif
};

static struct n32_spi_priv_s n32_spi5_priv =
{
  .config       = &n32_spi5_config,
  .lock         = NXMUTEX_INITIALIZER,
};
#endif

#ifdef CONFIG_N32H7_SPI6
static const struct n32_spi_config_s n32_spi6_config =
{
  .base         = N32_SPI6_BASE,
  .rst_reg      = N32_RCC_APB5RST1,
  .rst_bit      = RCC_APB5RST1_SPI6RST,
  .sck_pin      = GPIO_SPI6_SCK,
  .miso_pin     = GPIO_SPI6_MISO,
  .mosi_pin     = GPIO_SPI6_MOSI,
  .remap        = SPI6_REMAP,
  .select       = n32_spi6select,
#ifdef CONFIG_SPI_CMDDATA
  .cmddata      = n32_spi6cmddata,
#endif
};

static struct n32_spi_priv_s n32_spi6_priv =
{
  .config       = &n32_spi6_config,
  .lock         = NXMUTEX_INITIALIZER,
};
#endif

#ifdef CONFIG_N32H7_SPI7
static const struct n32_spi_config_s n32_spi7_config =
{
  .base         = N32_SPI7_BASE,
  .rst_reg      = N32_RCC_APB5RST1,
  .rst_bit      = RCC_APB5RST1_SPI7RST,
  .sck_pin      = GPIO_SPI7_SCK,
  .miso_pin     = GPIO_SPI7_MISO,
  .mosi_pin     = GPIO_SPI7_MOSI,
  .remap        = SPI7_REMAP,
  .select       = n32_spi7select,
#ifdef CONFIG_SPI_CMDDATA
  .cmddata      = n32_spi7cmddata,
#endif
};

static struct n32_spi_priv_s n32_spi7_priv =
{
  .config       = &n32_spi7_config,
  .lock         = NXMUTEX_INITIALIZER,
};
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: n32_spi_getreg16
 *
 * Description:
 *   Get a 16-bit register value by offset.
 *
 ****************************************************************************/

static inline uint16_t n32_spi_getreg16(FAR struct n32_spi_priv_s *priv,
                                        uint16_t offset)
{
  return *(FAR volatile uint16_t *)(priv->config->base + offset);
}

/****************************************************************************
 * Name: n32_spi_putreg16
 *
 * Description:
 *   Put a 16-bit register value by offset.
 *
 ****************************************************************************/

static inline void n32_spi_putreg16(FAR struct n32_spi_priv_s *priv,
                                    uint16_t offset, uint16_t value)
{
  *(FAR volatile uint16_t *)(priv->config->base + offset) = value;
}

/****************************************************************************
 * Name: n32_spi_hwinit
 *
 * Description:
 *   Reset the SPI and bring it up with the cached configuration.  The
 *   reset is the only way to empty the FIFOs; it also restores every
 *   register of the instance.
 *
 ****************************************************************************/

static void n32_spi_hwinit(FAR struct n32_spi_priv_s *priv)
{
  uint32_t timeout = SPI_RESET_TIMEOUT;

  modifyreg32(priv->config->rst_reg, 0, priv->config->rst_bit);
  modifyreg32(priv->config->rst_reg, priv->config->rst_bit, 0);

  /* The instance leaves the reset a few clocks after the RCC write and
   * ignores accesses until then: wait until it answers.  An instance
   * without clock never does; the wait is bounded.
   */

  while ((n32_spi_getreg16(priv, N32_SPI_STS_OFFSET) & SPI_STS_TE) == 0 &&
         --timeout > 0)
    {
    }

  n32_spi_putreg16(priv, N32_SPI_CTRL1_OFFSET, priv->ctrl1);
  n32_spi_putreg16(priv, N32_SPI_CTRL2_OFFSET,
                   SPI_CTRL2_FIFOEN | SPI_CTRL2_SPIEN);
}

/****************************************************************************
 * Name: n32_spi_configure
 *
 * Description:
 *   Apply the cached CTRL1 value.  CTRL1 can only be written while the
 *   SPI is disabled; the caller makes sure that the bus is idle.
 *
 ****************************************************************************/

static void n32_spi_configure(FAR struct n32_spi_priv_s *priv)
{
  n32_spi_putreg16(priv, N32_SPI_CTRL2_OFFSET, SPI_CTRL2_FIFOEN);
  n32_spi_putreg16(priv, N32_SPI_CTRL1_OFFSET, priv->ctrl1);
  n32_spi_putreg16(priv, N32_SPI_CTRL2_OFFSET,
                   SPI_CTRL2_FIFOEN | SPI_CTRL2_SPIEN);
}

/****************************************************************************
 * Name: n32_spi_getword / n32_spi_putword
 *
 * Description:
 *   Get a word from, or put a word into, a transfer buffer.  The buffers
 *   hold words of the current width, least significant byte first.
 *
 *   The words are assembled byte by byte: the buffers of the upper layers
 *   are not necessarily aligned for 16-bit accesses.
 *
 ****************************************************************************/

static uint16_t n32_spi_getword(FAR const uint8_t *buffer, size_t width)
{
  return width == 2 ? (uint16_t)(buffer[0] | (buffer[1] << 8)) : buffer[0];
}

static void n32_spi_putword(FAR uint8_t *buffer, size_t width, uint16_t word)
{
  buffer[0] = (uint8_t)word;
  if (width == 2)
    {
      buffer[1] = (uint8_t)(word >> 8);
    }
}

/****************************************************************************
 * Name: n32_spi_lock
 *
 * Description:
 *   Lock or unlock the SPI bus.
 *
 ****************************************************************************/

static int n32_spi_lock(FAR struct spi_dev_s *dev, bool lock)
{
  FAR struct n32_spi_inst_s *inst = (FAR struct n32_spi_inst_s *)dev;

  if (lock)
    {
      return nxmutex_lock(&inst->priv->lock);
    }

  return nxmutex_unlock(&inst->priv->lock);
}

/****************************************************************************
 * Name: n32_spi_select
 *
 * Description:
 *   Handle the chip select of a device: the board knows its pins.
 *
 ****************************************************************************/

static void n32_spi_select(FAR struct spi_dev_s *dev, uint32_t devid,
                           bool selected)
{
  FAR struct n32_spi_inst_s *inst = (FAR struct n32_spi_inst_s *)dev;

  inst->priv->config->select(dev, devid, selected);
}

/****************************************************************************
 * Name: n32_spi_setfrequency
 *
 * Description:
 *   Set the SPI frequency.  BR n divides the APB clock by 2^(n+1); the
 *   driver selects the fastest prescaler that does not exceed the request
 *   and returns the resulting frequency.
 *
 ****************************************************************************/

static uint32_t n32_spi_setfrequency(FAR struct spi_dev_s *dev,
                                     uint32_t frequency)
{
  FAR struct n32_spi_inst_s *inst = (FAR struct n32_spi_inst_s *)dev;
  FAR struct n32_spi_priv_s *priv = inst->priv;
  uint32_t actual;
  int br;

  for (br = 0; br < 7; br++)
    {
      if (frequency >= (N32_APB_FREQUENCY >> (br + 1)))
        {
          break;
        }
    }

  actual = N32_APB_FREQUENCY >> (br + 1);

  if (actual != priv->frequency)
    {
      priv->ctrl1 = (priv->ctrl1 & ~SPI_CTRL1_BR_MASK) | SPI_CTRL1_BR(br);
      n32_spi_configure(priv);
      priv->frequency = actual;
    }

  return actual;
}

/****************************************************************************
 * Name: n32_spi_setmode
 *
 * Description:
 *   Set the SPI mode, see enum spi_mode_e.
 *
 ****************************************************************************/

static void n32_spi_setmode(FAR struct spi_dev_s *dev, enum spi_mode_e mode)
{
  FAR struct n32_spi_inst_s *inst = (FAR struct n32_spi_inst_s *)dev;
  FAR struct n32_spi_priv_s *priv = inst->priv;

  if (mode <= SPIDEV_MODE3 && mode != priv->mode)
    {
      /* Mode 0: CPOL=0, CPHA=0; mode 1: CPOL=0, CPHA=1; and so on */

      priv->ctrl1 = (priv->ctrl1 &
                     ~(SPI_CTRL1_CLKPOL | SPI_CTRL1_CLKPHA)) |
                    ((mode & 2) != 0 ? SPI_CTRL1_CLKPOL : 0) |
                    ((mode & 1) != 0 ? SPI_CTRL1_CLKPHA : 0);

      n32_spi_configure(priv);
      priv->mode = mode;
    }
}

/****************************************************************************
 * Name: n32_spi_setbits
 *
 * Description:
 *   Set the number of bits per word.  The hardware supports frames of 8
 *   or 16 bits; words of up to 8 bits are sent in 8-bit frames, longer
 *   ones in 16-bit frames.
 *
 ****************************************************************************/

static void n32_spi_setbits(FAR struct spi_dev_s *dev, int nbits)
{
  FAR struct n32_spi_inst_s *inst = (FAR struct n32_spi_inst_s *)dev;
  FAR struct n32_spi_priv_s *priv = inst->priv;
  uint8_t width = nbits > 8 ? 16 : 8;

  if (nbits > 0 && nbits <= 16 && width != priv->nbits)
    {
      priv->ctrl1 = (priv->ctrl1 & ~SPI_CTRL1_DATFF) |
                    (width == 16 ? SPI_CTRL1_DATFF : 0);
      n32_spi_configure(priv);
      priv->nbits = width;
    }
}

/****************************************************************************
 * Name: n32_spi_cmddata
 *
 * Description:
 *   Select command or data mode of a device: the board knows how.
 *
 ****************************************************************************/

#ifdef CONFIG_SPI_CMDDATA
static int n32_spi_cmddata(FAR struct spi_dev_s *dev, uint32_t devid,
                           bool cmd)
{
  FAR struct n32_spi_inst_s *inst = (FAR struct n32_spi_inst_s *)dev;

  return inst->priv->config->cmddata(dev, devid, cmd);
}
#endif

/****************************************************************************
 * Name: n32_spi_send
 *
 * Description:
 *   Exchange one word on SPI.
 *
 ****************************************************************************/

static uint32_t n32_spi_send(FAR struct spi_dev_s *dev, uint32_t wd)
{
  uint16_t word = (uint16_t)wd;
  uint16_t rx   = 0;

  n32_spi_exchange(dev, &word, &rx, 1);
  return rx;
}

/****************************************************************************
 * Name: n32_spi_exchange
 *
 * Description:
 *   Exchange a block of words on SPI.
 *
 *   See the transfer engine notes at the top of this file.
 *
 *   Every wait is bounded: a transfer that makes no progress within
 *   SPI_TIMEOUT iterations is given up, the SPI is reset and -ETIMEDOUT
 *   is returned.
 *
 ****************************************************************************/

static int n32_spi_exchange(FAR struct spi_dev_s *dev,
                            FAR const void *txbuffer, FAR void *rxbuffer,
                            size_t nwords)
{
  FAR struct n32_spi_inst_s *inst = (FAR struct n32_spi_inst_s *)dev;
  FAR struct n32_spi_priv_s *priv = inst->priv;
  FAR const uint8_t *tx = txbuffer;
  FAR uint8_t *rx      = rxbuffer;

  /* Width counts the bytes of a word.  txleft and rxleft count the words
   * left to queue and to read; txcnt and rxcnt hold the FIFO levels.
   */

  size_t width      = priv->nbits > 8 ? 2 : 1;
  size_t txleft     = nwords;
  size_t rxleft     = nwords;
  uint16_t txcnt;
  uint16_t rxcnt;
  uint16_t cnt;
  uint16_t sts;
  uint16_t word;
  uint32_t timeout = SPI_TIMEOUT;
  bool progress;

  DEBUGASSERT(priv != NULL);

  while (rxleft > 0)
    {
      cnt    = n32_spi_getreg16(priv, N32_SPI_FIFOCNT_OFFSET);
      txcnt  = cnt & SPI_FIFOCNT_TXFIFCNT_MASK;
      rxcnt  = (cnt & SPI_FIFOCNT_RXFIFCNT_MASK) >>
               SPI_FIFOCNT_RXFIFCNT_SHIFT;
      progress = false;

      /* Read what has arrived */

      while (rxleft > 0 && rxcnt > 0)
        {
          word = n32_spi_getreg16(priv, N32_SPI_RXFIFO_OFFSET);
          if (rx != NULL)
            {
              n32_spi_putword(rx, width, word);
              rx += width;
            }

          rxcnt--;
          rxleft--;
          progress = true;
        }

      /* Queue what the FIFOs can hold, see the transfer engine notes */

      while (txleft > 0 && rxcnt + txcnt < SPI_FIFO_DEPTH - 1)
        {
          word = tx != NULL ? n32_spi_getword(tx, width) :
                 (width == 2 ? SPI_DUMMY16 : SPI_DUMMY8);

          n32_spi_putreg16(priv, N32_SPI_DAT_OFFSET, word);
          if (tx != NULL)
            {
              tx += width;
            }

          txcnt++;
          txleft--;
          progress = true;
        }

      if (progress)
        {
          timeout = SPI_TIMEOUT;
          continue;
        }

      /* Nothing can move until the hardware has shifted another word */

      if (--timeout == 0)
        {
          n32_spi_hwinit(priv);
          return -ETIMEDOUT;
        }
    }

  /* Let the last word leave the shift register before the chip select
   * goes up.
   */

  timeout = SPI_TIMEOUT;
  sts     = n32_spi_getreg16(priv, N32_SPI_STS_OFFSET);
  while ((sts & SPI_STS_BUSY) != 0 && --timeout > 0)
    {
      sts = n32_spi_getreg16(priv, N32_SPI_STS_OFFSET);
    }

  /* An overrun cannot occur unless the FIFO levels lie; a master mode
   * error switches the instance off.  Both leave the instance in a state
   * whose recovery is not documented, so it is reset.
   */

  if ((sts & (SPI_STS_BUSY | SPI_STS_OVER | SPI_STS_MODERR)) != 0)
    {
      n32_spi_hwinit(priv);
      return (sts & SPI_STS_BUSY) != 0 ? -ETIMEDOUT : -EIO;
    }

  return OK;
}

/****************************************************************************
 * Name: n32_spi_init
 *
 * Description:
 *   Set the SPI up for its first user: select the SPI function on the
 *   pins shared with I2S, configure the pins and start the instance in
 *   FIFO mode as a master with mode 0, 8-bit words, MSB first and the
 *   lowest frequency.
 *
 *   The peripheral clock is already enabled by the board start-up logic
 *   and is left untouched.
 *
 ****************************************************************************/

static int n32_spi_init(FAR struct n32_spi_priv_s *priv)
{
  FAR const struct n32_spi_config_s *config = priv->config;
  int ret;

  if (config->remap != 0)
    {
      modifyreg32(N32_AFIO_RMP_CFG, 0, config->remap);
    }

  ret = n32_configgpio(config->sck_pin);
  if (ret < 0)
    {
      return ret;
    }

  if (config->miso_pin != 0)
    {
      ret = n32_configgpio(config->miso_pin);
      if (ret < 0)
        {
          goto errout_sck;
        }
    }

  if (config->mosi_pin != 0)
    {
      ret = n32_configgpio(config->mosi_pin);
      if (ret < 0)
        {
          goto errout_miso;
        }
    }

  priv->ctrl1     = SPI_CTRL1_SSMEN | SPI_CTRL1_SSEL | SPI_CTRL1_MSEL |
                    SPI_CTRL1_BR(7);
  priv->frequency = N32_APB_FREQUENCY >> 8;
  priv->mode      = SPIDEV_MODE0;
  priv->nbits     = 8;

  n32_spi_hwinit(priv);
  return OK;

errout_miso:
  if (config->miso_pin != 0)
    {
      n32_unconfiggpio(config->miso_pin);
    }

errout_sck:
  n32_unconfiggpio(config->sck_pin);
  return ret;
}

/****************************************************************************
 * Name: n32_spi_deinit
 *
 * Description:
 *   Shut the SPI down for its last user.
 *
 ****************************************************************************/

static int n32_spi_deinit(FAR struct n32_spi_priv_s *priv)
{
  FAR const struct n32_spi_config_s *config = priv->config;

  n32_spi_putreg16(priv, N32_SPI_CTRL2_OFFSET, 0);

  if (config->mosi_pin != 0)
    {
      n32_unconfiggpio(config->mosi_pin);
    }

  if (config->miso_pin != 0)
    {
      n32_unconfiggpio(config->miso_pin);
    }

  n32_unconfiggpio(config->sck_pin);
  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: n32_spibus_initialize
 *
 * Description:
 *   Initialize one SPI bus.
 *
 * Input Parameters:
 *   bus - SPI port number, 1 based.
 *
 * Returned Value:
 *   A reference to the SPI interface structure, NULL on failure.
 *
 ****************************************************************************/

FAR struct spi_dev_s *n32_spibus_initialize(int bus)
{
  FAR struct n32_spi_priv_s *priv = NULL;  /* private data of device with multiple instances */
  FAR struct n32_spi_inst_s *inst = NULL;  /* device, single instance */
  int ret = OK;

  /* Get SPI private structure */

  switch (bus)
    {
#ifdef CONFIG_N32H7_SPI1
      case 1:
        priv = &n32_spi1_priv;
        break;
#endif
#ifdef CONFIG_N32H7_SPI2
      case 2:
        priv = &n32_spi2_priv;
        break;
#endif
#ifdef CONFIG_N32H7_SPI3
      case 3:
        priv = &n32_spi3_priv;
        break;
#endif
#ifdef CONFIG_N32H7_SPI4
      case 4:
        priv = &n32_spi4_priv;
        break;
#endif
#ifdef CONFIG_N32H7_SPI5
      case 5:
        priv = &n32_spi5_priv;
        break;
#endif
#ifdef CONFIG_N32H7_SPI6
      case 6:
        priv = &n32_spi6_priv;
        break;
#endif
#ifdef CONFIG_N32H7_SPI7
      case 7:
        priv = &n32_spi7_priv;
        break;
#endif
      default:
        return NULL;
    }

  /* Allocate instance */

  inst = kmm_malloc(sizeof(struct n32_spi_inst_s));
  if (inst == NULL)
    {
      return NULL;
    }

  /* Initialize instance */

  inst->ops  = &g_spi_ops;
  inst->priv = priv;

  /* Init private data for the first time, increment refs count,
   * power-up hardware and configure GPIOs.
   */

  nxmutex_lock(&priv->lock);
  if (priv->refs == 0)
    {
      ret = n32_spi_init(priv);
    }

  if (ret == OK)
    {
      priv->refs++;
    }

  nxmutex_unlock(&priv->lock);

  if (ret < 0)
    {
      kmm_free(inst);
      return NULL;
    }

  return (FAR struct spi_dev_s *)inst;
}

/****************************************************************************
 * Name: n32_spibus_uninitialize
 *
 * Description:
 *   Uninitialize an SPI bus instance.  The hardware is shut down when the
 *   last instance is released.
 *
 * Input Parameters:
 *   dev - An instance previously returned by n32_spibus_initialize().
 *
 * Returned Value:
 *   OK on success, a negated errno value on failure.
 *
 ****************************************************************************/

int n32_spibus_uninitialize(FAR struct spi_dev_s *dev)
{
  FAR struct n32_spi_inst_s *inst = (FAR struct n32_spi_inst_s *)dev;
  FAR struct n32_spi_priv_s *priv;
  int ret;

  DEBUGASSERT(dev != NULL);

  priv = inst->priv;

  /* Decrement refs and check for underflow */

  if (priv->refs == 0)
    {
      return ERROR;
    }

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  if (--priv->refs)
    {
      nxmutex_unlock(&priv->lock);
      kmm_free(inst);
      return OK;
    }

  /* Disable the SPI and release the GPIOs */

  n32_spi_deinit(priv);
  nxmutex_unlock(&priv->lock);

  kmm_free(inst);
  return OK;
}

#endif /* defined(CONFIG_N32H7_SPI1) || ... || defined(CONFIG_N32H7_SPI7) */
