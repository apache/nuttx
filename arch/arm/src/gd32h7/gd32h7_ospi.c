/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_ospi.c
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

#include <nuttx/arch.h>
#include <nuttx/cache.h>
#include <nuttx/debug.h>
#include <nuttx/kmalloc.h>
#include <nuttx/mutex.h>
#include <nuttx/spi/qspi.h>

#include <arch/board/board.h>

#include "arm_internal.h"
#include "chip.h"
#include "gd32h7_gpio.h"
#include "gd32h7_ospi.h"
#include "hardware/gd32h7_memorymap.h"
#include "hardware/gd32h7_ospi.h"
#include "hardware/gd32h7_rcu.h"

#ifdef CONFIG_ARM_MPU
#  include "mpu.h"
#endif

#ifdef CONFIG_GD32H7_OSPI

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The OSPI kernel clock is CK_AHB (GD32H73x_75x User Manual Rev1.8,
 * section 6.2, "The OSPI is clocked by the clock of CK_AHB"); there is no
 * clock source selector.
 */

#define OSPI_CLOCK          BOARD_HCLK_FREQUENCY

/* Above 40 MHz the data must be sampled 1/2 cycle later (TIMCFG.SSAMPLE,
 * user manual section 29.10.13).
 */

#define OSPI_SSAMPLE_FREQ   40000000

/* Minimum CS high time between two commands, in SCK cycles.  The GD25 and
 * W25 NOR flashes need 20 to 50 ns; three cycles are 150 ns at 20 MHz.
 */

#define OSPI_CSHIGH_CYCLES  3

/* Poll counts for the end of a transfer */

#define OSPI_TIMEOUT        0x00ffffff

/* Depth of the FIFO in bytes: FTL[4:0] = 31 in OSPI_CTL means 32 free
 * bytes.
 */

#define OSPI_FIFO_SIZE      32

/* Pins of a controller: SCK, CSN and IO0..IO3, and IO4..IO7 with eight
 * data lines.
 */

#define OSPI_NPINS_QUAD     6
#define OSPI_NPINS_OCTAL    10

/* Flags of transfers that are not supported: double transfer rate always,
 * eight lines on a controller with four.
 */

#define OSPI_CMD_BADFLAGS   QSPICMD_DTR
#define OSPI_CMD_OCTFLAGS   (QSPICMD_IOCTAL | QSPICMD_OCTALIO)
#define OSPI_MEM_BADFLAGS   (QSPIMEM_DTR | QSPIMEM_SCRAMBLE)
#define OSPI_MEM_OCTFLAGS   (QSPIMEM_IOCTAL | QSPIMEM_OCTALIO)

/* OSPIM port configurations: every signal of the port from OSPI0 (the reset
 * value of port 0) or from OSPI1 (the reset value of port 1).
 */

#define OSPIM_PORT_OSPI0    (OSPIM_PCFG_SCKEN | OSPIM_PCFG_NCSEN | \
                             OSPIM_PCFG_POLEN | OSPIM_PCFG_POHEN | \
                             (OSPIM_SRC_OSPI0_IOLO << \
                              OSPIM_PCFG_SRCPLIO_SHIFT) | \
                             (OSPIM_SRC_OSPI0_IOHI << \
                              OSPIM_PCFG_SRCPHIO_SHIFT))
#define OSPIM_PORT_OSPI1    (OSPIM_PCFG_SCKEN | OSPIM_PCFG_SRCPCK | \
                             OSPIM_PCFG_NCSEN | OSPIM_PCFG_SRCPCS | \
                             OSPIM_PCFG_POLEN | OSPIM_PCFG_POHEN | \
                             (OSPIM_SRC_OSPI1_IOLO << \
                              OSPIM_PCFG_SRCPLIO_SHIFT) | \
                             (OSPIM_SRC_OSPI1_IOHI << \
                              OSPIM_PCFG_SRCPHIO_SHIFT))

/* Mode byte sent by quad I/O reads, see ospi_memtcfg() */

#define OSPI_MODE_BYTE      0xff

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gd32_ospidev_s
{
  struct qspi_dev_s qspi;       /* Externally visible part of the device */
  uint32_t base;                /* Register base address */
  uint32_t membase;             /* Memory-mapped window */
  uint32_t rcuen;               /* Clock enable bit in RCU_AHB3EN */
  uint32_t rcurst;              /* Reset bit in RCU_AHB3RST */
  uint32_t pcfg;                /* OSPIM port configuration register */
  uint32_t pcfgval;             /* Its value: the port from this OSPI */
  uint32_t pcfgoff;             /* Port to disable, or 0 */

  /* Pins: SCK, CSN, IO0..IO3, then IO4..IO7 when octal */

  uint32_t pins[OSPI_NPINS_OCTAL];
  uint8_t npins;                /* Number of pins used */
  bool octal;                   /* Eight data lines */
  uint8_t sizelog2;             /* Memory size, log2 of bytes */
  mutex_t lock;                 /* Assures mutually exclusive access */
  uint32_t frequency;           /* Requested clock frequency */
  uint32_t actual;              /* Actual clock frequency */
  uint8_t psc;                  /* Clock prescaler (DCFG1.PSC) */
  uint8_t mode;                 /* Mode 0 or 3 */
  bool initialized;
  bool memmap;                  /* In memory-mapped mode */
  bool sampledelay;             /* Sample with the clock of the CPDM */
#ifdef CONFIG_ARM_MPU
  int mpuregion;                /* MPU region of the window, -1 if none */
#endif
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int      ospi_lock(struct qspi_dev_s *dev, bool lock);
static uint32_t ospi_setfrequency(struct qspi_dev_s *dev,
                                  uint32_t frequency);
static void     ospi_setmode(struct qspi_dev_s *dev, enum qspi_mode_e mode);
static void     ospi_setbits(struct qspi_dev_s *dev, int nbits);
static int      ospi_command(struct qspi_dev_s *dev,
                             struct qspi_cmdinfo_s *cmdinfo);
static int      ospi_memory(struct qspi_dev_s *dev,
                            struct qspi_meminfo_s *meminfo);
static void    *ospi_alloc(struct qspi_dev_s *dev, size_t buflen);
static void     ospi_free(struct qspi_dev_s *dev, void *buffer);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct qspi_ops_s g_ospi_ops =
{
  .lock         = ospi_lock,
  .setfrequency = ospi_setfrequency,
  .setmode      = ospi_setmode,
  .setbits      = ospi_setbits,
  .command      = ospi_command,
  .memory       = ospi_memory,
  .alloc        = ospi_alloc,
  .free         = ospi_free,
};

#ifdef CONFIG_GD32H7_OSPI0
static struct gd32_ospidev_s g_ospi0dev =
{
  .qspi =
  {
    .ops = &g_ospi_ops,
  },
  .base     = GD32H7_OSPI0_BASE,
  .membase  = GD32H7_OSPI0_MEM_BASE,
  .rcuen    = RCU_AHB3EN_OSPI0EN,
  .rcurst   = RCU_AHB3RST_OSPI0RST,
  .pcfg     = GD32H7_OSPIM_PCFG0,
  .pcfgval  = OSPIM_PORT_OSPI0,
  .pins     =
  {
    GPIO_OSPI0_SCK, GPIO_OSPI0_CSN, GPIO_OSPI0_IO0, GPIO_OSPI0_IO1,
    GPIO_OSPI0_IO2, GPIO_OSPI0_IO3,
#ifdef CONFIG_GD32H7_OSPI0_OCTAL
    GPIO_OSPI0_IO4, GPIO_OSPI0_IO5, GPIO_OSPI0_IO6, GPIO_OSPI0_IO7
#endif
  },
#ifdef CONFIG_GD32H7_OSPI0_OCTAL
  .npins    = OSPI_NPINS_OCTAL,
  .octal    = true,
#else
  .npins    = OSPI_NPINS_QUAD,
#endif
  .sizelog2 = CONFIG_GD32H7_OSPI0_SIZE_LOG2,
  .lock     = NXMUTEX_INITIALIZER,
#ifdef CONFIG_ARM_MPU
  .mpuregion = -1,
#endif
};
#endif

#ifdef CONFIG_GD32H7_OSPI1
static struct gd32_ospidev_s g_ospi1dev =
{
  .qspi =
  {
    .ops = &g_ospi_ops,
  },
  .base     = GD32H7_OSPI1_BASE,
  .membase  = GD32H7_OSPI1_MEM_BASE,
  .rcuen    = RCU_AHB3EN_OSPI1EN,
  .rcurst   = RCU_AHB3RST_OSPI1RST,
#ifdef CONFIG_GD32H7_OSPI1_PORT0
  .pcfg     = GD32H7_OSPIM_PCFG0,
  .pcfgoff  = GD32H7_OSPIM_PCFG1,
#else
  .pcfg     = GD32H7_OSPIM_PCFG1,
#endif
  .pcfgval  = OSPIM_PORT_OSPI1,
  .pins     =
  {
    GPIO_OSPI1_SCK, GPIO_OSPI1_CSN, GPIO_OSPI1_IO0, GPIO_OSPI1_IO1,
    GPIO_OSPI1_IO2, GPIO_OSPI1_IO3,
#ifdef CONFIG_GD32H7_OSPI1_OCTAL
    GPIO_OSPI1_IO4, GPIO_OSPI1_IO5, GPIO_OSPI1_IO6, GPIO_OSPI1_IO7
#endif
  },
#ifdef CONFIG_GD32H7_OSPI1_OCTAL
  .npins    = OSPI_NPINS_OCTAL,
  .octal    = true,
#else
  .npins    = OSPI_NPINS_QUAD,
#endif
  .sizelog2 = CONFIG_GD32H7_OSPI1_SIZE_LOG2,
  .lock     = NXMUTEX_INITIALIZER,
#ifdef CONFIG_ARM_MPU
  .mpuregion = -1,
#endif
};
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ospi_cmd_badflags and ospi_mem_badflags
 *
 * Description:
 *   The flags of a command or memory transfer that the controller cannot
 *   do: eight lines are refused on a controller wired with four.
 *
 ****************************************************************************/

static uint32_t ospi_cmd_badflags(struct gd32_ospidev_s *priv)
{
  return priv->octal ? OSPI_CMD_BADFLAGS :
                       OSPI_CMD_BADFLAGS | OSPI_CMD_OCTFLAGS;
}

static uint32_t ospi_mem_badflags(struct gd32_ospidev_s *priv)
{
  return priv->octal ? OSPI_MEM_BADFLAGS :
                       OSPI_MEM_BADFLAGS | OSPI_MEM_OCTFLAGS;
}

/****************************************************************************
 * Name: ospi_wait_idle
 *
 * Description:
 *   Wait until the controller is not busy any more.  CTL, DCFG0/1, TCFG,
 *   TIMCFG, INS, ALTE and DTLEN cannot be written while BUSY is set.
 *
 ****************************************************************************/

static int ospi_wait_idle(struct gd32_ospidev_s *priv)
{
  uint32_t timeout = OSPI_TIMEOUT;

  while ((getreg32(GD32H7_OSPI_STAT(priv->base)) & OSPI_STAT_BUSY) != 0)
    {
      if (--timeout == 0)
        {
          return -ETIMEDOUT;
        }
    }

  return OK;
}

/****************************************************************************
 * Name: ospi_wait_status
 *
 * Description:
 *   Wait until any of the given status flags is set.
 *
 ****************************************************************************/

static int ospi_wait_status(struct gd32_ospidev_s *priv, uint32_t flags)
{
  uint32_t timeout = OSPI_TIMEOUT;
  uint32_t stat;

  do
    {
      stat = getreg32(GD32H7_OSPI_STAT(priv->base));
      if ((stat & OSPI_STAT_TERR) != 0)
        {
          putreg32(OSPI_STATC_TERRC, GD32H7_OSPI_STATC(priv->base));
          return -EIO;
        }

      if (--timeout == 0)
        {
          return -ETIMEDOUT;
        }
    }
  while ((stat & flags) == 0);

  return OK;
}

/****************************************************************************
 * Name: ospi_wait_fifo_space
 *
 * Description:
 *   Wait until the FIFO can take one more byte to write.  The FIFO level
 *   is used and not FT: in the indirect write mode FT stays clear until
 *   the transfer has started, and without an address phase the transfer
 *   only starts with the first byte written to DATA (measured: STAT = 0
 *   with an empty FIFO after INS was written for a write status register
 *   command).
 *
 ****************************************************************************/

static int ospi_wait_fifo_space(struct gd32_ospidev_s *priv)
{
  uint32_t timeout = OSPI_TIMEOUT;
  uint32_t stat;

  do
    {
      stat = getreg32(GD32H7_OSPI_STAT(priv->base));
      if ((stat & OSPI_STAT_TERR) != 0)
        {
          putreg32(OSPI_STATC_TERRC, GD32H7_OSPI_STATC(priv->base));
          return -EIO;
        }

      if (--timeout == 0)
        {
          return -ETIMEDOUT;
        }
    }
  while (((stat & OSPI_STAT_FL_MASK) >> OSPI_STAT_FL_SHIFT) >=
         OSPI_FIFO_SIZE);

  return OK;
}

/****************************************************************************
 * Name: ospi_hw_setup
 *
 * Description:
 *   Program the controller after a reset: indirect write mode, a FIFO
 *   threshold of one byte, the memory size, the CS high time and the clock
 *   prescaler.
 *
 ****************************************************************************/

static void ospi_hw_setup(struct gd32_ospidev_s *priv)
{
  uint32_t timcfg = 0;

  putreg32(0, GD32H7_OSPI_CTL(priv->base));

  /* Micron mode (the reset value) is the regular SPI protocol on 1, 2, 4
   * or 8 lines.
   */

  putreg32(OSPI_DCFG0_DTYSEL_MICRON |
           OSPI_DCFG0_MESZ(priv->sizelog2) |
           OSPI_DCFG0_CSHC(OSPI_CSHIGH_CYCLES) |
           (priv->sampledelay ? OSPI_DCFG0_RSCKDEN : 0),
           GD32H7_OSPI_DCFG0(priv->base));

  putreg32((uint32_t)priv->psc << OSPI_DCFG1_PSC_SHIFT,
           GD32H7_OSPI_DCFG1(priv->base));

  if (priv->actual > OSPI_SSAMPLE_FREQ)
    {
      timcfg |= OSPI_TIMCFG_SSAMPLE;
    }

  putreg32(timcfg, GD32H7_OSPI_TIMCFG(priv->base));
  putreg32(0, GD32H7_OSPI_WTCFG(priv->base));
  putreg32(OSPI_STATC_ALL, GD32H7_OSPI_STATC(priv->base));
  putreg32(OSPI_CTL_FTL(1) | OSPI_CTL_FMOD_IWRITE | OSPI_CTL_OSPIEN,
           GD32H7_OSPI_CTL(priv->base));
}

/****************************************************************************
 * Name: ospi_setsampledelay
 *
 * Description:
 *   Sample the data with SCK delayed by the CPDM (OSPI_DCFG0 RSCKDEN) or
 *   on SCK.  DCFG0 changes with the controller disabled; CTL.RCKDVMUX
 *   stays 0, so the delayed clock comes from the CPDM.
 *
 ****************************************************************************/

static void ospi_setsampledelay(struct gd32_ospidev_s *priv, bool enable)
{
  uint32_t ctl;

  priv->sampledelay = enable;
  ctl = getreg32(GD32H7_OSPI_CTL(priv->base)) & ~OSPI_CTL_RCKDVMUX;
  putreg32(ctl & ~OSPI_CTL_OSPIEN, GD32H7_OSPI_CTL(priv->base));
  modifyreg32(GD32H7_OSPI_DCFG0(priv->base), OSPI_DCFG0_RSCKDEN,
              enable ? OSPI_DCFG0_RSCKDEN : 0);
  putreg32(ctl, GD32H7_OSPI_CTL(priv->base));
}

/****************************************************************************
 * Name: ospi_reset
 *
 * Description:
 *   Reset the controller through the RCU and program it again.  This is
 *   the only way to stop the memory-mapped mode: there is no abort bit and
 *   the controller stays busy, with CSN low, after a prefetch.
 *
 ****************************************************************************/

static void ospi_reset(struct gd32_ospidev_s *priv)
{
  /* The reset also clears the CPDM of the controller: sample on SCK */

  if (priv->sampledelay)
    {
      spiwarn("WARNING: sampling back on SCK after a reset\n");
      priv->sampledelay = false;
    }

  modifyreg32(GD32H7_RCU_AHB3RST, 0, priv->rcurst);
  modifyreg32(GD32H7_RCU_AHB3RST, priv->rcurst, 0);
  ospi_hw_setup(priv);
}

/****************************************************************************
 * Name: ospi_lines
 *
 * Description:
 *   Return the TCFG field value for a phase on 1, 2, 4 or 8 lines.
 *
 ****************************************************************************/

static inline uint32_t ospi_lines(bool dual, bool quad, bool octal)
{
  return octal ? OSPI_LINES_8 : quad ? OSPI_LINES_4 :
         dual ? OSPI_LINES_2 : OSPI_LINES_1;
}

/****************************************************************************
 * Name: ospi_transfer
 *
 * Description:
 *   Run one indirect mode transfer.  'tcfg' is the frame format with the
 *   instruction phase.  The functional mode is selected first, then the
 *   registers are written in the order of the user manual (section 29.5.3);
 *   the transfer starts when INS is written (no address, no data or a
 *   read), when ADDR is written (an address, no data or a read) or when the
 *   first byte is written to DATA (data to write).
 *
 ****************************************************************************/

static int ospi_transfer(struct gd32_ospidev_s *priv, uint32_t tcfg,
                         uint8_t dummies, uint16_t cmd, bool hasaddr,
                         uint32_t addr, uint8_t *buffer, size_t buflen,
                         bool read)
{
  uint32_t base = priv->base;
  uint32_t timcfg;
  size_t i;
  int ret;

  ret = ospi_wait_idle(priv);
  if (ret < 0)
    {
      goto errout;
    }

  putreg32(OSPI_STATC_ALL, GD32H7_OSPI_STATC(base));

  /* "No data" is only valid in the indirect write mode */

  modifyreg32(GD32H7_OSPI_CTL(base), OSPI_CTL_FMOD_MASK,
              read && buflen > 0 ? OSPI_CTL_FMOD_IREAD :
                                   OSPI_CTL_FMOD_IWRITE);

  if (buflen > 0)
    {
      putreg32(buflen - 1, GD32H7_OSPI_DTLEN(base));
    }

  timcfg  = getreg32(GD32H7_OSPI_TIMCFG(base)) & ~OSPI_TIMCFG_DUMYC_MASK;
  timcfg |= ((uint32_t)dummies << OSPI_TIMCFG_DUMYC_SHIFT) &
            OSPI_TIMCFG_DUMYC_MASK;
  putreg32(timcfg, GD32H7_OSPI_TIMCFG(base));

  putreg32(tcfg, GD32H7_OSPI_TCFG(base));

  if ((tcfg & OSPI_TCFG_ALTEMOD_MASK) != 0)
    {
      putreg32(OSPI_MODE_BYTE, GD32H7_OSPI_ALTE(base));
    }

  putreg32(cmd, GD32H7_OSPI_INS(base));

  if (hasaddr)
    {
      putreg32(addr, GD32H7_OSPI_ADDR(base));
    }

  for (i = 0; i < buflen; i++)
    {
      ret = read ? ospi_wait_status(priv, OSPI_STAT_FT | OSPI_STAT_TC) :
                   ospi_wait_fifo_space(priv);
      if (ret < 0)
        {
          goto errout;
        }

      if (read)
        {
          buffer[i] = getreg8(GD32H7_OSPI_DATA(base));
        }
      else
        {
          putreg8(buffer[i], GD32H7_OSPI_DATA(base));
        }
    }

  ret = ospi_wait_status(priv, OSPI_STAT_TC);
  if (ret < 0)
    {
      goto errout;
    }

  putreg32(OSPI_STATC_TCC, GD32H7_OSPI_STATC(base));
  return OK;

errout:

  /* There is no abort bit: reset the controller to end the transfer */

  spierr("ERROR: OSPI transfer of %02x failed: %d (STAT %08" PRIx32 ")\n",
         cmd, ret, getreg32(GD32H7_OSPI_STAT(base)));
  ospi_reset(priv);
  return ret;
}

/****************************************************************************
 * Name: ospi_lock
 ****************************************************************************/

static int ospi_lock(struct qspi_dev_s *dev, bool lock)
{
  struct gd32_ospidev_s *priv = (struct gd32_ospidev_s *)dev;

  if (lock)
    {
      return nxmutex_lock(&priv->lock);
    }

  return nxmutex_unlock(&priv->lock);
}

/****************************************************************************
 * Name: ospi_setfrequency
 ****************************************************************************/

static uint32_t ospi_setfrequency(struct qspi_dev_s *dev,
                                  uint32_t frequency)
{
  struct gd32_ospidev_s *priv = (struct gd32_ospidev_s *)dev;
  uint32_t psc;
  uint32_t timcfg;

  if (frequency == 0)
    {
      return 0;
    }

  /* The clock cannot change in the memory-mapped mode */

  if (priv->memmap || frequency == priv->frequency)
    {
      return priv->actual;
    }

  /* SCK = OSPI_CLOCK / (PSC + 1), rounded down to the requested value */

  psc = (OSPI_CLOCK + frequency - 1) / frequency;
  psc = psc > 0 ? psc - 1 : 0;
  if (psc > 255)
    {
      psc = 255;
    }

  if (ospi_wait_idle(priv) < 0)
    {
      return priv->actual;
    }

  /* The CPDM was calibrated for the old SCK period: sample on SCK */

  if (priv->sampledelay && psc != priv->psc)
    {
      spiwarn("WARNING: sampling back on SCK after a change of SCK\n");
      ospi_setsampledelay(priv, false);
    }

  priv->frequency = frequency;
  priv->psc       = psc;
  priv->actual    = OSPI_CLOCK / (psc + 1);

  modifyreg32(GD32H7_OSPI_DCFG1(priv->base), OSPI_DCFG1_PSC_MASK,
              psc << OSPI_DCFG1_PSC_SHIFT);

  timcfg = getreg32(GD32H7_OSPI_TIMCFG(priv->base)) & ~OSPI_TIMCFG_SSAMPLE;
  if (priv->actual > OSPI_SSAMPLE_FREQ)
    {
      timcfg |= OSPI_TIMCFG_SSAMPLE;
    }

  putreg32(timcfg, GD32H7_OSPI_TIMCFG(priv->base));

  spiinfo("Frequency %" PRIu32 " -> %" PRIu32 "\n", frequency,
          priv->actual);
  return priv->actual;
}

/****************************************************************************
 * Name: ospi_setmode
 ****************************************************************************/

static void ospi_setmode(struct qspi_dev_s *dev, enum qspi_mode_e mode)
{
  struct gd32_ospidev_s *priv = (struct gd32_ospidev_s *)dev;

  /* The controller has no clock polarity setting: SCK is low while idle
   * and the data is sampled on the rising edge (mode 0).  A NOR flash
   * works the same in mode 3, which is accepted as well.
   */

  if (mode != QSPIDEV_MODE0 && mode != QSPIDEV_MODE3)
    {
      spiwarn("WARNING: mode %d not supported\n", mode);
    }

  priv->mode = mode;
}

/****************************************************************************
 * Name: ospi_setbits
 ****************************************************************************/

static void ospi_setbits(struct qspi_dev_s *dev, int nbits)
{
  /* Only 8-bit transfers are supported */

  DEBUGASSERT(nbits == 8);
}

/****************************************************************************
 * Name: ospi_command
 ****************************************************************************/

static int ospi_command(struct qspi_dev_s *dev,
                        struct qspi_cmdinfo_s *cmdinfo)
{
  struct gd32_ospidev_s *priv = (struct gd32_ospidev_s *)dev;
  uint32_t tcfg;
  uint32_t ilines;
  uint32_t lines;

  /* Reject commands issued while in memory-mapped mode, which they would
   * disturb.  The memory-mapped mode must be left first.
   */

  if (priv->memmap)
    {
      return -EBUSY;
    }

  if ((cmdinfo->flags & ospi_cmd_badflags(priv)) != 0)
    {
      return -EINVAL;
    }

  ilines = ospi_lines(QSPICMD_ISIDUAL(cmdinfo->flags),
                      QSPICMD_ISIQUAD(cmdinfo->flags),
                      QSPICMD_ISIOCTAL(cmdinfo->flags));
  lines  = QSPICMD_ISOCTALIO(cmdinfo->flags) ? OSPI_LINES_8 : ilines;

  tcfg = ilines << OSPI_TCFG_IMOD_SHIFT;

  /* An instruction on eight lines has two bytes unless told otherwise */

  if (QSPICMD_ISIOCTAL(cmdinfo->flags) && !QSPICMD_ISIBYTE(cmdinfo->flags))
    {
      tcfg |= 1 << OSPI_TCFG_INSSZ_SHIFT;
    }

  if (QSPICMD_ISADDRESS(cmdinfo->flags))
    {
      DEBUGASSERT(cmdinfo->addrlen >= 1 && cmdinfo->addrlen <= 4);
      tcfg |= (lines << OSPI_TCFG_ADDRMOD_SHIFT) |
              ((uint32_t)(cmdinfo->addrlen - 1) << OSPI_TCFG_ADDRSZ_SHIFT);
    }

  if (QSPICMD_ISDATA(cmdinfo->flags))
    {
      DEBUGASSERT(cmdinfo->buffer != NULL && cmdinfo->buflen > 0);
      tcfg |= lines << OSPI_TCFG_DATAMOD_SHIFT;
    }

  return ospi_transfer(priv, tcfg, 0, cmdinfo->cmd,
                       QSPICMD_ISADDRESS(cmdinfo->flags), cmdinfo->addr,
                       cmdinfo->buffer,
                       QSPICMD_ISDATA(cmdinfo->flags) ? cmdinfo->buflen : 0,
                       QSPICMD_ISREAD(cmdinfo->flags));
}

/****************************************************************************
 * Name: ospi_memtcfg
 *
 * Description:
 *   Return the frame format of a memory read or write and its number of
 *   dummy cycles.
 *
 *   In a quad I/O read (1-4-4, e.g. 0xeb) the first two cycles after the
 *   address are the mode bits M7-M0 of the flash, which the upper half
 *   counts as dummy cycles.  Left floating they can read as M5-M4 = 10,
 *   which puts a GD25 or W25 flash in its continuous read mode: the flash
 *   then takes the next instruction byte as an address.  So these two
 *   cycles are sent as an alternate byte of 0xff on four lines instead.
 *
 ****************************************************************************/

static uint32_t ospi_memtcfg(const struct qspi_meminfo_s *meminfo,
                             uint8_t *dummies)
{
  uint32_t ilines;
  uint32_t alines;
  uint32_t dlines;
  uint32_t tcfg;

  ilines = ospi_lines(QSPIMEM_ISIDUAL(meminfo->flags),
                      QSPIMEM_ISIQUAD(meminfo->flags),
                      QSPIMEM_ISIOCTAL(meminfo->flags));

  if (QSPIMEM_ISOCTALIO(meminfo->flags))
    {
      alines = OSPI_LINES_8;
      dlines = OSPI_LINES_8;
    }
  else if (QSPIMEM_ISQUADIO(meminfo->flags))
    {
      alines = OSPI_LINES_4;
      dlines = OSPI_LINES_4;
    }
  else if (QSPIMEM_ISDUALIO(meminfo->flags))
    {
      alines = OSPI_LINES_2;
      dlines = OSPI_LINES_2;
    }
  else
    {
      alines = ilines;
      dlines = QSPIMEM_ISQUADDATA(meminfo->flags) ? OSPI_LINES_4 : ilines;
    }

  DEBUGASSERT(meminfo->addrlen >= 1 && meminfo->addrlen <= 4);

  tcfg = (ilines << OSPI_TCFG_IMOD_SHIFT) |
         (alines << OSPI_TCFG_ADDRMOD_SHIFT) |
         ((uint32_t)(meminfo->addrlen - 1) << OSPI_TCFG_ADDRSZ_SHIFT) |
         (dlines << OSPI_TCFG_DATAMOD_SHIFT);

  if (QSPIMEM_ISIOCTAL(meminfo->flags) && !QSPIMEM_ISIBYTE(meminfo->flags))
    {
      tcfg |= 1 << OSPI_TCFG_INSSZ_SHIFT;
    }

  *dummies = QSPIMEM_ISREAD(meminfo->flags) ? meminfo->dummies : 0;

  if (QSPIMEM_ISREAD(meminfo->flags) && QSPIMEM_ISQUADIO(meminfo->flags) &&
      *dummies >= 2)
    {
      tcfg     |= OSPI_LINES_4 << OSPI_TCFG_ALTEMOD_SHIFT;
      *dummies -= 2;
    }

  return tcfg;
}

/****************************************************************************
 * Name: ospi_memory
 ****************************************************************************/

static int ospi_memory(struct qspi_dev_s *dev,
                       struct qspi_meminfo_s *meminfo)
{
  struct gd32_ospidev_s *priv = (struct gd32_ospidev_s *)dev;
  uint8_t dummies;
  uint32_t tcfg;

  /* Reject transfers issued while in memory-mapped mode, which they would
   * disturb.  The memory-mapped mode must be left first.
   */

  if (priv->memmap)
    {
      return -EBUSY;
    }

  if ((meminfo->flags & ospi_mem_badflags(priv)) != 0)
    {
      return -EINVAL;
    }

  DEBUGASSERT(meminfo->buffer != NULL && meminfo->buflen > 0);

  tcfg = ospi_memtcfg(meminfo, &dummies);

  return ospi_transfer(priv, tcfg, dummies, meminfo->cmd, true,
                       meminfo->addr, meminfo->buffer, meminfo->buflen,
                       QSPIMEM_ISREAD(meminfo->flags));
}

/****************************************************************************
 * Name: ospi_alloc and ospi_free
 ****************************************************************************/

static void *ospi_alloc(struct qspi_dev_s *dev, size_t buflen)
{
  return kmm_malloc(buflen);
}

static void ospi_free(struct qspi_dev_s *dev, void *buffer)
{
  kmm_free(buffer);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_ospi_initialize
 ****************************************************************************/

struct qspi_dev_s *gd32_ospi_initialize(int intf)
{
  struct gd32_ospidev_s *priv;
  unsigned int i;

  switch (intf)
    {
#ifdef CONFIG_GD32H7_OSPI0
      case 0:
        priv = &g_ospi0dev;
        break;
#endif

#ifdef CONFIG_GD32H7_OSPI1
      case 1:
        priv = &g_ospi1dev;
        break;
#endif

      default:
        return NULL;
    }

  nxmutex_lock(&priv->lock);

  if (!priv->initialized)
    {
      for (i = 0; i < priv->npins; i++)
        {
          gd32_gpio_config(priv->pins[i]);
        }

      modifyreg32(GD32H7_RCU_AHB3EN, 0, RCU_AHB3EN_OSPIMEN | priv->rcuen);
      UNUSED(getreg32(GD32H7_RCU_AHB3EN));

      /* OSPIM: every signal of the port from this controller, which is
       * the reset value for OSPI0 on port 0 and OSPI1 on port 1; it is
       * written in case a boot loader changed it.  With OSPI1 on port 0,
       * port 1 is disabled, so that its pins carry nothing.  The other
       * port is left alone otherwise.
       */

      if (priv->pcfgoff != 0)
        {
          putreg32(0, priv->pcfgoff);
        }

      putreg32(priv->pcfgval, priv->pcfg);

      /* A slow clock until the upper half asks for more */

      priv->psc       = 255;
      priv->actual    = OSPI_CLOCK / 256;
      priv->frequency = 0;
      priv->mode      = QSPIDEV_MODE0;
      priv->memmap    = false;

      ospi_reset(priv);
      priv->initialized = true;
    }

  nxmutex_unlock(&priv->lock);
  return &priv->qspi;
}

/****************************************************************************
 * Name: gd32_ospi_enter_memorymapped
 ****************************************************************************/

int gd32_ospi_enter_memorymapped(struct qspi_dev_s *dev,
                                 const struct qspi_meminfo_s *meminfo)
{
  struct gd32_ospidev_s *priv = (struct gd32_ospidev_s *)dev;
  uint32_t base = priv->base;
  uint32_t timcfg;
  uint32_t tcfg;
  uint8_t dummies;
  int ret = OK;

  if (!QSPIMEM_ISREAD(meminfo->flags) ||
      (meminfo->flags & ospi_mem_badflags(priv)) != 0)
    {
      return -EINVAL;
    }

  ospi_lock(dev, true);

  if (priv->memmap)
    {
      goto out;
    }

  ret = ospi_wait_idle(priv);
  if (ret < 0)
    {
      goto out;
    }

  /* Read frame format (user manual section 29.5.3, memory map mode).  The
   * write frame format (WTCFG) stays empty: the window is read-only.
   * Writing INS starts nothing in the indirect write mode while TCFG has
   * an address and data phase.
   */

  modifyreg32(GD32H7_OSPI_CTL(base), OSPI_CTL_FMOD_MASK,
              OSPI_CTL_FMOD_IWRITE);
  putreg32(OSPI_STATC_ALL, GD32H7_OSPI_STATC(base));

  tcfg = ospi_memtcfg(meminfo, &dummies);

  timcfg  = getreg32(GD32H7_OSPI_TIMCFG(base)) & ~OSPI_TIMCFG_DUMYC_MASK;
  timcfg |= ((uint32_t)dummies << OSPI_TIMCFG_DUMYC_SHIFT) &
            OSPI_TIMCFG_DUMYC_MASK;
  putreg32(timcfg, GD32H7_OSPI_TIMCFG(base));
  putreg32(tcfg, GD32H7_OSPI_TCFG(base));
  putreg32(meminfo->cmd, GD32H7_OSPI_INS(base));
  putreg32(OSPI_MODE_BYTE, GD32H7_OSPI_ALTE(base));

  /* A cacheable read of the window (a D-cache or I-cache line fill) is
   * sent with the frame in the wrap registers, even when DCFG1.WPSZ says
   * that the memory has no wrap read; only non-cacheable reads use TCFG.
   * With the wrap registers at zero the first line fill never completes
   * and the CPU stalls on the bus.  Give them the same read frame, as the
   * GigaDevice memory-mapped examples do.
   */

  putreg32(timcfg & OSPI_WPTIMCFG_READ_MASK, GD32H7_OSPI_WPTIMCFG(base));
  putreg32(tcfg, GD32H7_OSPI_WPTCFG(base));
  putreg32(meminfo->cmd, GD32H7_OSPI_WPINS(base));
  putreg32(OSPI_MODE_BYTE, GD32H7_OSPI_WPALTE(base));
  putreg32(0, GD32H7_OSPI_WTCFG(base));

  modifyreg32(GD32H7_OSPI_CTL(base), OSPI_CTL_FMOD_MASK,
              OSPI_CTL_FMOD_MMAP);

  /* Lines of the window cached in an earlier memory-mapped session may
   * be stale after an erase or a program.  Cleaning and invalidating the
   * whole D-cache costs less than invalidating the window line by line.
   */

  up_flush_dcache_all();
#ifdef CONFIG_GD32H7_OSPI_MEMMAP_EXEC
  up_invalidate_icache_all();
#endif

#ifdef CONFIG_ARM_MPU
  /* The MPU background region (gd32h7_mpuinit.c) forbids any access to
   * the window, so that the Cortex-M7 cannot read it speculatively while
   * the controller is not in the memory-mapped mode.  Open the memory
   * size now: normal memory, write-through, read-only, executable only
   * with CONFIG_GD32H7_OSPI_MEMMAP_EXEC.  An access past the memory size
   * still faults in the MPU.
   */

  if (priv->mpuregion < 0)
    {
      priv->mpuregion = mpu_configure_region(priv->membase,
                                             1ul << priv->sizelog2,
                                             MPU_RASR_TEX_SO |
                                             MPU_RASR_C |
#ifndef CONFIG_GD32H7_OSPI_MEMMAP_EXEC
                                             MPU_RASR_XN |
#endif
                                             MPU_RASR_AP_RORO);
    }
  else
    {
      mpu_enable_region(priv->mpuregion, true);
    }

  UP_ISB();
#endif

  priv->memmap = true;
  spiinfo("OSPI memory mapped at %08" PRIx32 "\n", priv->membase);

out:
  ospi_lock(dev, false);
  return ret;
}

/****************************************************************************
 * Name: gd32_ospi_sampledelay
 ****************************************************************************/

int gd32_ospi_sampledelay(struct qspi_dev_s *dev, bool enable)
{
  struct gd32_ospidev_s *priv = (struct gd32_ospidev_s *)dev;
  int ret;

  ret = ospi_lock(dev, true);
  if (ret < 0)
    {
      return ret;
    }

  if (priv->memmap)
    {
      ospi_lock(dev, false);
      return -EBUSY;
    }

  ospi_setsampledelay(priv, enable);
  ospi_lock(dev, false);
  return OK;
}

/****************************************************************************
 * Name: gd32_ospi_exit_memorymapped
 ****************************************************************************/

void gd32_ospi_exit_memorymapped(struct qspi_dev_s *dev)
{
  struct gd32_ospidev_s *priv = (struct gd32_ospidev_s *)dev;

  ospi_lock(dev, true);

  if (priv->memmap)
    {
#ifdef CONFIG_ARM_MPU
      /* Close the window first, then stop the controller */

      mpu_enable_region(priv->mpuregion, false);
      UP_ISB();
#endif

      ospi_reset(priv);
      priv->memmap = false;
    }

  ospi_lock(dev, false);
}

#endif /* CONFIG_GD32H7_OSPI */
