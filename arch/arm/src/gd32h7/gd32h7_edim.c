/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_edim.c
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

#include <sys/param.h>
#include <sys/types.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/fs/fs.h>
#include <nuttx/mutex.h>
#include <nuttx/sched.h>
#include <arch/board/board.h>
#include <arch/chip/edim.h>

#include "arm_internal.h"
#include "hardware/gd32h7_edim.h"
#include "hardware/gd32h7_pinmap.h"
#include "hardware/gd32h7_rcu.h"
#include "hardware/gd32h7_syscfg.h"
#include "gd32h7_edim.h"
#include "gd32h7_gpio.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The board.h file may provide:
 *
 *   BOARD_EDIM_GROUP0_GPIOS  Comma separated list of the GPIO_EDIM_*_GROUP0
 *                            pins wired to the encoder
 *   BOARD_EDIM_GROUP1_GPIOS  The same for group 1
 *   BOARD_EDIM_CLKSEL        RCU_CFG6_ENCODERSEL_*: source of the kernel
 *                            clocks of the A-format, T-format and EnDat
 *   BOARD_EDIM_FREQUENCY     Frequency of that source
 *
 * Without the last two the source is CK_SYS.
 */

#ifndef BOARD_EDIM_CLKSEL
#  define BOARD_EDIM_CLKSEL     RCU_CFG6_ENCODERSEL_CKSYS
#  define BOARD_EDIM_FREQUENCY  BOARD_SYSCLK_FREQUENCY
#endif

#define EDIM_NPROTO           4
#define EDIM_NONE             0xff

/* Polls with a busy wait before the thread sleeps */

#define EDIM_SPINS            200

/* Repeats of the reset commands, as in the GD32 firmware library */

#define EDIM_AFMT_RESET_CNT   8
#define EDIM_TFMT_RESET_CNT   10

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gd32_edim_proto_s
{
  uint32_t en;       /* RCU_ADDAPB2EN bit */
  uint32_t rst;      /* RCU_ADDAPB2RST bit */
  uint8_t  divshift; /* RCU_CFG6 divider field, 0 if none */
  uint32_t maxclk;   /* Kernel clock that the baud rates assume */
};

struct gd32_edim_baud_s
{
  uint32_t rate;
  uint32_t regval;
};

struct gd32_edim_s
{
  mutex_t  lock;
  uint8_t  crefs;    /* Number of opens */
  uint8_t  proto;    /* EDIM_PROTO_*, or EDIM_NONE */
  uint8_t  group;    /* Pin group in use */
  uint8_t  nslaves;  /* A-format and BiSS-C */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int gd32_edim_open(FAR struct file *filep);
static int gd32_edim_close(FAR struct file *filep);
static int gd32_edim_ioctl(FAR struct file *filep, int cmd,
                           unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct file_operations g_edim_fops =
{
  .open  = gd32_edim_open,
  .close = gd32_edim_close,
  .ioctl = gd32_edim_ioctl,
};

static const struct gd32_edim_proto_s g_edim_proto[EDIM_NPROTO] =
{
  [EDIM_PROTO_AFMT]  =
  {
    RCU_ADDAPB2EN_AFMTEN, RCU_ADDAPB2RST_AFMTRST, RCU_CFG6_AFMTDIV_SHIFT,
    80000000
  },
  [EDIM_PROTO_TFMT]  =
  {
    RCU_ADDAPB2EN_TFMTEN, RCU_ADDAPB2RST_TFMTRST, RCU_CFG6_TFMTDIV_SHIFT,
    80000000
  },
  [EDIM_PROTO_ENDAT] =
  {
    RCU_ADDAPB2EN_ENDATEN, RCU_ADDAPB2RST_ENDATRST,
    RCU_CFG6_ENDATDIV_SHIFT, 100000000
  },
  [EDIM_PROTO_BISS]  =
  {
    RCU_ADDAPB2EN_BISSEN, RCU_ADDAPB2RST_BISSRST, 0, 0
  },
};

static const struct gd32_edim_baud_s g_afmt_baud[] =
{
  { 2500000,  AFMT_CFG_BAUD_2M5  },
  { 4000000,  AFMT_CFG_BAUD_4M   },
  { 6670000,  AFMT_CFG_BAUD_6M67 },
  { 6667000,  AFMT_CFG_BAUD_6M67 },
  { 8000000,  AFMT_CFG_BAUD_8M   },
  { 16000000, AFMT_CFG_BAUD_16M  },
};

static const struct gd32_edim_baud_s g_endat_baud[] =
{
  { 16670000, ENDAT_TCLK_16M67 },
  { 8330000,  ENDAT_TCLK_8M33  },
  { 4160000,  ENDAT_TCLK_4M16  },
  { 2000000,  ENDAT_TCLK_2M    },
  { 1000000,  ENDAT_TCLK_1M    },
  { 200000,   ENDAT_TCLK_200K  },
  { 100000,   ENDAT_TCLK_100K  },
};

#ifdef BOARD_EDIM_GROUP0_GPIOS
static const uint32_t g_edim_group0[] =
{
  BOARD_EDIM_GROUP0_GPIOS
};
#endif

#ifdef BOARD_EDIM_GROUP1_GPIOS
static const uint32_t g_edim_group1[] =
{
  BOARD_EDIM_GROUP1_GPIOS
};
#endif

static struct gd32_edim_s g_edim =
{
  .lock  = NXMUTEX_INITIALIZER,
  .proto = EDIM_NONE,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_edim_wait
 *
 * Description:
 *   Wait until one of the bits of mask is set in the register.  The
 *   exchanges last microseconds: poll first, then sleep one tick at a time.
 *
 ****************************************************************************/

static int gd32_edim_wait(uint32_t regaddr, uint32_t mask,
                          uint32_t timeout)
{
  clock_t start;
  clock_t ticks;
  int i;

  for (i = 0; i < EDIM_SPINS; i++)
    {
      if ((getreg32(regaddr) & mask) != 0)
        {
          return OK;
        }

      up_udelay(1);
    }

  start = clock_systime_ticks();
  ticks = MSEC2TICK(timeout) + 1;

  while ((getreg32(regaddr) & mask) == 0)
    {
      if (clock_systime_ticks() - start > ticks)
        {
          return (getreg32(regaddr) & mask) != 0 ? OK : -ETIMEDOUT;
        }

      nxsched_usleep(USEC_PER_TICK);
    }

  return OK;
}

/****************************************************************************
 * Name: gd32_edim_status
 ****************************************************************************/

static uint32_t gd32_edim_status(FAR struct gd32_edim_s *priv)
{
  switch (priv->proto)
    {
      case EDIM_PROTO_AFMT:
        return getreg32(GD32H7_AFMT_STAT);

      case EDIM_PROTO_TFMT:
        return getreg32(GD32H7_TFMT_STAT);

      case EDIM_PROTO_ENDAT:
        return getreg32(GD32H7_ENDAT_STAT);

      case EDIM_PROTO_BISS:
        return getreg32(GD32H7_BISS_STAT0);

      default:
        return 0;
    }
}

/****************************************************************************
 * Name: gd32_edim_trigger
 *
 * Description:
 *   Clear the flags and start one exchange of the A-format, T-format or
 *   EnDat by software, then wait for its end.
 *
 ****************************************************************************/

static int gd32_edim_trigger(FAR struct gd32_edim_s *priv,
                             uint32_t timeout)
{
  switch (priv->proto)
    {
      case EDIM_PROTO_AFMT:
        putreg32(AFMT_STAT_FLAGS, GD32H7_AFMT_STAT);
        putreg32(AFMT_SWT_SWTR, GD32H7_AFMT_SWT);
        return gd32_edim_wait(GD32H7_AFMT_STAT, AFMT_STAT_EOC, timeout);

      case EDIM_PROTO_TFMT:
        putreg32(TFMT_STAT_FLAGS, GD32H7_TFMT_STAT);
        putreg32(TFMT_SWT_SWTR, GD32H7_TFMT_SWT);
        return gd32_edim_wait(GD32H7_TFMT_STAT, TFMT_STAT_EOC, timeout);

      case EDIM_PROTO_ENDAT:
        putreg32(ENDAT_STAT_FLAGS, GD32H7_ENDAT_STAT);
        putreg32(ENDAT_SWT_SWTR, GD32H7_ENDAT_SWT);
        return gd32_edim_wait(GD32H7_ENDAT_STAT, ENDAT_STAT_NEXTRDYF,
                              timeout);

      default:
        return -EINVAL;
    }
}

/****************************************************************************
 * Name: gd32_biss_frame
 *
 * Description:
 *   Set the frame type of the BiSS-C master (CCFG2 FCTL and ADTEN), as
 *   edim_biss_send_frame() of the GD32 firmware library: the automatic
 *   frames end with the current frame (end of frame, then the flag falls
 *   when the next one starts).  0 stops the frames.
 *
 ****************************************************************************/

static int gd32_biss_frame(uint32_t frame, uint32_t timeout)
{
  uint32_t regval = getreg32(GD32H7_BISS_CCFG2);
  int ret = OK;
  int i;

  if ((regval & BISS_CCFG2_ADTEN) != 0)
    {
      regval &= ~BISS_CCFG2_ADTEN;
      if ((regval & BISS_CCFG2_FCTL_MASK) != 0)
        {
          /* Let the current frame end and the next one start */

          ret = gd32_edim_wait(GD32H7_BISS_STAT0, BISS_STAT0_EOFT,
                               timeout);
          for (i = 0; ret == OK && i < EDIM_SPINS; i++)
            {
              if ((getreg32(GD32H7_BISS_STAT0) & BISS_STAT0_EOFT) == 0)
                {
                  break;
                }

              up_udelay(1);
            }

          putreg32(regval, GD32H7_BISS_CCFG2);
          if (ret == OK)
            {
              ret = gd32_edim_wait(GD32H7_BISS_STAT0, BISS_STAT0_EOFT,
                                   timeout);
            }
        }
      else
        {
          putreg32(regval, GD32H7_BISS_CCFG2);
        }
    }

  regval &= ~(BISS_CCFG2_FCTL_MASK | BISS_CCFG2_ADTEN);
  putreg32(regval | frame, GD32H7_BISS_CCFG2);
  return ret;
}

/****************************************************************************
 * Name: gd32_biss_exchange
 *
 * Description:
 *   Send BiSS-C frames and wait for the done flag.  The control
 *   communication takes one bit of each frame, so it runs with automatic
 *   frames, stopped at its end.
 *
 ****************************************************************************/

static int gd32_biss_exchange(uint32_t frame, uint32_t done,
                              uint32_t timeout)
{
  int ret;

  putreg32(BISS_STAT0_DONE | BISS_STAT0_CDMTOF, GD32H7_BISS_STAT0);

  ret = gd32_biss_frame(frame, timeout);
  if (ret == OK)
    {
      ret = gd32_edim_wait(GD32H7_BISS_STAT0, done, timeout);
    }

  if ((frame & BISS_CCFG2_ADTEN) != 0)
    {
      gd32_biss_frame(0, timeout);
    }

  return ret;
}

/****************************************************************************
 * Name: gd32_edim_readdata
 *
 * Description:
 *   Copy the data registers of the protocol and its status to xfer.
 *
 ****************************************************************************/

static void gd32_edim_readdata(FAR struct gd32_edim_s *priv,
                               FAR struct edim_xfer_s *xfer)
{
  uint32_t n = 0;
  int i;
  int j;

  switch (priv->proto)
    {
      case EDIM_PROTO_AFMT:
        for (i = 0; i < priv->nslaves; i++)
          {
            for (j = 0; j < AFMT_NDATA; j++)
              {
                xfer->data[n++] = getreg32(GD32H7_AFMT_ENCRDATA(j, i));
              }
          }
        break;

      case EDIM_PROTO_TFMT:
        for (j = 0; j < TFMT_NDATA; j++)
          {
            xfer->data[n++] = getreg32(GD32H7_TFMT_RDATA(j));
          }
        break;

      case EDIM_PROTO_ENDAT:
        for (j = 0; j < ENDAT_NDATA; j++)
          {
            xfer->data[n++] = getreg32(GD32H7_ENDAT_RDATA(j));
          }
        break;

      case EDIM_PROTO_BISS:
        for (i = 0; i < priv->nslaves; i++)
          {
            xfer->data[n++] = getreg32(GD32H7_BISS_SDATA0(i));
            xfer->data[n++] = getreg32(GD32H7_BISS_SDATA1(i));
          }
        break;

      default:
        break;
    }

  xfer->ndata  = n;
  xfer->status = gd32_edim_status(priv);
}

/****************************************************************************
 * Name: gd32_edim_lookup
 ****************************************************************************/

static int gd32_edim_lookup(FAR const struct gd32_edim_baud_s *table,
                            int n, uint32_t rate, FAR uint32_t *regval)
{
  int i;

  for (i = 0; i < n; i++)
    {
      if (table[i].rate == rate)
        {
          *regval = table[i].regval;
          return OK;
        }
    }

  return -EINVAL;
}

/****************************************************************************
 * Name: gd32_edim_pins
 *
 * Description:
 *   Configure the pins of a group.
 *
 ****************************************************************************/

static int gd32_edim_pins(uint8_t group)
{
  FAR const uint32_t *pins = NULL;
  int npins = 0;
  int i;

#ifdef BOARD_EDIM_GROUP0_GPIOS
  if (group == 0)
    {
      pins  = g_edim_group0;
      npins = nitems(g_edim_group0);
    }
#endif

#ifdef BOARD_EDIM_GROUP1_GPIOS
  if (group == 1)
    {
      pins  = g_edim_group1;
      npins = nitems(g_edim_group1);
    }
#endif

  if (pins == NULL)
    {
      return -ENODEV;
    }

  for (i = 0; i < npins; i++)
    {
      gd32_gpio_config(pins[i]);
    }

  return OK;
}

/****************************************************************************
 * Name: gd32_edim_iosel
 *
 * Description:
 *   Connect a protocol (SYSCFG_CODER_IO_*) to a pin group.
 *
 ****************************************************************************/

static void gd32_edim_iosel(uint8_t group, uint32_t io)
{
  if (group == 0)
    {
      modifyreg32(GD32H7_SYSCFG_PMCFG, SYSCFG_PMCFG_IO_SEL_G0_MASK,
                  io << SYSCFG_PMCFG_IO_SEL_G0_SHIFT);
    }
  else
    {
      modifyreg32(GD32H7_SYSCFG_PMCFG1, SYSCFG_PMCFG1_IO_SEL_G1_MASK,
                  io << SYSCFG_PMCFG1_IO_SEL_G1_SHIFT);
    }
}

/****************************************************************************
 * Name: gd32_edim_stop
 ****************************************************************************/

static void gd32_edim_stop(FAR struct gd32_edim_s *priv)
{
  FAR const struct gd32_edim_proto_s *p;

  if (priv->proto >= EDIM_NPROTO)
    {
      return;
    }

  p = &g_edim_proto[priv->proto];

  gd32_edim_iosel(priv->group, SYSCFG_CODER_IO_NONE);
  modifyreg32(GD32H7_RCU_ADDAPB2RST, 0, p->rst);
  modifyreg32(GD32H7_RCU_ADDAPB2RST, p->rst, 0);
  modifyreg32(GD32H7_RCU_ADDAPB2EN, p->en, 0);
  priv->proto = EDIM_NONE;
}

/****************************************************************************
 * Name: gd32_edim_setup
 ****************************************************************************/

static int gd32_edim_setup(FAR struct gd32_edim_s *priv,
                           FAR struct edim_setup_s *setup)
{
  FAR const struct gd32_edim_proto_s *p;
  uint32_t clock = BOARD_PCLK1_FREQUENCY;
  uint32_t regval = 0;
  uint32_t crc = 0;
  uint32_t div;
  uint32_t pdt;
  int ret;
  int i;

  if (setup->proto >= EDIM_NPROTO || setup->group > 1)
    {
      return -EINVAL;
    }

  /* Check the parameters before anything changes */

  switch (setup->proto)
    {
      case EDIM_PROTO_AFMT:
        if (setup->nslaves < 1 || setup->nslaves > AFMT_NSLAVES)
          {
            return -EINVAL;
          }

        ret = gd32_edim_lookup(g_afmt_baud, nitems(g_afmt_baud),
                               setup->baud, &regval);
        break;

      case EDIM_PROTO_ENDAT:
        if (setup->datalen < 1 || setup->datalen > 63 ||
            setup->recovery > 7 || setup->filter > 7)
          {
            return -EINVAL;
          }

        ret = gd32_edim_lookup(g_endat_baud, nitems(g_endat_baud),
                               setup->baud, &regval);
        break;

      case EDIM_PROTO_BISS:
        if (setup->nslaves < 1 || setup->nslaves > BISS_NSLAVES ||
            setup->datalen < 1 || setup->datalen > 64 || setup->baud == 0)
          {
            return -EINVAL;
          }

        if ((setup->crcpoly & 0x8000) != 0)
          {
            crc = BISS_SPDTCFG_CRCMSEL |
                  BISS_SPDTCFG_CRCPOLY((setup->crcpoly & 0xff) >> 1);
          }
        else if (setup->crcpoly == 0 ||
                 (setup->crcpoly >= 3 && setup->crcpoly <= 8) ||
                 setup->crcpoly == 16)
          {
            crc = BISS_SPDTCFG_CRCPOLY(setup->crcpoly);
          }
        else
          {
            return -EINVAL;
          }

        ret = OK;
        break;

      default:
        ret = OK;
        break;
    }

  if (ret < 0)
    {
      return ret;
    }

  /* Stop the protocol in use, then clock and reset the new one */

  gd32_edim_stop(priv);

  p = &g_edim_proto[setup->proto];
  if (p->divshift != 0)
    {
      div = (BOARD_EDIM_FREQUENCY + p->maxclk - 1) / p->maxclk;
      div = MAX(div, 1);
      div = MIN(div, 16);
      clock = BOARD_EDIM_FREQUENCY / div;

      modifyreg32(GD32H7_RCU_CFG6, RCU_CFG6_ENCODERSEL_MASK |
                  (0xf << p->divshift),
                  BOARD_EDIM_CLKSEL | ((div - 1) << p->divshift));
    }

  modifyreg32(GD32H7_RCU_ADDAPB2EN, 0, p->en);
  modifyreg32(GD32H7_RCU_ADDAPB2RST, 0, p->rst);
  modifyreg32(GD32H7_RCU_ADDAPB2RST, p->rst, 0);

  switch (setup->proto)
    {
      case EDIM_PROTO_AFMT:
        putreg32(0, GD32H7_AFMT_TRGM);
        putreg32(regval | AFMT_CFG_T2FAC(setup->t2), GD32H7_AFMT_CFG);
        break;

      case EDIM_PROTO_TFMT:
        putreg32(0, GD32H7_TFMT_CFG);
        break;

      case EDIM_PROTO_ENDAT:
        putreg32(regval | ENDAT_CFG0_DATALEN(setup->datalen),
                 GD32H7_ENDAT_CFG0);
        putreg32(ENDAT_CFG1_RCVTIME(setup->recovery) |
                 ENDAT_CFG1_FLT(setup->filter), GD32H7_ENDAT_CFG1);
        break;

      case EDIM_PROTO_BISS:

        /* MA clock: APB1 / (prescaler + 1), rounded */

        div = (BOARD_PCLK1_FREQUENCY + setup->baud / 2) / setup->baud;
        div = div > 0 ? div - 1 : 0;
        div = MAX(div, 7);
        div = MIN(div, 32767);
        clock = BOARD_PCLK1_FREQUENCY;

        putreg32(BISS_CCFG2_MAFRE(div), GD32H7_BISS_CCFG2);

        pdt = ((uint32_t)setup->crcinit << BISS_SPDTCFG_CRCIVAL_SHIFT) |
              crc | (setup->datalen - 1) | BISS_SPDTCFG_PDTEN;
        for (i = 0; i < BISS_NSLAVES; i++)
          {
            putreg32(i < setup->nslaves ? pdt : 0, GD32H7_BISS_SPDTCFG(i));
          }
        break;

      default:
        break;
    }

  ret = gd32_edim_pins(setup->group);
  if (ret < 0)
    {
      modifyreg32(GD32H7_RCU_ADDAPB2EN, p->en, 0);
      return ret;
    }

  /* The values of SYSCFG_CODER_IO_* are those of EDIM_PROTO_* */

  gd32_edim_iosel(setup->group, setup->proto);

  priv->proto   = setup->proto;
  priv->group   = setup->group;
  priv->nslaves = setup->proto == EDIM_PROTO_AFMT ||
                  setup->proto == EDIM_PROTO_BISS ? setup->nslaves : 1;
  setup->clock  = clock;
  return OK;
}

/****************************************************************************
 * Name: gd32_edim_position
 ****************************************************************************/

static int gd32_edim_position(FAR struct gd32_edim_s *priv,
                              FAR struct edim_xfer_s *xfer,
                              uint32_t timeout)
{
  switch (priv->proto)
    {
      case EDIM_PROTO_AFMT:
        if (xfer->slave == EDIM_SLAVE_ALL)
          {
            putreg32(AFMT_CC_BRDABS40, GD32H7_AFMT_CMD);
          }
        else if (xfer->slave < AFMT_NSLAVES)
          {
            putreg32(AFMT_CC_INDABS40 | xfer->slave, GD32H7_AFMT_CMD);
          }
        else
          {
            return -EINVAL;
          }

        return gd32_edim_trigger(priv, timeout);

      case EDIM_PROTO_TFMT:
        putreg32(TFMT_CC_RDALL, GD32H7_TFMT_DATAID);
        return gd32_edim_trigger(priv, timeout);

      case EDIM_PROTO_ENDAT:
        putreg32((uint32_t)ENDAT_MODE_GET_POS << ENDAT_CMD_MODE_SHIFT,
                 GD32H7_ENDAT_CMD);
        return gd32_edim_trigger(priv, timeout);

      case EDIM_PROTO_BISS:
        return gd32_biss_exchange(BISS_FCTL_DATA_CDM0, BISS_STAT0_EODT,
                                  timeout);

      default:
        return -ENXIO;
    }
}

/****************************************************************************
 * Name: gd32_biss_regaccess
 ****************************************************************************/

static int gd32_biss_regaccess(FAR struct edim_xfer_s *xfer,
                               uint32_t timeout)
{
  int nwords;
  int ret;
  int i;

  if (xfer->size < 1 || xfer->size > 64 || xfer->slave >= BISS_NSLAVES ||
      xfer->addr > 0x7f)
    {
      return -EINVAL;
    }

  nwords = (xfer->size + 3) / 4;

  putreg32((xfer->write ? BISS_CCFG0_REGWRSEL : 0) |
           (xfer->addr << BISS_CCFG0_REGADDR_SHIFT) |
           ((uint32_t)(xfer->size - 1) << BISS_CCFG0_REGNUM_SHIFT),
           GD32H7_BISS_CCFG0);
  modifyreg32(GD32H7_BISS_CCFG1, BISS_CCFG1_CTS | BISS_CCFG1_CMD_MASK,
              BISS_CCFG1_CTS | BISS_CCFG1_SLAVEID(xfer->slave));

  if (xfer->write)
    {
      for (i = 0; i < BISS_NCCDATA; i++)
        {
          putreg32(i < nwords ? xfer->data[i] : 0, GD32H7_BISS_CCDATA(i));
        }
    }

  ret = gd32_biss_exchange(BISS_CCFG2_ADTEN | BISS_FCTL_CTRL,
                           BISS_STAT0_EOCC, timeout);

  xfer->ndata = 0;
  if (ret == OK && !xfer->write)
    {
      for (i = 0; i < nwords; i++)
        {
          xfer->data[i] = getreg32(GD32H7_BISS_CCDATA(i));
        }

      xfer->ndata = nwords;
    }

  xfer->status = getreg32(GD32H7_BISS_STAT0);
  return ret;
}

/****************************************************************************
 * Name: gd32_edim_regaccess
 ****************************************************************************/

static int gd32_edim_regaccess(FAR struct gd32_edim_s *priv,
                               FAR struct edim_xfer_s *xfer,
                               uint32_t timeout)
{
  int ret;

  switch (priv->proto)
    {
      case EDIM_PROTO_AFMT:
        if (xfer->slave >= AFMT_NSLAVES || xfer->addr > 0xff)
          {
            return -EINVAL;
          }

        putreg32((xfer->write ? AFMT_CC_MEMWR : AFMT_CC_MEMRD) |
                 xfer->slave, GD32H7_AFMT_CMD);
        putreg32((xfer->addr << AFMT_EEPROM_ADDR_SHIFT) |
                 (xfer->write ? (xfer->data[0] & AFMT_EEPROM_DATA_MASK) :
                                0), GD32H7_AFMT_EEPROM);
        return gd32_edim_trigger(priv, timeout);

      case EDIM_PROTO_TFMT:
        if (xfer->addr > 0x7f)
          {
            return -EINVAL;
          }

        putreg32(xfer->write ? TFMT_CC_WRROM : TFMT_CC_RDROM,
                 GD32H7_TFMT_DATAID);
        putreg32((xfer->addr << TFMT_EEPROM_ADDR_SHIFT) |
                 (xfer->write ? (xfer->data[0] & TFMT_EEPROM_DATA_MASK) :
                                0), GD32H7_TFMT_EEPROM);
        return gd32_edim_trigger(priv, timeout);

      case EDIM_PROTO_ENDAT:
        if (xfer->addr > 0xff || xfer->data[0] > 0xff)
          {
            return -EINVAL;
          }

        /* Select the memory area, then send or receive the parameter */

        putreg32(((uint32_t)ENDAT_MODE_SELECT_MEM_AREA <<
                  ENDAT_CMD_MODE_SHIFT) |
                 (xfer->addr << ENDAT_CMD_MEMADDR_SHIFT), GD32H7_ENDAT_CMD);
        ret = gd32_edim_trigger(priv, timeout);
        if (ret < 0)
          {
            return ret;
          }

        putreg32(((uint32_t)(xfer->write ? ENDAT_MODE_RECEIVE_PARA :
                                           ENDAT_MODE_SEND_PARA) <<
                  ENDAT_CMD_MODE_SHIFT) |
                 (xfer->data[0] << ENDAT_CMD_MEMADDR_SHIFT) |
                 (xfer->write ? (xfer->data[1] & ENDAT_CMD_CDATA_MASK) : 0),
                 GD32H7_ENDAT_CMD);
        return gd32_edim_trigger(priv, timeout);

      default:
        return -ENXIO;
    }
}

/****************************************************************************
 * Name: gd32_edim_control
 ****************************************************************************/

static int gd32_edim_control(FAR struct gd32_edim_s *priv,
                             FAR struct edim_xfer_s *xfer,
                             uint32_t timeout)
{
  static const uint32_t afmt_cc[] =
  {
    AFMT_CC_INDSTACLR, AFMT_CC_ABSRST, AFMT_CC_MUTCLR
  };

  static const uint32_t tfmt_cc[] =
  {
    TFMT_CC_RSTERR, TFMT_CC_RSTPOS, TFMT_CC_RSTTURNSERR
  };

  static const uint32_t biss_cmd[] =
  {
    BISS_CCFG1_CMDVAL(0) | BISS_CCFG1_CMD_IDACHK,
    BISS_CCFG1_CMDVAL(1) | BISS_CCFG1_CMD_IDACHK,
    BISS_CCFG1_CMDVAL(0),
    BISS_CCFG1_CMDVAL(1)
  };

  int ret = OK;
  int i;

  switch (priv->proto)
    {
      case EDIM_PROTO_AFMT:
        if (xfer->slave >= AFMT_NSLAVES ||
            xfer->op > EDIM_CTRL_SET_ADDRESS)
          {
            return -EINVAL;
          }

        if (xfer->op == EDIM_CTRL_SET_ADDRESS)
          {
            putreg32(AFMT_CC_ADDSETII | xfer->slave, GD32H7_AFMT_CMD);
            return gd32_edim_trigger(priv, timeout);
          }

        for (i = 0; i < EDIM_AFMT_RESET_CNT && ret == OK; i++)
          {
            putreg32(afmt_cc[xfer->op] | xfer->slave, GD32H7_AFMT_CMD);
            ret = gd32_edim_trigger(priv, timeout);
          }

        return ret;

      case EDIM_PROTO_TFMT:
        if (xfer->op > EDIM_CTRL_RESET_TURNS)
          {
            return -EINVAL;
          }

        for (i = 0; i < EDIM_TFMT_RESET_CNT && ret == OK; i++)
          {
            putreg32(tfmt_cc[xfer->op], GD32H7_TFMT_DATAID);
            ret = gd32_edim_trigger(priv, timeout);
          }

        return ret;

      case EDIM_PROTO_ENDAT:
        if (xfer->op != EDIM_CTRL_RESET_STATUS)
          {
            return -EINVAL;
          }

        putreg32((uint32_t)ENDAT_MODE_RECEIVE_RESET << ENDAT_CMD_MODE_SHIFT,
                 GD32H7_ENDAT_CMD);
        return gd32_edim_trigger(priv, timeout);

      case EDIM_PROTO_BISS:
        if (xfer->op < EDIM_CTRL_BISS_PD_ACTIVE ||
            xfer->op > EDIM_CTRL_BISS_ALL_CC_ACT)
          {
            return -EINVAL;
          }

        modifyreg32(GD32H7_BISS_CCFG1, BISS_CCFG1_CTS | BISS_CCFG1_CMD_MASK,
                    biss_cmd[xfer->op - EDIM_CTRL_BISS_PD_ACTIVE]);
        putreg32(xfer->slave, GD32H7_BISS_CCDATA(0));
        return gd32_biss_exchange(BISS_CCFG2_ADTEN | BISS_FCTL_CTRL,
                                  BISS_STAT0_EOCC, timeout);

      default:
        return -ENXIO;
    }
}

/****************************************************************************
 * Name: gd32_edim_raw
 ****************************************************************************/

static int gd32_edim_raw(FAR struct gd32_edim_s *priv,
                         FAR struct edim_xfer_s *xfer, uint32_t timeout)
{
  uint32_t cc;

  switch (priv->proto)
    {
      case EDIM_PROTO_AFMT:
        cc = xfer->cmd & (AFMT_CMD_CC_MASK | AFMT_CMD_MEA_MASK);
        putreg32(cc, GD32H7_AFMT_CMD);
        if (xfer->arg != 0)
          {
            cc &= AFMT_CMD_CC_MASK;
            if (cc == AFMT_CC_MEMRD || cc == AFMT_CC_MEMWR)
              {
                putreg32(xfer->arg, GD32H7_AFMT_EEPROM);
              }
            else
              {
                putreg32(xfer->arg & AFMT_IDCODE_MASK, GD32H7_AFMT_IDCODE);
              }
          }

        return gd32_edim_trigger(priv, timeout);

      case EDIM_PROTO_TFMT:
        cc = xfer->cmd & TFMT_DATAID_CC_MASK;
        putreg32(cc, GD32H7_TFMT_DATAID);
        if (cc == TFMT_CC_RDROM || cc == TFMT_CC_WRROM)
          {
            putreg32(xfer->arg, GD32H7_TFMT_EEPROM);
          }

        return gd32_edim_trigger(priv, timeout);

      case EDIM_PROTO_ENDAT:
        putreg32(xfer->cmd, GD32H7_ENDAT_CMD);
        return gd32_edim_trigger(priv, timeout);

      case EDIM_PROTO_BISS:
        switch (xfer->cmd)
          {
            case EDIM_BISS_DATA_CDM1:
            case EDIM_BISS_DATA_CDM0:
            case EDIM_BISS_DATA_CDSINV:
              return gd32_biss_exchange(BISS_CCFG2_FCTL(xfer->cmd),
                                        BISS_STAT0_EODT, timeout);

            case EDIM_BISS_CTRL:
            case EDIM_BISS_CTRL_REDUCED:
              return gd32_biss_exchange(BISS_CCFG2_FCTL(xfer->cmd),
                                        BISS_STAT0_EOFT, timeout);

            default:
              return -EINVAL;
          }

      default:
        return -ENXIO;
    }
}

/****************************************************************************
 * Name: gd32_edim_open
 ****************************************************************************/

static int gd32_edim_open(FAR struct file *filep)
{
  FAR struct gd32_edim_s *priv = filep->f_inode->i_private;
  int ret;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  if (priv->crefs == UINT8_MAX)
    {
      ret = -EMFILE;
    }
  else
    {
      priv->crefs++;
    }

  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Name: gd32_edim_close
 ****************************************************************************/

static int gd32_edim_close(FAR struct file *filep)
{
  FAR struct gd32_edim_s *priv = filep->f_inode->i_private;
  int ret;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  if (priv->crefs > 0 && --priv->crefs == 0)
    {
      gd32_edim_stop(priv);
    }

  nxmutex_unlock(&priv->lock);
  return OK;
}

/****************************************************************************
 * Name: gd32_edim_ioctl
 ****************************************************************************/

static int gd32_edim_ioctl(FAR struct file *filep, int cmd,
                           unsigned long arg)
{
  FAR struct gd32_edim_s *priv = filep->f_inode->i_private;
  FAR struct edim_xfer_s *xfer = (FAR struct edim_xfer_s *)(uintptr_t)arg;
  uint32_t timeout;
  int ret;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  switch (cmd)
    {
      case EDIMIOC_SETUP:
        if (arg == 0)
          {
            ret = -EINVAL;
            break;
          }

        ret = gd32_edim_setup(priv, (FAR struct edim_setup_s *)
                                    (uintptr_t)arg);
        break;

      case EDIMIOC_POSITION:
      case EDIMIOC_REGACCESS:
      case EDIMIOC_CONTROL:
      case EDIMIOC_RAW:
        if (xfer == NULL)
          {
            ret = -EINVAL;
            break;
          }

        if (priv->proto >= EDIM_NPROTO)
          {
            ret = -ENXIO;
            break;
          }

        timeout = xfer->timeout != 0 ? xfer->timeout :
                                       CONFIG_GD32H7_EDIM_TIMEOUT;

        if (cmd == EDIMIOC_REGACCESS && priv->proto == EDIM_PROTO_BISS)
          {
            ret = gd32_biss_regaccess(xfer, timeout);
            break;
          }

        if (cmd == EDIMIOC_POSITION)
          {
            ret = gd32_edim_position(priv, xfer, timeout);
          }
        else if (cmd == EDIMIOC_REGACCESS)
          {
            ret = gd32_edim_regaccess(priv, xfer, timeout);
          }
        else if (cmd == EDIMIOC_CONTROL)
          {
            ret = gd32_edim_control(priv, xfer, timeout);
          }
        else
          {
            ret = gd32_edim_raw(priv, xfer, timeout);
          }

        gd32_edim_readdata(priv, xfer);
        break;

      case EDIMIOC_GETSTATUS:
        if (arg == 0)
          {
            ret = -EINVAL;
            break;
          }

        *(FAR uint32_t *)(uintptr_t)arg = gd32_edim_status(priv);
        break;

      case EDIMIOC_STOP:
        gd32_edim_stop(priv);
        break;

      default:
        ret = -ENOTTY;
        break;
    }

  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_edim_register
 *
 * Description:
 *   Register the EDIM character driver.
 *
 ****************************************************************************/

int gd32_edim_register(FAR const char *path)
{
  return register_driver(path, &g_edim_fops, 0666, &g_edim);
}
