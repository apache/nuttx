/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_rdcm.c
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

#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/fs/fs.h>
#include <nuttx/mutex.h>
#include <nuttx/sched.h>
#include <arch/board/board.h>
#include <arch/chip/rdcm.h>

#include "arm_internal.h"
#include "hardware/gd32h7_pinmap.h"
#include "hardware/gd32h7_rcu.h"
#include "hardware/gd32h7_rdcm.h"
#include "hardware/gd32h7_trigsel.h"
#include "gd32h7_gpio.h"
#include "gd32h7_rdcm.h"
#include "gd32h7_trigsel.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The board.h file may provide BOARD_RDCM_GPIOS, a comma separated list of
 * the GPIO_RDCM_* pins in use (PWM_P, PWM_N, ISIGN, QSIGN).  The ADC and
 * DAC pins belong to those drivers.
 */

/* Polls with a busy wait before the thread sleeps */

#define RDCM_SPINS            200

/* Largest values of the fields */

#define RDCM_MAX14            0x3fff
#define RDCM_MAX13            0x1fff
#define RDCM_MAX9             0x1ff

/* Signed 15-bit fields */

#define RDCM_S15_OK(v)        ((v) >= -16384 && (v) <= 16383)

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gd32_rdcm_s
{
  mutex_t  lock;
  uint8_t  crefs;    /* Number of opens */
};

/* Registers and bits of one threshold match */

struct gd32_rdcm_match_s
{
  uint32_t thaddr;   /* Threshold register */
  uint32_t enable;   /* CTL enable bit */
  uint8_t  msshift;  /* CS mode field */
  uint8_t  cntshift; /* THCNT field, 0xff if none */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int gd32_rdcm_open(FAR struct file *filep);
static int gd32_rdcm_close(FAR struct file *filep);
static int gd32_rdcm_ioctl(FAR struct file *filep, int cmd,
                           unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct file_operations g_rdcm_fops =
{
  .open  = gd32_rdcm_open,
  .close = gd32_rdcm_close,
  .ioctl = gd32_rdcm_ioctl,
};

#ifdef BOARD_RDCM_GPIOS
static const uint32_t g_rdcm_pins[] =
{
  BOARD_RDCM_GPIOS
};
#endif

/* In the order of struct rdcm_fault_s */

static const struct gd32_rdcm_match_s g_rdcm_match[4] =
{
  {
    GD32H7_RDCM_ETHCFG0, RDCM_CTL_IETHMEN, RDCM_CS_IETHMS_SHIFT, 0xff
  },
  {
    GD32H7_RDCM_ETHCFG1, RDCM_CTL_QETHMEN, RDCM_CS_QETHMS_SHIFT, 0xff
  },
  {
    GD32H7_RDCM_MTHCFG, RDCM_CTL_MTHMEN, RDCM_CS_MTHMS_SHIFT,
    RDCM_THCNT_MTHCNT_SHIFT
  },
  {
    GD32H7_RDCM_TRKERRTHCFG, RDCM_CTL_TRKERRTHMEN,
    RDCM_CS_TRKERRTHMS_SHIFT, RDCM_THCNT_TRKERRTHCNT_SHIFT
  },
};

static struct gd32_rdcm_s g_rdcm =
{
  .lock = NXMUTEX_INITIALIZER,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_rdcm_cs
 *
 * Description:
 *   Modify the CS register.  Its flags are cleared by writing zero: they
 *   are written as one except those of clrflags, so that a flag set
 *   between the read and the write is not lost.
 *
 ****************************************************************************/

static void gd32_rdcm_cs(uint32_t clrbits, uint32_t setbits,
                         uint32_t clrflags)
{
  irqstate_t flags;
  uint32_t regval;

  flags = enter_critical_section();
  regval  = getreg32(GD32H7_RDCM_CS) & ~clrbits;
  regval |= setbits | RDCM_CS_FLAG_MASK;
  regval &= ~(clrflags & RDCM_CS_FLAG_MASK);
  putreg32(regval, GD32H7_RDCM_CS);
  leave_critical_section(flags);
}

/****************************************************************************
 * Name: gd32_rdcm_route
 *
 * Description:
 *   Route a TRIGSEL source to one of the RDCM triggers; 0 keeps the
 *   current routing.
 *
 ****************************************************************************/

static int gd32_rdcm_route(uint8_t target, uint8_t source)
{
  return source != 0 ? gd32_trigsel_connect(target, source) : OK;
}

/****************************************************************************
 * Name: gd32_rdcm_setexc
 *
 * Description:
 *   Configure the exciter and its PWM in the order of the GD32 firmware
 *   library: disable, write the fields, enable.
 *
 ****************************************************************************/

static int gd32_rdcm_setexc(FAR const struct rdcm_exc_s *exc)
{
  int ret;

  if (exc->freq > RDCM_MAX14 || exc->phase > RDCM_MAX14 ||
      exc->amp > RDCM_MAX13 || exc->ncodiv > RDCM_MAX14 ||
      exc->ncoedge > RDCM_EDGE_BOTH || exc->pwmgain > RDCM_MAX14 ||
      exc->pwmoffset > RDCM_MAX14)
    {
      return -EINVAL;
    }

  ret = gd32_rdcm_route(TRIGSEL_OUTPUT_RDCM_NCO, exc->ncotrig);
  if (ret < 0)
    {
      return ret;
    }

  modifyreg32(GD32H7_RDCM_CTL, RDCM_CTL_EXCEN, 0);

  putreg32((uint32_t)exc->freq << RDCM_EXCFG0_FEXC_SHIFT |
           (uint32_t)exc->phase << RDCM_EXCFG0_PEXC_SHIFT,
           GD32H7_RDCM_EXCFG0);
  putreg32((uint32_t)exc->amp << RDCM_EXCFG1_AEXC_SHIFT |
           (uint32_t)exc->ncodiv << RDCM_EXCFG1_NCODIV_SHIFT,
           GD32H7_RDCM_EXCFG1);
  modifyreg32(GD32H7_RDCM_CTL, RDCM_CTL_NCOETM_MASK,
              (uint32_t)exc->ncoedge << RDCM_CTL_NCOETM_SHIFT);

  modifyreg32(GD32H7_RDCM_PWMCFG, RDCM_PWMCFG_PWMEN, 0);
  putreg32((uint32_t)exc->pwmgain << RDCM_PWMCFG_PWMGAIN_SHIFT |
           (uint32_t)exc->pwmoffset << RDCM_PWMCFG_PWMOFFSET_SHIFT |
           ((exc->flags & RDCM_EXC_PWMBITREV) != 0 ?
            RDCM_PWMCFG_BREVM : 0), GD32H7_RDCM_PWMCFG);

  if ((exc->flags & RDCM_EXC_PWM) != 0)
    {
      modifyreg32(GD32H7_RDCM_PWMCFG, 0, RDCM_PWMCFG_PWMEN);
    }

  if ((exc->flags & RDCM_EXC_ENABLE) != 0)
    {
      modifyreg32(GD32H7_RDCM_CTL, 0, RDCM_CTL_EXCEN);
    }

  return OK;
}

/****************************************************************************
 * Name: gd32_rdcm_setinput
 ****************************************************************************/

static int gd32_rdcm_setinput(FAR const struct rdcm_input_s *in)
{
  uint32_t regval;
  int ret;

  if (in->calsel > RDCM_CAL_EXTERNAL || in->caledge > RDCM_EDGE_BOTH ||
      in->gate > RDCM_GATE_LOW || in->tsedge > RDCM_EDGE_BOTH ||
      in->tsclkdiv > 3)
    {
      return -EINVAL;
    }

  ret = gd32_rdcm_route(TRIGSEL_OUTPUT_RDCM_MAINCAL, in->caltrig);
  if (ret >= 0)
    {
      ret = gd32_rdcm_route(TRIGSEL_OUTPUT_RDCM_TS, in->tstrig);
    }

  if (ret < 0)
    {
      return ret;
    }

  gd32_rdcm_cs(RDCM_CS_CALSEL_MASK | RDCM_CS_GATEVSEL_MASK,
               (uint32_t)in->calsel << RDCM_CS_CALSEL_SHIFT |
               (uint32_t)in->gate << RDCM_CS_GATEVSEL_SHIFT, 0);

  regval = (uint32_t)in->caledge << RDCM_CTL_CALETM_SHIFT |
           (uint32_t)in->tsedge << RDCM_CTL_TSCAPETM_SHIFT;
  if ((in->flags & RDCM_INPUT_TIMESTAMP) != 0)
    {
      regval |= RDCM_CTL_TSCAPEN;
    }

  modifyreg32(GD32H7_RDCM_CTL, RDCM_CTL_CALETM_MASK |
              RDCM_CTL_TSCAPETM_MASK | RDCM_CTL_TSCAPEN, regval);

  modifyreg32(GD32H7_RDCM_TSCTL, RDCM_TSCTL_TSCLK_MASK,
              (uint32_t)in->tsclkdiv << RDCM_TSCTL_TSCLK_SHIFT);

  regval = 0;
  if ((in->flags & RDCM_INPUT_SIMULATION) != 0)
    {
      regval |= RDCM_DISWSEL_DISEL;
    }

  if ((in->flags & RDCM_INPUT_ISIGN_PIN) != 0)
    {
      regval |= RDCM_DISWSEL_ISIGNSEL;
    }

  if ((in->flags & RDCM_INPUT_QSIGN_PIN) != 0)
    {
      regval |= RDCM_DISWSEL_QSIGNSEL;
    }

  putreg32(regval, GD32H7_RDCM_DISWSEL);
  return OK;
}

/****************************************************************************
 * Name: gd32_rdcm_setchan
 *
 * Description:
 *   Configure one channel in the order of the GD32 firmware library: stop
 *   the mixer, the demodulator and the filters, write the fields, then
 *   enable what was asked.
 *
 ****************************************************************************/

static int gd32_rdcm_setchan(FAR const struct rdcm_chan_s *ch)
{
  uint32_t shift;
  uint32_t regval;
  bool q;

  if (ch->chan > RDCM_CHAN_Q || ch->hfmode > 7 ||
      ch->zcmode > RDCM_EDGE_BOTH || !RDCM_S15_OK(ch->offset) ||
      ch->freq > RDCM_MAX14 || ch->phase > RDCM_MAX14 ||
      ch->zcth > RDCM_MAX14 || ch->zcvar > RDCM_MAX14 ||
      ch->average > 15 || ch->cicshift > 63 || ch->cicgain > RDCM_MAX13 ||
      ch->cicdec > RDCM_MAX9 || ch->cicstart > RDCM_MAX9)
    {
      return -EINVAL;
    }

  q     = ch->chan == RDCM_CHAN_Q;
  shift = RDCM_CHAN_SHIFT(q);

  modifyreg32(GD32H7_RDCM_CTL, (RDCM_CTL_IRFMEN | RDCM_CTL_IDEMEN) << shift,
              0);
  modifyreg32(GD32H7_RDCM_DEMCFG, RDCM_DEMCFG_MASK << shift,
              ((ch->flags & RDCM_CHAN_FIR1DEC1) != 0 ?
               RDCM_DEMCFG_FIR1DEC : 0) << shift);

  modifyreg32(GD32H7_RDCM_CTL,
              q ? RDCM_CTL_QZCDMS_MASK : RDCM_CTL_IZCDMS_MASK,
              (uint32_t)ch->zcmode << (q ? RDCM_CTL_QZCDMS_SHIFT :
                                           RDCM_CTL_IZCDMS_SHIFT));

  putreg32(((uint32_t)ch->offset & RDCM_HFCFG_OFFSET_MASK) |
           (uint32_t)ch->hfmode << RDCM_HFCFG_HFM_SHIFT,
           q ? GD32H7_RDCM_HFCFG1 : GD32H7_RDCM_HFCFG0);
  putreg32((uint32_t)ch->phase << RDCM_RFMCFG_PHASE_SHIFT |
           (uint32_t)ch->freq << RDCM_RFMCFG_FRE_SHIFT,
           q ? GD32H7_RDCM_RFMCFG1 : GD32H7_RDCM_RFMCFG0);

  modifyreg32(GD32H7_RDCM_ZTCFG0, RDCM_ZTCFG0_ZCTH_MASK << shift,
              (uint32_t)ch->zcth << shift);
  modifyreg32(GD32H7_RDCM_ZTCFG1, RDCM_ZTCFG1_ZTVAR_MASK << shift,
              (uint32_t)ch->zcvar << shift);
  modifyreg32(GD32H7_RDCM_MCACFG, RDCM_MCACFG_AVEM_MASK << shift,
              (uint32_t)ch->average << shift);

  putreg32((uint32_t)ch->cicdec << RDCM_CICCFG_CICDFAC_SHIFT |
           (uint32_t)ch->cicstart << RDCM_CICCFG_CICSVAL_SHIFT,
           q ? GD32H7_RDCM_CICCFG1 : GD32H7_RDCM_CICCFG0);
  putreg32((uint32_t)ch->cicgain << RDCM_CSGCFG_GAIN_SHIFT |
           (uint32_t)ch->cicshift << RDCM_CSGCFG_CICSHIFT_SHIFT,
           q ? GD32H7_RDCM_CSGCFG1 : GD32H7_RDCM_CSGCFG0);

  regval = 0;
  if ((ch->flags & RDCM_CHAN_FIR0) != 0)
    {
      regval |= RDCM_DEMCFG_FIR0EN;
    }

  if ((ch->flags & RDCM_CHAN_FIR1) != 0)
    {
      regval |= RDCM_DEMCFG_FIR1EN;
    }

  if ((ch->flags & RDCM_CHAN_CIC3) != 0)
    {
      regval |= RDCM_DEMCFG_CIC3EN;
    }

  modifyreg32(GD32H7_RDCM_DEMCFG, 0, regval << shift);

  regval = 0;
  if ((ch->flags & RDCM_CHAN_DEMOD) != 0)
    {
      regval |= RDCM_CTL_IDEMEN;
    }

  if ((ch->flags & RDCM_CHAN_MIXER) != 0)
    {
      regval |= RDCM_CTL_IRFMEN;
    }

  modifyreg32(GD32H7_RDCM_CTL, 0, regval << shift);
  return OK;
}

/****************************************************************************
 * Name: gd32_rdcm_settrack
 ****************************************************************************/

static int gd32_rdcm_settrack(FAR const struct rdcm_track_s *trk)
{
  if (trk->vintgain > 31 || trk->pintgain > 31 || trk->smooth > 15 ||
      trk->gain > RDCM_TRKGAINCFG_MASK || trk->pole > 0x7fff ||
      trk->zero > 0x7fff)
    {
      return -EINVAL;
    }

  modifyreg32(GD32H7_RDCM_CTL, RDCM_CTL_TRKEN, 0);

  putreg32((uint32_t)trk->npmx << RDCM_NPMCFG_XFAC_SHIFT |
           (uint32_t)trk->npmy << RDCM_NPMCFG_YFAC_SHIFT,
           GD32H7_RDCM_NPMCFG);
  putreg32(trk->gain, GD32H7_RDCM_TRKGAINCFG);
  putreg32((uint32_t)trk->vintgain << RDCM_TRKINTCFG_VINTGAIN_SHIFT |
           (uint32_t)trk->pintgain << RDCM_TRKINTCFG_PINTGAIN_SHIFT,
           GD32H7_RDCM_TRKINTCFG);
  putreg32((uint32_t)trk->pole << RDCM_TRKCMPCFG_POLE_SHIFT |
           (uint32_t)trk->zero << RDCM_TRKCMPCFG_ZERO_SHIFT,
           GD32H7_RDCM_TRKCMPCFG);
  putreg32(trk->smooth, GD32H7_RDCM_VSFCFG);

  if (trk->enable)
    {
      modifyreg32(GD32H7_RDCM_CTL, 0, RDCM_CTL_TRKEN);
    }

  return OK;
}

/****************************************************************************
 * Name: gd32_rdcm_setfault
 ****************************************************************************/

static int gd32_rdcm_setfault(FAR const struct rdcm_fault_s *fault)
{
  FAR const struct rdcm_match_s *m[4];
  FAR const struct gd32_rdcm_match_s *hw;
  uint32_t mask;
  int i;

  m[0] = &fault->ienv;
  m[1] = &fault->qenv;
  m[2] = &fault->monitor;
  m[3] = &fault->trkerr;

  for (i = 0; i < 4; i++)
    {
      if (m[i]->mode > RDCM_MATCH_BELOW || !RDCM_S15_OK(m[i]->lower) ||
          !RDCM_S15_OK(m[i]->upper) || m[i]->count > RDCM_MAX14)
        {
          return -EINVAL;
        }
    }

  for (i = 0; i < 4; i++)
    {
      hw = &g_rdcm_match[i];

      modifyreg32(GD32H7_RDCM_CTL, hw->enable, 0);

      putreg32(((uint32_t)m[i]->lower << RDCM_TH_LOWER_SHIFT &
                RDCM_TH_LOWER_MASK) |
               ((uint32_t)m[i]->upper << RDCM_TH_UPPER_SHIFT &
                RDCM_TH_UPPER_MASK), hw->thaddr);

      if (hw->cntshift != 0xff)
        {
          mask = RDCM_MAX14 << hw->cntshift;
          modifyreg32(GD32H7_RDCM_THCNT, mask,
                      (uint32_t)m[i]->count << hw->cntshift);
        }

      if (m[i]->mode != RDCM_MATCH_OFF)
        {
          gd32_rdcm_cs(3 << hw->msshift,
                       (uint32_t)(m[i]->mode - 1) << hw->msshift, 0);
          modifyreg32(GD32H7_RDCM_CTL, 0, hw->enable);
        }
    }

  return OK;
}

/****************************************************************************
 * Name: gd32_rdcm_read
 ****************************************************************************/

static void gd32_rdcm_read(FAR struct rdcm_data_s *data)
{
  uint32_t regval;

  data->status   = getreg32(GD32H7_RDCM_CS) & RDCM_CS_FLAG_MASK;
  data->angle    = (int16_t)getreg32(GD32H7_RDCM_POSDATA);
  data->velocity = (int16_t)getreg32(GD32H7_RDCM_VELDATA);

  regval            = getreg32(GD32H7_RDCM_TRKDATA);
  data->trkvel      = RDCM_DATA_LO(regval);
  data->trkangle    = RDCM_DATA_HI(regval);

  regval            = getreg32(GD32H7_RDCM_MONDATA);
  data->trkerr      = RDCM_DATA_LO(regval);
  data->monitor     = RDCM_DATA_HI(regval);

  regval            = getreg32(GD32H7_RDCM_HFDATA);
  data->hf[0]       = RDCM_DATA_LO(regval);
  data->hf[1]       = RDCM_DATA_HI(regval);

  regval            = getreg32(GD32H7_RDCM_RFMDATA);
  data->rfm[0]      = RDCM_DATA_LO(regval);
  data->rfm[1]      = RDCM_DATA_HI(regval);

  regval            = getreg32(GD32H7_RDCM_DEMDATA);
  data->dem[0]      = RDCM_DATA_LO(regval);
  data->dem[1]      = RDCM_DATA_HI(regval);

  data->timestamp   = getreg32(GD32H7_RDCM_TSDATA) & RDCM_TSDATA_TSVAL_MASK;
}

/****************************************************************************
 * Name: gd32_rdcm_wait
 *
 * Description:
 *   Wait until one of the flags of mask is set: poll first, then sleep one
 *   tick at a time.
 *
 ****************************************************************************/

static int gd32_rdcm_wait(FAR struct rdcm_wait_s *wait)
{
  uint32_t mask = wait->mask & RDCM_CS_FLAG_MASK;
  uint32_t timeout;
  clock_t start;
  clock_t ticks;
  int ret = OK;
  int i;

  if (mask == 0)
    {
      return -EINVAL;
    }

  timeout = wait->timeout != 0 ? wait->timeout : CONFIG_GD32H7_RDCM_TIMEOUT;

  for (i = 0; i < RDCM_SPINS; i++)
    {
      if ((getreg32(GD32H7_RDCM_CS) & mask) != 0)
        {
          goto out;
        }

      up_udelay(1);
    }

  start = clock_systime_ticks();
  ticks = MSEC2TICK(timeout) + 1;

  while ((getreg32(GD32H7_RDCM_CS) & mask) == 0)
    {
      if (clock_systime_ticks() - start > ticks)
        {
          if ((getreg32(GD32H7_RDCM_CS) & mask) == 0)
            {
              ret = -ETIMEDOUT;
            }

          break;
        }

      nxsched_usleep(USEC_PER_TICK);
    }

out:
  wait->status = getreg32(GD32H7_RDCM_CS) & RDCM_CS_FLAG_MASK;
  return ret;
}

/****************************************************************************
 * Name: gd32_rdcm_reset
 *
 * Description:
 *   Pulse the NCO phase reset and the demodulator resets.
 *
 ****************************************************************************/

static void gd32_rdcm_reset(unsigned long arg)
{
  uint32_t bits = 0;

  if ((arg & RDCM_RESET_NCO) != 0)
    {
      bits |= RDCM_CTL_NCORST;
    }

  if ((arg & RDCM_RESET_DEMOD_I) != 0)
    {
      bits |= RDCM_CTL_IDEMRST;
    }

  if ((arg & RDCM_RESET_DEMOD_Q) != 0)
    {
      bits |= RDCM_CTL_QDEMRST;
    }

  modifyreg32(GD32H7_RDCM_CTL, 0, bits);
  modifyreg32(GD32H7_RDCM_CTL, bits, 0);
}

/****************************************************************************
 * Name: gd32_rdcm_power
 *
 * Description:
 *   Reset the RDCM and gate its clock on or off.
 *
 ****************************************************************************/

static void gd32_rdcm_power(bool on)
{
#ifdef BOARD_RDCM_GPIOS
  int i;
#endif

  modifyreg32(GD32H7_RCU_ADDAPB2RST, 0, RCU_ADDAPB2RST_RDCMRST);
  modifyreg32(GD32H7_RCU_ADDAPB2RST, RCU_ADDAPB2RST_RDCMRST, 0);

  if (!on)
    {
      modifyreg32(GD32H7_RCU_ADDAPB2EN, RCU_ADDAPB2EN_RDCMEN, 0);
      return;
    }

  modifyreg32(GD32H7_RCU_ADDAPB2EN, 0, RCU_ADDAPB2EN_RDCMEN);

#ifdef BOARD_RDCM_GPIOS
  for (i = 0; i < nitems(g_rdcm_pins); i++)
    {
      gd32_gpio_config(g_rdcm_pins[i]);
    }
#endif
}

/****************************************************************************
 * Name: gd32_rdcm_open
 ****************************************************************************/

static int gd32_rdcm_open(FAR struct file *filep)
{
  FAR struct gd32_rdcm_s *priv = filep->f_inode->i_private;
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
  else if (priv->crefs++ == 0)
    {
      gd32_rdcm_power(true);
    }

  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Name: gd32_rdcm_close
 ****************************************************************************/

static int gd32_rdcm_close(FAR struct file *filep)
{
  FAR struct gd32_rdcm_s *priv = filep->f_inode->i_private;
  int ret;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  if (priv->crefs > 0 && --priv->crefs == 0)
    {
      gd32_rdcm_power(false);
    }

  nxmutex_unlock(&priv->lock);
  return OK;
}

/****************************************************************************
 * Name: gd32_rdcm_ioctl
 ****************************************************************************/

static int gd32_rdcm_ioctl(FAR struct file *filep, int cmd,
                           unsigned long arg)
{
  FAR struct gd32_rdcm_s *priv = filep->f_inode->i_private;
  FAR void *ptr = (FAR void *)(uintptr_t)arg;
  FAR struct rdcm_sim_s *sim;
  int ret;

  switch (cmd)
    {
      case RDCMIOC_SETEXC:
      case RDCMIOC_SETINPUT:
      case RDCMIOC_SETCHAN:
      case RDCMIOC_SETTRACK:
      case RDCMIOC_SETFAULT:
      case RDCMIOC_READ:
      case RDCMIOC_WAIT:
      case RDCMIOC_SIMDATA:
        if (ptr == NULL)
          {
            return -EINVAL;
          }
        break;

      default:
        break;
    }

  /* The wait does not hold the lock, so that another thread can read or
   * clear the flags meanwhile.
   */

  if (cmd == RDCMIOC_WAIT)
    {
      return gd32_rdcm_wait((FAR struct rdcm_wait_s *)ptr);
    }

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  switch (cmd)
    {
      case RDCMIOC_SETEXC:
        ret = gd32_rdcm_setexc((FAR const struct rdcm_exc_s *)ptr);
        break;

      case RDCMIOC_SETINPUT:
        ret = gd32_rdcm_setinput((FAR const struct rdcm_input_s *)ptr);
        break;

      case RDCMIOC_SETCHAN:
        ret = gd32_rdcm_setchan((FAR const struct rdcm_chan_s *)ptr);
        break;

      case RDCMIOC_SETTRACK:
        ret = gd32_rdcm_settrack((FAR const struct rdcm_track_s *)ptr);
        break;

      case RDCMIOC_SETFAULT:
        ret = gd32_rdcm_setfault((FAR const struct rdcm_fault_s *)ptr);
        break;

      case RDCMIOC_START:
        gd32_rdcm_cs(0, RDCM_CS_RDCMEN, 0);
        break;

      case RDCMIOC_STOP:
        gd32_rdcm_cs(RDCM_CS_RDCMEN, 0, 0);
        break;

      case RDCMIOC_READ:
        gd32_rdcm_read((FAR struct rdcm_data_s *)ptr);
        break;

      case RDCMIOC_CLRSTATUS:
        gd32_rdcm_cs(0, 0, (uint32_t)arg);
        break;

      case RDCMIOC_SIMDATA:
        sim = (FAR struct rdcm_sim_s *)ptr;
        putreg32(((uint32_t)sim->i << RDCM_SIMDI_ISIMDI_SHIFT &
                  RDCM_SIMDI_ISIMDI_MASK) |
                 ((uint32_t)sim->q << RDCM_SIMDI_QSIMDI_SHIFT &
                  RDCM_SIMDI_QSIMDI_MASK), GD32H7_RDCM_SIMDI);
        break;

      case RDCMIOC_RESET:
        gd32_rdcm_reset(arg);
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
 * Name: gd32_rdcm_register
 *
 * Description:
 *   Register the RDCM character driver.
 *
 ****************************************************************************/

int gd32_rdcm_register(FAR const char *path)
{
  return register_driver(path, &g_rdcm_fops, 0666, &g_rdcm);
}
