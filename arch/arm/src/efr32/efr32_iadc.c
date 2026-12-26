/****************************************************************************
 * arch/arm/src/efr32/efr32_iadc.c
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
#include <nuttx/debug.h>
#include <nuttx/irq.h>
#include <nuttx/analog/adc.h>
#include <nuttx/analog/ioctl.h>

#include <arch/board/board.h>

#include "arm_internal.h"
#include "hardware/efr32_cmu.h"
#include "hardware/efr32_devinfo.h"
#include "hardware/efr32_gpio.h"
#include "hardware/efr32_iadc.h"
#include "hardware/efr32_memorymap.h"
#include "efr32_gpio.h"
#include "efr32_iadc.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The IADC is clocked from EM01GRPACLK, which the board must describe */

#ifndef BOARD_EM01GRPACLK_FREQUENCY
#  error "BOARD_EM01GRPACLK_FREQUENCY must be defined in board.h"
#endif

/* Clock dividers (reference manual section 23.3.2): CLK_SRC_ADC is at
 * most 40 MHz, ADC_CLK at most 10 MHz in normal mode with an analog gain
 * of 0.5x or 1x, and TIMEBASE + 1 CLK_SRC_ADC cycles last at least 1 us.
 */

#define IADC_SRCCLK_MAX      40000000
#define IADC_ADCCLK_MAX      10000000

#define IADC_HSCLKDIV        ((BOARD_EM01GRPACLK_FREQUENCY + \
                               IADC_SRCCLK_MAX - 1) / IADC_SRCCLK_MAX)
#define IADC_SRCCLK          (BOARD_EM01GRPACLK_FREQUENCY / IADC_HSCLKDIV)
#define IADC_TIMEBASE        ((IADC_SRCCLK + 999999) / 1000000 - 1)

/* A PRESCALE of 0 (divide by 1) is not allowed with HSCLKRATE != 0 */

#if IADC_HSCLKDIV > 1 && IADC_SRCCLK <= IADC_ADCCLK_MAX
#  define IADC_PRESCDIV      2
#else
#  define IADC_PRESCDIV      ((IADC_SRCCLK + IADC_ADCCLK_MAX - 1) / \
                              IADC_ADCCLK_MAX)
#endif

#if IADC_HSCLKDIV > 4
#  error "EM01GRPACLK is too fast for the IADC"
#endif

#if IADC_TIMEBASE < 1 || IADC_TIMEBASE > 127
#  error "No valid IADC TIMEBASE for this EM01GRPACLK"
#endif

/* Resolution: 11 + log2(OSR) bits in normal mode (section 23.3.7.4) */

#if defined(CONFIG_EFR32_IADC0_RES_12BIT)
#  define IADC_OSRHS         0
#elif defined(CONFIG_EFR32_IADC0_RES_13BIT)
#  define IADC_OSRHS         1
#elif defined(CONFIG_EFR32_IADC0_RES_14BIT)
#  define IADC_OSRHS         2
#elif defined(CONFIG_EFR32_IADC0_RES_15BIT)
#  define IADC_OSRHS         3
#elif defined(CONFIG_EFR32_IADC0_RES_16BIT)
#  define IADC_OSRHS         4
#else
#  define IADC_OSRHS         5
#endif

#define IADC_OSR             (2 << IADC_OSRHS)
#define IADC_RESOLUTION      (12 + IADC_OSRHS)

/* The results are read as 20-bit words and reduced to IADC_RESOLUTION
 * bits.
 */

#define IADC_DATABITS        20

/* Reference: the internal 1.21 V band gap with a gain of 0.5x (full scale
 * 2.42 V), or AVDD with a gain of 1x (full scale AVDD).
 */

#define IADC_VBGR_MV         1210

#define IADC_CFG_INTERNAL    (IADC_CFG_ADCMODE_NORMAL | \
                              IADC_CFG_OSRHS(IADC_OSRHS) | \
                              IADC_CFG_ANALOGGAIN_0P5 | \
                              IADC_CFG_REFSEL_VBGR | \
                              IADC_CFG_TWOSCOMPL_AUTO)

#define IADC_CFG_AVDD        (IADC_CFG_ADCMODE_NORMAL | \
                              IADC_CFG_OSRHS(IADC_OSRHS) | \
                              IADC_CFG_ANALOGGAIN_1 | \
                              IADC_CFG_REFSEL_VDDX | \
                              IADC_CFG_TWOSCOMPL_AUTO)

/* Valid AVDD (data sheet table 4.2), and the value used when the
 * measurement is outside it.  AVDD only scales the offset correction:
 * a wrong value moves the results by about one 16-bit code.
 */

#define IADC_AVDD_MIN_MV     1710
#define IADC_AVDD_MAX_MV     3800
#define IADC_AVDD_DEF_MV     3300

/* Valid factory gain correction: 0.75x to 1.2499x in 1.15 fixed point */

#define IADC_GAIN_MIN        0x6000
#define IADC_GAIN_MAX        0x9fff
#define IADC_GAIN_ONE        0x8000

/* Fixed-point scale of the offset calculation */

#define IADC_OFFSET_FRAC     10

/* Interrupts used while the device is open */

#define IADC_INT_USED        (IADC_INT_SCANTABLEDONE | \
                              IADC_INT_POLARITYERR | \
                              IADC_INT_PORTALLOCERR | \
                              IADC_INT_SCANFIFOOF)

/* Limit of every wait for a register flag, in polls 1 us apart: a scan of
 * 8 channels at 17 bits takes about 0.2 ms.
 */

#define IADC_TIMEOUT_US      1000

/* Inputs of struct efr32_iadc_chan_s */

#define IADC_INPUT_PORT(in)  ((in) >> 4)
#define IADC_INPUT_PIN(in)   ((in) & 0xf)
#define IADC_INPUT_ISGPIO(in) (IADC_INPUT_PORT(in) >= IADC_PORT_PORTA && \
                               IADC_INPUT_PORT(in) <= IADC_PORT_PORTD)

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct efr32_iadc_s
{
  FAR const struct adc_callback_s   *cb;        /* Upper half callbacks */
  FAR const struct efr32_iadc_chan_s *chanlist; /* Channels to convert */
  uint8_t                            nchannels; /* Entries in chanlist */
  uint8_t                            bipolar;   /* Differential channels */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int  efr32_iadc_bind(FAR struct adc_dev_s *dev,
                            FAR const struct adc_callback_s *callback);
static void efr32_iadc_reset(FAR struct adc_dev_s *dev);
static int  efr32_iadc_setup(FAR struct adc_dev_s *dev);
static void efr32_iadc_shutdown(FAR struct adc_dev_s *dev);
static void efr32_iadc_rxint(FAR struct adc_dev_s *dev, bool enable);
static int  efr32_iadc_ioctl(FAR struct adc_dev_s *dev, int cmd,
                             unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct adc_ops_s g_efr32_iadc_ops =
{
  .ao_bind     = efr32_iadc_bind,
  .ao_reset    = efr32_iadc_reset,
  .ao_setup    = efr32_iadc_setup,
  .ao_shutdown = efr32_iadc_shutdown,
  .ao_rxint    = efr32_iadc_rxint,
  .ao_ioctl    = efr32_iadc_ioctl,
};

static struct efr32_iadc_s g_efr32_iadc0;

static struct adc_dev_s g_efr32_iadc0_dev =
{
  .ad_ops  = &g_efr32_iadc_ops,
  .ad_priv = &g_efr32_iadc0,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: efr32_iadc_getreg
 *
 * Description:
 *   Read an IADC0 register.
 *
 * Input Parameters:
 *   offset - Register offset, EFR32_IADC_*_OFFSET
 *
 * Returned Value:
 *   The register value.
 *
 ****************************************************************************/

static inline uint32_t efr32_iadc_getreg(unsigned int offset)
{
  return getreg32(EFR32_IADC0_BASE + offset);
}

/****************************************************************************
 * Name: efr32_iadc_putreg
 *
 * Description:
 *   Write an IADC0 register.
 *
 * Input Parameters:
 *   offset - Register offset, EFR32_IADC_*_OFFSET
 *   value  - Value to write
 *
 ****************************************************************************/

static inline void efr32_iadc_putreg(unsigned int offset, uint32_t value)
{
  putreg32(value, EFR32_IADC0_BASE + offset);
}

/****************************************************************************
 * Name: efr32_iadc_waitclear
 *
 * Description:
 *   Wait until all the given bits of a register read zero.
 *
 * Input Parameters:
 *   offset - Register offset, EFR32_IADC_*_OFFSET
 *   mask   - Bits to wait for
 *
 * Returned Value:
 *   OK, or -ETIMEDOUT if a bit is still set after IADC_TIMEOUT_US.
 *
 ****************************************************************************/

static int efr32_iadc_waitclear(unsigned int offset, uint32_t mask)
{
  int i;

  for (i = 0; i < IADC_TIMEOUT_US; i++)
    {
      if ((efr32_iadc_getreg(offset) & mask) == 0)
        {
          return OK;
        }

      up_udelay(1);
    }

  return (efr32_iadc_getreg(offset) & mask) == 0 ? OK : -ETIMEDOUT;
}

/****************************************************************************
 * Name: efr32_iadc_putsync
 *
 * Description:
 *   Write a SYNC register (CMD, MASKREQ, SINGLE).  These may only be
 *   written while the IADC is enabled, after any earlier write has been
 *   synchronized.
 *
 * Input Parameters:
 *   offset - Register offset, EFR32_IADC_*_OFFSET
 *   value  - Value to write
 *
 * Returned Value:
 *   OK, or -ETIMEDOUT if the earlier write is not synchronized in time
 *   (nothing is written then).
 *
 ****************************************************************************/

static int efr32_iadc_putsync(unsigned int offset, uint32_t value)
{
  int ret;

  ret = efr32_iadc_waitclear(EFR32_IADC_STATUS_OFFSET,
                             IADC_STATUS_SYNCBUSY);
  if (ret == OK)
    {
      efr32_iadc_putreg(offset, value);
    }

  return ret;
}

/****************************************************************************
 * Name: efr32_iadc_disable
 *
 * Description:
 *   Stop both queues and disable the IADC, so that its CONFIG registers
 *   can be written.  Disabling also empties the FIFOs.  EN is cleared even
 *   if the queues do not stop in time.
 *
 * Returned Value:
 *   OK when the IADC is disabled, or -ETIMEDOUT (then the CONFIG
 *   registers must not be written).
 *
 ****************************************************************************/

static int efr32_iadc_disable(void)
{
  int ret = OK;

  if ((efr32_iadc_getreg(EFR32_IADC_EN_OFFSET) & IADC_EN_EN) != 0)
    {
      ret = efr32_iadc_putsync(EFR32_IADC_CMD_OFFSET,
                               IADC_CMD_SCANSTOP | IADC_CMD_SINGLESTOP);
      if (ret == OK)
        {
          ret = efr32_iadc_waitclear(EFR32_IADC_STATUS_OFFSET,
                                     IADC_STATUS_SCANQEN |
                                     IADC_STATUS_SINGLEQEN |
                                     IADC_STATUS_CONVERTING);
        }

      efr32_iadc_putreg(EFR32_IADC_EN_OFFSET, 0);
    }

  if (efr32_iadc_waitclear(EFR32_IADC_EN_OFFSET, IADC_EN_DISABLING) < 0)
    {
      ret = -ETIMEDOUT;
    }

  if (ret < 0)
    {
      aerr("ERROR: IADC does not stop\n");
    }

  return ret;
}

/****************************************************************************
 * Name: efr32_iadc_scale
 *
 * Description:
 *   Return the IADC_SCALE value that applies the factory gain and offset
 *   calibration (reference manual section 23.3.6.1, normal mode, analog
 *   gain 0.5x or 1x).
 *
 * Input Parameters:
 *   vref_mv - Reference voltage in millivolts
 *
 * Returned Value:
 *   The IADC_SCALE0 value (gain and offset fields).
 *
 ****************************************************************************/

static uint32_t efr32_iadc_scale(uint32_t vref_mv)
{
  const int64_t one = INT64_C(1) << IADC_OFFSET_FRAC;
  uint32_t gain;
  int64_t offana;
  int64_t offtot;
  int32_t offset;
  uint32_t scale;

  gain = DEVINFO_IADC_LOW(getreg32(EFR32_DEVINFO_IADC0GAIN0));
  if (gain >= IADC_GAIN_MIN && gain <= IADC_GAIN_MAX)
    {
      int16_t base;
      int16_t ana1;
      int16_t ana3;

      base = (int16_t)DEVINFO_IADC_LOW(
               getreg32(EFR32_DEVINFO_IADC0OFFSETCAL0));
      ana1 = (int16_t)DEVINFO_IADC_LOW(
               getreg32(EFR32_DEVINFO_IADC0NORMALOFFSETCAL0));
      ana3 = (int16_t)DEVINFO_IADC_LOW(
               getreg32(EFR32_DEVINFO_IADC0NORMALOFFSETCAL1));

      /* Analog offset at the converter input; no gain term at 0.5x and
       * 1x.
       */

      if (IADC_OSR == 2)
        {
          offana = ana1 * one;
        }
      else
        {
          offana = base * one + (2 * ana3 * one) / IADC_OSR;
        }

      /* The calibration was made with a 1.25 V reference */

      offana = offana * 1250 / (int64_t)vref_mv;
    }
  else
    {
      awarn("WARNING: No IADC factory calibration (gain 0x%04" PRIx32
            ")\n", gain);
      gain   = IADC_GAIN_ONE;
      offana = 0;
    }

  /* Add the systematic offset, then apply the gain correction */

  offtot = 4 * offana + (640 * (256 / IADC_OSR)) * one;
  offtot = ((int64_t)gain * (offtot + 0x80000 * one)) / IADC_GAIN_ONE -
           0x80000 * one;

  /* OFFSET is the negated total, an 18-bit two's complement number */

  offtot = -offtot;
  offtot = offtot >= 0 ? (offtot + one / 2) / one :
                         -((-offtot + one / 2) / one);

  if (offtot > 131071)
    {
      offset = 131071;
    }
  else if (offtot < -131072)
    {
      offset = -131072;
    }
  else
    {
      offset = (int32_t)offtot;
    }

  scale = ((uint32_t)offset & IADC_SCALE_OFFSET_MASK) |
          ((gain << IADC_SCALE_GAIN13LSB_SHIFT) & IADC_SCALE_GAIN13LSB_MASK);

  if ((gain & 0x8000) != 0)
    {
      scale |= IADC_SCALE_GAIN3MSB;
    }

  return scale;
}

/****************************************************************************
 * Name: efr32_iadc_configure
 *
 * Description:
 *   Program the CONFIG registers.  The IADC must be disabled.
 *
 * Input Parameters:
 *   priv    - Driver state (channel list)
 *   cfg     - IADC_CFG0 value (mode, OSR, gain, reference)
 *   vref_mv - Reference voltage in millivolts, for the calibration
 *
 ****************************************************************************/

static void efr32_iadc_configure(FAR struct efr32_iadc_s *priv,
                                 uint32_t cfg, uint32_t vref_mv)
{
  int i;

  efr32_iadc_putreg(EFR32_IADC_CTRL_OFFSET,
                    IADC_CTRL_HSCLKRATE(IADC_HSCLKDIV - 1) |
                    IADC_CTRL_TIMEBASE(IADC_TIMEBASE) |
                    IADC_CTRL_WARMUPMODE_NORMAL);

  /* Both queues start on a command and run once */

  efr32_iadc_putreg(EFR32_IADC_TRIGGER_OFFSET,
                    IADC_TRIGGER_SCANTRIGSEL_IMMEDIATE |
                    IADC_TRIGGER_SINGLETRIGSEL_IMMEDIATE);

  efr32_iadc_putreg(EFR32_IADC_CFG0_OFFSET, cfg);
  efr32_iadc_putreg(EFR32_IADC_SCALE0_OFFSET, efr32_iadc_scale(vref_mv));
  efr32_iadc_putreg(EFR32_IADC_SCHED0_OFFSET,
                    IADC_SCHED_PRESCALE(IADC_PRESCDIV - 1));

  efr32_iadc_putreg(EFR32_IADC_SINGLEFIFOCFG_OFFSET,
                    IADC_FIFOCFG_ALIGNMENT_RIGHT20 | IADC_FIFOCFG_DVL(1));

  /* The scan entry ID (the channel number) is kept in each result */

  efr32_iadc_putreg(EFR32_IADC_SCANFIFOCFG_OFFSET,
                    IADC_FIFOCFG_ALIGNMENT_RIGHT20 | IADC_FIFOCFG_SHOWID |
                    IADC_FIFOCFG_DVL(EFR32_IADC_FIFODEPTH));

  /* All entries use configuration group 0 (see errata IADC_E306) */

  for (i = 0; i < EFR32_IADC_NSCAN; i++)
    {
      uint32_t input = 0;

      if (i < priv->nchannels)
        {
          input = ((uint32_t)priv->chanlist[i].pos <<
                   IADC_INPUT_POS_SHIFT) |
                  ((uint32_t)priv->chanlist[i].neg <<
                   IADC_INPUT_NEG_SHIFT);
        }

      efr32_iadc_putreg(EFR32_IADC_SCAN_OFFSET(i), input);
    }
}

#ifdef CONFIG_EFR32_IADC0_REF_AVDD
/****************************************************************************
 * Name: efr32_iadc_measure_avdd
 *
 * Description:
 *   Measure AVDD with the internal reference, for the offset calibration
 *   of the AVDD reference.  The IADC must be disabled; it is left
 *   disabled.
 *
 * Input Parameters:
 *   priv - Driver state (channel list)
 *
 * Returned Value:
 *   AVDD in millivolts (IADC_AVDD_DEF_MV if the measurement is out of
 *   range), or -ETIMEDOUT if the conversion does not complete or the
 *   IADC does not stop afterwards.
 *
 ****************************************************************************/

static int efr32_iadc_measure_avdd(FAR struct efr32_iadc_s *priv)
{
  uint32_t data = 0;
  uint32_t mv;
  int ret;
  int i;

  efr32_iadc_configure(priv, IADC_CFG_INTERNAL, IADC_VBGR_MV);
  efr32_iadc_putreg(EFR32_IADC_EN_OFFSET, IADC_EN_EN);

  ret = efr32_iadc_putsync(EFR32_IADC_SINGLE_OFFSET,
                           ((uint32_t)EFR32_IADC_AVDD <<
                            IADC_INPUT_POS_SHIFT) |
                           ((uint32_t)EFR32_IADC_GND <<
                            IADC_INPUT_NEG_SHIFT));
  if (ret == OK)
    {
      ret = efr32_iadc_putsync(EFR32_IADC_CMD_OFFSET, IADC_CMD_SINGLESTART);
    }

  if (ret == OK)
    {
      for (i = 0; i < IADC_TIMEOUT_US; i++)
        {
          if ((efr32_iadc_getreg(EFR32_IADC_STATUS_OFFSET) &
               IADC_STATUS_SINGLEFIFODV) != 0)
            {
              break;
            }

          up_udelay(1);
        }

      if (i >= IADC_TIMEOUT_US)
        {
          ret = -ETIMEDOUT;
        }
      else
        {
          data = efr32_iadc_getreg(EFR32_IADC_SINGLEFIFODATA_OFFSET) &
                 IADC_FIFODATA_DATA_MASK;
        }
    }

  if (efr32_iadc_disable() < 0)
    {
      ret = -ETIMEDOUT;
    }

  if (ret < 0)
    {
      aerr("ERROR: AVDD measurement timed out\n");
      return ret;
    }

  /* AVDD / 4 against a 2 * 1.21 V full scale */

  mv = (uint32_t)(((uint64_t)data * 4 * 2 * IADC_VBGR_MV) >>
                  IADC_DATABITS);

  ainfo("AVDD %" PRIu32 " mV\n", mv);

  if (mv < IADC_AVDD_MIN_MV || mv > IADC_AVDD_MAX_MV)
    {
      awarn("WARNING: AVDD out of range: %" PRIu32 " mV, using %d mV\n",
            mv, IADC_AVDD_DEF_MV);
      mv = IADC_AVDD_DEF_MV;
    }

  return (int)mv;
}
#endif

/****************************************************************************
 * Name: efr32_iadc_busalloc
 *
 * Description:
 *   Give IADC0 the analog bus (even or odd half) of a GPIO input, or take
 *   it back.
 *
 * Input Parameters:
 *   input - A GPIO input, EFR32_IADC_Px(n)
 *   alloc - true to allocate, false to release (only if still IADC0's)
 *
 ****************************************************************************/

static void efr32_iadc_busalloc(uint8_t input, bool alloc)
{
  irqstate_t flags;
  uintptr_t regaddr;
  uint32_t shift;
  uint32_t regval;
  int port;

  port = IADC_INPUT_PORT(input) - IADC_PORT_PORTA;
  regaddr = port == 0 ? EFR32_GPIO_ABUSALLOC :
            port == 1 ? EFR32_GPIO_BBUSALLOC : EFR32_GPIO_CDBUSALLOC;
  shift = (IADC_INPUT_PIN(input) & 1) != 0 ? GPIO_BUSALLOC_ODD0_SHIFT :
                                             GPIO_BUSALLOC_EVEN0_SHIFT;

  flags  = enter_critical_section();
  regval = getreg32(regaddr);

  if (alloc)
    {
      regval &= ~(0xf << shift);
      regval |= GPIO_BUSALLOC_ADC0 << shift;
    }
  else if (((regval >> shift) & 0xf) == GPIO_BUSALLOC_ADC0)
    {
      regval &= ~(0xf << shift);
    }

  putreg32(regval, regaddr);
  leave_critical_section(flags);
}

/****************************************************************************
 * Name: efr32_iadc_pins
 *
 * Description:
 *   Connect (or disconnect) the GPIO inputs of all channels.  A pin used
 *   by the IADC has its digital input disabled.
 *
 * Input Parameters:
 *   priv    - Driver state (channel list)
 *   connect - true to connect, false to release the analog buses
 *
 ****************************************************************************/

static void efr32_iadc_pins(FAR struct efr32_iadc_s *priv, bool connect)
{
  uint8_t inputs[2];
  int i;
  int j;

  for (i = 0; i < priv->nchannels; i++)
    {
      inputs[0] = priv->chanlist[i].pos;
      inputs[1] = priv->chanlist[i].neg;

      for (j = 0; j < 2; j++)
        {
          if (IADC_INPUT_ISGPIO(inputs[j]))
            {
              if (connect)
                {
                  efr32_configgpio(GPIO_DISABLED |
                                   ((IADC_INPUT_PORT(inputs[j]) -
                                     IADC_PORT_PORTA) << GPIO_PORT_SHIFT) |
                                   GPIO_PIN(IADC_INPUT_PIN(inputs[j])));
                }

              efr32_iadc_busalloc(inputs[j], connect);
            }
        }
    }
}

/****************************************************************************
 * Name: efr32_iadc_value
 *
 * Description:
 *   Convert a 20-bit scan FIFO word to a result of IADC_RESOLUTION bits:
 *   unsigned for single-ended channels, signed (two's complement) for
 *   differential ones.  The extra low bits are dropped, which rounds
 *   down in both cases (reference manual section 23.3.7.4).
 *
 * Input Parameters:
 *   priv - Driver state (differential channel mask)
 *   chan - Channel number (scan entry ID)
 *   word - Scan FIFO word
 *
 * Returned Value:
 *   The result.
 *
 ****************************************************************************/

static int32_t efr32_iadc_value(FAR struct efr32_iadc_s *priv, int chan,
                                uint32_t word)
{
  uint32_t data = (word & IADC_FIFODATA_DATA_MASK) >>
                  (IADC_DATABITS - IADC_RESOLUTION);

  if ((priv->bipolar & (1 << chan)) != 0)
    {
      /* Sign-extend from the top bit of the IADC_RESOLUTION-bit result */

      uint32_t sign = UINT32_C(1) << (IADC_RESOLUTION - 1);

      return (int32_t)(data ^ sign) - (int32_t)sign;
    }

  return (int32_t)data;
}

/****************************************************************************
 * Name: efr32_iadc_interrupt
 *
 * Description:
 *   IADC interrupt: pass the results of a completed scan to the upper
 *   half.  If the upper-half FIFO is full, the remaining results of the
 *   scan are dropped and the overrun is reported with au_reset(), so that
 *   read() fails once with EIO after the buffered results.
 *
 * Input Parameters:
 *   irq     - EFR32_IRQ_IADC
 *   context - Interrupt context (not used)
 *   arg     - The ADC device
 *
 * Returned Value:
 *   OK.
 *
 ****************************************************************************/

static int efr32_iadc_interrupt(int irq, FAR void *context, FAR void *arg)
{
  FAR struct adc_dev_s *dev = (FAR struct adc_dev_s *)arg;
  FAR struct efr32_iadc_s *priv = dev->ad_priv;
  bool overrun = false;
  uint32_t pending;
  uint32_t count;
  uint32_t word;
  int chan;

  pending = efr32_iadc_getreg(EFR32_IADC_IF_OFFSET) &
            efr32_iadc_getreg(EFR32_IADC_IEN_OFFSET);
  efr32_iadc_putreg(EFR32_IADC_IF_OFFSET + EFR32_CLR_OFFSET, pending);

  if ((pending & (IADC_INT_POLARITYERR | IADC_INT_PORTALLOCERR |
                  IADC_INT_SCANFIFOOF)) != 0)
    {
      aerr("ERROR: IADC error flags 0x%08" PRIx32 "\n", pending);
    }

  if ((pending & IADC_INT_SCANTABLEDONE) != 0)
    {
      count = efr32_iadc_getreg(EFR32_IADC_SCANFIFOSTAT_OFFSET) &
              IADC_FIFOSTAT_FIFOREADCNT_MASK;

      /* Always empty the scan FIFO, even when results are dropped */

      while (count-- > 0)
        {
          word = efr32_iadc_getreg(EFR32_IADC_SCANFIFODATA_OFFSET);
          chan = (word & IADC_FIFODATA_ID_MASK) >> IADC_FIFODATA_ID_SHIFT;

          if (!overrun && chan < priv->nchannels && priv->cb != NULL &&
              priv->cb->au_receive != NULL &&
              priv->cb->au_receive(dev, chan,
                                   efr32_iadc_value(priv, chan, word)) ==
              -ENOMEM)
            {
              overrun = true;
            }
        }
    }

  if (overrun && priv->cb->au_reset != NULL)
    {
      priv->cb->au_reset(dev);
    }

  return OK;
}

/****************************************************************************
 * Name: efr32_iadc_bind
 *
 * Description:
 *   Bind the upper-half driver callbacks to the lower-half implementation.
 *
 * Input Parameters:
 *   dev      - The ADC device
 *   callback - Upper-half callbacks
 *
 * Returned Value:
 *   OK.
 *
 ****************************************************************************/

static int efr32_iadc_bind(FAR struct adc_dev_s *dev,
                           FAR const struct adc_callback_s *callback)
{
  FAR struct efr32_iadc_s *priv = dev->ad_priv;

  DEBUGASSERT(priv != NULL);
  priv->cb = callback;
  return OK;
}

/****************************************************************************
 * Name: efr32_iadc_reset
 *
 * Description:
 *   Leave the IADC disabled with its bus clock off.  Called once, when the
 *   device is registered.
 *
 * Input Parameters:
 *   dev - The ADC device
 *
 ****************************************************************************/

static void efr32_iadc_reset(FAR struct adc_dev_s *dev)
{
  putreg32(CMU_CLKEN0_IADC0, EFR32_CMU_CLKEN0_SET);
  efr32_iadc_disable();
  putreg32(CMU_CLKEN0_IADC0, EFR32_CMU_CLKEN0_CLR);
}

/****************************************************************************
 * Name: efr32_iadc_setup
 *
 * Description:
 *   Configure the IADC for the channel list when the device is first
 *   opened.  Interrupts stay disabled until efr32_iadc_rxint().
 *
 * Input Parameters:
 *   dev - The ADC device
 *
 * Returned Value:
 *   OK, or a negated errno: -ETIMEDOUT if the IADC does not respond, or
 *   the error of irq_attach().
 *
 ****************************************************************************/

static int efr32_iadc_setup(FAR struct adc_dev_s *dev)
{
  FAR struct efr32_iadc_s *priv = dev->ad_priv;
  uint32_t vref_mv;
  int ret;

  putreg32(CMU_CLKEN0_IADC0, EFR32_CMU_CLKEN0_SET);
  putreg32(CMU_IADCCLKCTRL_CLKSEL_EM01GRPACLK, EFR32_CMU_IADCCLKCTRL);

  ret = efr32_iadc_disable();
  if (ret < 0)
    {
      goto errout_with_clock;
    }

  efr32_iadc_pins(priv, true);

#ifdef CONFIG_EFR32_IADC0_REF_AVDD
  ret = efr32_iadc_measure_avdd(priv);
  if (ret < 0)
    {
      goto errout_with_pins;
    }

  vref_mv = (uint32_t)ret;
  efr32_iadc_configure(priv, IADC_CFG_AVDD, vref_mv);
#else
  vref_mv = IADC_VBGR_MV;
  efr32_iadc_configure(priv, IADC_CFG_INTERNAL, vref_mv);
#endif

  efr32_iadc_putreg(EFR32_IADC_IEN_OFFSET, 0);
  efr32_iadc_putreg(EFR32_IADC_IF_OFFSET + EFR32_CLR_OFFSET, IADC_INT_ALL);

  ret = irq_attach(EFR32_IRQ_IADC, efr32_iadc_interrupt, dev);
  if (ret < 0)
    {
      goto errout_with_pins;
    }

  up_enable_irq(EFR32_IRQ_IADC);

  efr32_iadc_putreg(EFR32_IADC_EN_OFFSET, IADC_EN_EN);
  ret = efr32_iadc_putsync(EFR32_IADC_MASKREQ_OFFSET,
                           (1 << priv->nchannels) - 1);
  if (ret < 0)
    {
      up_disable_irq(EFR32_IRQ_IADC);
      irq_detach(EFR32_IRQ_IADC);
      efr32_iadc_disable();
      goto errout_with_pins;
    }

  ainfo("HSCLKRATE %d TIMEBASE %d PRESCALE %d OSR %d, %d bits, "
        "vref %" PRIu32 " mV, SCALE0 0x%08" PRIx32 "\n",
        IADC_HSCLKDIV - 1, IADC_TIMEBASE, IADC_PRESCDIV - 1, IADC_OSR,
        IADC_RESOLUTION, vref_mv,
        efr32_iadc_getreg(EFR32_IADC_SCALE0_OFFSET));

  return OK;

errout_with_pins:
  efr32_iadc_pins(priv, false);

errout_with_clock:
  putreg32(CMU_CLKEN0_IADC0, EFR32_CMU_CLKEN0_CLR);
  return ret;
}

/****************************************************************************
 * Name: efr32_iadc_shutdown
 *
 * Description:
 *   Disable the IADC when the device is last closed.
 *
 * Input Parameters:
 *   dev - The ADC device
 *
 ****************************************************************************/

static void efr32_iadc_shutdown(FAR struct adc_dev_s *dev)
{
  FAR struct efr32_iadc_s *priv = dev->ad_priv;

  efr32_iadc_putreg(EFR32_IADC_IEN_OFFSET, 0);
  up_disable_irq(EFR32_IRQ_IADC);
  irq_detach(EFR32_IRQ_IADC);

  efr32_iadc_disable();
  efr32_iadc_pins(priv, false);
  putreg32(CMU_CLKEN0_IADC0, EFR32_CMU_CLKEN0_CLR);
}

/****************************************************************************
 * Name: efr32_iadc_rxint
 *
 * Description:
 *   Enable or disable the scan interrupts.
 *
 * Input Parameters:
 *   dev    - The ADC device
 *   enable - true to enable, false to disable
 *
 ****************************************************************************/

static void efr32_iadc_rxint(FAR struct adc_dev_s *dev, bool enable)
{
  efr32_iadc_putreg(EFR32_IADC_IEN_OFFSET, enable ? IADC_INT_USED : 0);
}

/****************************************************************************
 * Name: efr32_iadc_ioctl
 *
 * Description:
 *   ANIOC_TRIGGER converts every channel once; ANIOC_GET_NCHANNELS returns
 *   the number of channels.
 *
 * Input Parameters:
 *   dev - The ADC device
 *   cmd - ANIOC_TRIGGER or ANIOC_GET_NCHANNELS
 *   arg - Not used
 *
 * Returned Value:
 *   ANIOC_TRIGGER: OK, -EBUSY if a scan is still queued, or -ETIMEDOUT.
 *   ANIOC_GET_NCHANNELS: the number of channels.  Other commands:
 *   -ENOTTY.
 *
 ****************************************************************************/

static int efr32_iadc_ioctl(FAR struct adc_dev_s *dev, int cmd,
                            unsigned long arg)
{
  FAR struct efr32_iadc_s *priv = dev->ad_priv;
  irqstate_t flags;
  int ret = OK;

  switch (cmd)
    {
      case ANIOC_TRIGGER:

        /* SCANQEN is valid only once the last command is synchronized,
         * and the check and the start must be one step for concurrent
         * callers.
         */

        flags = enter_critical_section();
        ret = efr32_iadc_waitclear(EFR32_IADC_STATUS_OFFSET,
                                   IADC_STATUS_SYNCBUSY);
        if (ret == OK)
          {
            if ((efr32_iadc_getreg(EFR32_IADC_STATUS_OFFSET) &
                 IADC_STATUS_SCANQEN) != 0)
              {
                ret = -EBUSY;
              }
            else
              {
                efr32_iadc_putreg(EFR32_IADC_CMD_OFFSET,
                                  IADC_CMD_SCANSTART);
              }
          }

        leave_critical_section(flags);
        break;

      case ANIOC_GET_NCHANNELS:
        ret = priv->nchannels;
        break;

      default:
        ret = -ENOTTY;
        break;
    }

  return ret;
}

/****************************************************************************
 * Name: efr32_iadc_checkchan
 *
 * Description:
 *   Return true if a channel can be converted: a GPIO or supply on the
 *   positive input, ground or a GPIO on the negative one, and for a
 *   differential pair one input on each (even and odd) multiplexer.
 *
 * Input Parameters:
 *   chan - The channel
 *
 * Returned Value:
 *   true if the channel is valid.
 *
 ****************************************************************************/

static bool efr32_iadc_checkchan(FAR const struct efr32_iadc_chan_s *chan)
{
  int posport = IADC_INPUT_PORT(chan->pos);
  int pospin  = IADC_INPUT_PIN(chan->pos);
  int odd;

  if (posport == IADC_PORT_SUPPLY)
    {
      if (pospin > IADC_SUPPLY_DVDD && pospin != IADC_SUPPLY_DECOUPLE)
        {
          return false;
        }

      odd = 0;
    }
  else if (IADC_INPUT_ISGPIO(chan->pos))
    {
      odd = pospin & 1;
    }
  else
    {
      return false;
    }

  if (chan->neg == EFR32_IADC_GND)
    {
      return true;
    }

  return IADC_INPUT_ISGPIO(chan->neg) &&
         (IADC_INPUT_PIN(chan->neg) & 1) != odd;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: efr32_iadc_initialize
 *
 * Description:
 *   Initialize IADC0 for the given channel list.  Channel n of the ADC
 *   device is chanlist[n]; one ANIOC_TRIGGER converts every channel once.
 *   The upper half keeps CONFIG_ADC_FIFOSIZE - 1 results, so a list of n
 *   channels needs CONFIG_ADC_FIFOSIZE >= n + 1.
 *
 * Input Parameters:
 *   chanlist - The channels, in conversion order
 *   nchannels - Number of channels, 1 to EFR32_IADC_MAXCHANNELS
 *
 * Returned Value:
 *   The ADC device to pass to adc_register(), or NULL on an invalid
 *   channel list.
 *
 ****************************************************************************/

FAR struct adc_dev_s *
efr32_iadc_initialize(FAR const struct efr32_iadc_chan_s *chanlist,
                      int nchannels)
{
  FAR struct efr32_iadc_s *priv = &g_efr32_iadc0;
  int i;

  if (chanlist == NULL || nchannels < 1 ||
      nchannels > EFR32_IADC_MAXCHANNELS)
    {
      aerr("ERROR: Invalid number of channels: %d\n", nchannels);
      return NULL;
    }

  priv->bipolar = 0;

  for (i = 0; i < nchannels; i++)
    {
      if (!efr32_iadc_checkchan(&chanlist[i]))
        {
          aerr("ERROR: Invalid channel %d: 0x%02x 0x%02x\n", i,
               chanlist[i].pos, chanlist[i].neg);
          return NULL;
        }

      if (chanlist[i].neg != EFR32_IADC_GND)
        {
          priv->bipolar |= 1 << i;
        }
    }

  /* The upper-half FIFO keeps CONFIG_ADC_FIFOSIZE - 1 results */

  if (nchannels >= CONFIG_ADC_FIFOSIZE)
    {
      awarn("WARNING: %d channels need CONFIG_ADC_FIFOSIZE >= %d\n",
            nchannels, nchannels + 1);
    }

  priv->chanlist  = chanlist;
  priv->nchannels = nchannels;

  return &g_efr32_iadc0_dev;
}
