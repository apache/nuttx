/****************************************************************************
 * drivers/audio/tlv320aic26.c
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

#include <sys/types.h>
#include <sys/param.h>

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <fcntl.h>
#include <limits.h>
#include <inttypes.h>
#include <assert.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/irq.h>
#include <nuttx/kmalloc.h>
#include <nuttx/kthread.h>
#include <nuttx/mutex.h>
#include <nuttx/clock.h>
#include <nuttx/queue.h>
#include <nuttx/mqueue.h>
#include <nuttx/semaphore.h>
#include <nuttx/signal.h>
#include <nuttx/spi/spi.h>
#include <nuttx/audio/audio.h>
#include <nuttx/audio/i2s.h>
#include <nuttx/audio/tlv320aic26.h>

#include "tlv320aic26.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define AIC26_MCLK_MIN            2000000
#define AIC26_MCLK_MAX            50000000

#define AIC26_PWRDN_POLL_US       2000
#define AIC26_PWRDN_RETRIES       50

#define AIC26_DEFAULT_SAMPRATE    48000
#define AIC26_DEFAULT_NCHANNELS   2
#define AIC26_DEFAULT_BPSAMP      16

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct aic26_clocks_s
{
  uint16_t pll1;
  uint16_t pll2;
  uint8_t  fsdiv;
  bool     fsref44k;
};

struct tlv320aic26_dev_s
{
  struct audio_lowerhalf_s dev;

  FAR const struct tlv320aic26_lower_s *lower;
  FAR struct spi_dev_s    *spi;
  FAR struct i2s_dev_s    *i2s;
  struct dq_queue_s        pendq;
  struct dq_queue_s        doneq;
  struct file              mq;
  char                     mqname[NAME_MAX];
  pid_t                    pid;
  sem_t                    exitsem;
  mutex_t                  pendlock;
  uint32_t                 samprate;
#ifndef CONFIG_AUDIO_EXCLUDE_VOLUME
  uint16_t                 volume;
#endif
  uint16_t                 inpgain;
  uint8_t                  nchannels;
  uint8_t                  bpsamp;
  uint8_t                  inflight;
  bool                     capture;
  bool                     running;
  bool                     paused;
  bool                     mute;
  bool                     terminating;
  bool                     reserved;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static void     aic26_writereg(FAR struct tlv320aic26_dev_s *priv,
                               uint16_t regaddr, uint16_t regval);
static uint16_t aic26_readreg(FAR struct tlv320aic26_dev_s *priv,
                              uint16_t regaddr);
static int      aic26_getclocks(uint32_t mclk, uint32_t samprate, bool adc,
                                FAR struct aic26_clocks_s *clk);
static int      aic26_seti2s(FAR struct tlv320aic26_dev_s *priv);
static int      aic26_setstream(FAR struct tlv320aic26_dev_s *priv);
static void     aic26_setgain(FAR struct tlv320aic26_dev_s *priv);
static void     aic26_powerup(FAR struct tlv320aic26_dev_s *priv);
static void     aic26_powerdown(FAR struct tlv320aic26_dev_s *priv);

static int      aic26_getcaps(FAR struct audio_lowerhalf_s *dev, int type,
                              FAR struct audio_caps_s *caps);
#ifdef CONFIG_AUDIO_MULTI_SESSION
static int      aic26_configure(FAR struct audio_lowerhalf_s *dev,
                                FAR void *session,
                                FAR const struct audio_caps_s *caps);
#else
static int      aic26_configure(FAR struct audio_lowerhalf_s *dev,
                                FAR const struct audio_caps_s *caps);
#endif
static int      aic26_shutdown(FAR struct audio_lowerhalf_s *dev);
static void     aic26_processdone(FAR struct i2s_dev_s *i2s,
                                  FAR struct ap_buffer_s *apb,
                                  FAR void *arg, int result);
static void     aic26_returnbuffer(FAR struct tlv320aic26_dev_s *priv,
                                   FAR struct ap_buffer_s *apb, int result);
static void     aic26_returnbuffers(FAR struct tlv320aic26_dev_s *priv);
static int      aic26_processbegin(FAR struct tlv320aic26_dev_s *priv);
#ifdef CONFIG_AUDIO_MULTI_SESSION
static int      aic26_start(FAR struct audio_lowerhalf_s *dev,
                            FAR void *session);
#else
static int      aic26_start(FAR struct audio_lowerhalf_s *dev);
#endif
#ifndef CONFIG_AUDIO_EXCLUDE_STOP
#ifdef CONFIG_AUDIO_MULTI_SESSION
static int      aic26_stop(FAR struct audio_lowerhalf_s *dev,
                           FAR void *session);
#else
static int      aic26_stop(FAR struct audio_lowerhalf_s *dev);
#endif
#endif
#ifndef CONFIG_AUDIO_EXCLUDE_PAUSE_RESUME
#ifdef CONFIG_AUDIO_MULTI_SESSION
static int      aic26_pause(FAR struct audio_lowerhalf_s *dev,
                            FAR void *session);
static int      aic26_resume(FAR struct audio_lowerhalf_s *dev,
                             FAR void *session);
#else
static int      aic26_pause(FAR struct audio_lowerhalf_s *dev);
static int      aic26_resume(FAR struct audio_lowerhalf_s *dev);
#endif
#endif
static int      aic26_enqueuebuffer(FAR struct audio_lowerhalf_s *dev,
                                    FAR struct ap_buffer_s *apb);
static int      aic26_cancelbuffer(FAR struct audio_lowerhalf_s *dev,
                                   FAR struct ap_buffer_s *apb);
static int      aic26_ioctl(FAR struct audio_lowerhalf_s *dev, int cmd,
                            unsigned long arg);
#ifdef CONFIG_AUDIO_MULTI_SESSION
static int      aic26_reserve(FAR struct audio_lowerhalf_s *dev,
                              FAR void **session);
static int      aic26_release(FAR struct audio_lowerhalf_s *dev,
                              FAR void *session);
#else
static int      aic26_reserve(FAR struct audio_lowerhalf_s *dev);
static int      aic26_release(FAR struct audio_lowerhalf_s *dev);
#endif
static void     aic26_joinworker(FAR struct tlv320aic26_dev_s *priv);
static int      aic26_workerthread(int argc, FAR char *argv[]);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct audio_ops_s g_audioops =
{
  aic26_getcaps,       /* getcaps        */
  aic26_configure,     /* configure      */
  aic26_shutdown,      /* shutdown       */
  aic26_start,         /* start          */
#ifndef CONFIG_AUDIO_EXCLUDE_STOP
  aic26_stop,          /* stop           */
#endif
#ifndef CONFIG_AUDIO_EXCLUDE_PAUSE_RESUME
  aic26_pause,         /* pause          */
  aic26_resume,        /* resume         */
#endif
  NULL,                /* allocbuffer    */
  NULL,                /* freebuffer     */
  aic26_enqueuebuffer, /* enqueue_buffer */
  aic26_cancelbuffer,  /* cancel_buffer  */
  aic26_ioctl,         /* ioctl          */
  NULL,                /* read           */
  NULL,                /* write          */
  aic26_reserve,       /* reserve        */
  aic26_release        /* release        */
};

static const uint32_t g_aic26_fsref[] =
{
  48000, 44100
};

/* Twice the Fsref divider N for each ADCFS/DACFS code (Fs = Fsref / N) */

static const uint8_t g_aic26_fsdiv2[] =
{
  2, 3, 4, 6, 8, 10, 11, 12
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: aic26_transfer
 *
 * Description:
 *   Transfer a 16-bit command word followed by a 16-bit data word.  The
 *   codec only decodes command words sent after a falling edge of SS.
 *
 ****************************************************************************/

static void aic26_transfer(FAR struct tlv320aic26_dev_s *priv,
                           FAR const uint8_t *txbuffer,
                           FAR uint8_t *rxbuffer)
{
  FAR struct spi_dev_s *spi = priv->spi;

  SPI_LOCK(spi, true);
  SPI_SETMODE(spi, SPIDEV_MODE1);
  SPI_SETBITS(spi, 8);
  SPI_SETFREQUENCY(spi, priv->lower->frequency);

  SPI_SELECT(spi, priv->lower->devid, true);
  SPI_EXCHANGE(spi, txbuffer, rxbuffer, 4);
  SPI_SELECT(spi, priv->lower->devid, false);

  SPI_LOCK(spi, false);
}

/****************************************************************************
 * Name: aic26_writereg
 *
 * Description:
 *   Write the specified 16-bit register.
 *
 ****************************************************************************/

static void aic26_writereg(FAR struct tlv320aic26_dev_s *priv,
                           uint16_t regaddr, uint16_t regval)
{
  uint16_t cmd = regaddr << AIC26_CMD_REG_SHIFT;
  uint8_t txbuffer[4];
  uint8_t rxbuffer[4];

  txbuffer[0] = cmd >> 8;
  txbuffer[1] = cmd & 0xff;
  txbuffer[2] = regval >> 8;
  txbuffer[3] = regval & 0xff;

  aic26_transfer(priv, txbuffer, rxbuffer);
  audinfo("p%u/0x%02x <- 0x%04x\n", regaddr >> 6, regaddr & 0x3f, regval);
}

/****************************************************************************
 * Name: aic26_readreg
 *
 * Description:
 *   Read the specified 16-bit register.
 *
 ****************************************************************************/

static uint16_t aic26_readreg(FAR struct tlv320aic26_dev_s *priv,
                              uint16_t regaddr)
{
  uint16_t cmd = AIC26_CMD_READ | (regaddr << AIC26_CMD_REG_SHIFT);
  uint8_t txbuffer[4];
  uint8_t rxbuffer[4];

  txbuffer[0] = cmd >> 8;
  txbuffer[1] = cmd & 0xff;
  txbuffer[2] = 0;
  txbuffer[3] = 0;

  aic26_transfer(priv, txbuffer, rxbuffer);
  return ((uint16_t)rxbuffer[2] << 8) | rxbuffer[3];
}

/****************************************************************************
 * Name: aic26_getclocks
 *
 * Description:
 *   Find the PLL and sample rate divider settings that generate the
 *   requested sample rate from MCLK.  The codec runs from a reference rate
 *   Fsref of 44.1 kHz or 48 kHz and Fs = Fsref / N with
 *   N = 1, 1.5, 2, 3, 4, 5, 5.5 or 6.
 *
 *   PLL disabled: Fsref = MCLK / (128 x Q), Q = 2..17.
 *   PLL enabled:  Fsref = MCLK x K / (2048 x P), K = J.D, P = 1..8, with
 *                 4 <= J <= 55 and 2 MHz <= MCLK / P <= 20 MHz if D = 0,
 *                 4 <= J <= 11 and 10 MHz <= MCLK / P <= 20 MHz otherwise.
 *
 *   With the PLL enabled MCLK x K / P = 2048 x Fsref, which always lies
 *   within the required 80 MHz to 110 MHz range.
 *
 ****************************************************************************/

static int aic26_getclocks(uint32_t mclk, uint32_t samprate, bool adc,
                           FAR struct aic26_clocks_s *clk)
{
  uint32_t fsref;
  uint32_t k;
  uint32_t j;
  uint32_t d;
  uint32_t q;
  uint32_t p;
  unsigned int div;
  unsigned int i;

  if (mclk < AIC26_MCLK_MIN || mclk > AIC26_MCLK_MAX)
    {
      auderr("ERROR: MCLK %" PRIu32 " Hz out of range\n", mclk);
      return -EINVAL;
    }

  for (i = 0; i < nitems(g_aic26_fsref); i++)
    {
      fsref = g_aic26_fsref[i];

      for (div = 0; div < nitems(g_aic26_fsdiv2); div++)
        {
          if (samprate * g_aic26_fsdiv2[div] == 2 * fsref)
            {
              break;
            }
        }

      if (div >= nitems(g_aic26_fsdiv2))
        {
          continue;
        }

      clk->fsdiv    = div;
      clk->fsref44k = (fsref == 44100);

      /* Use the PLL bypass if MCLK is an integer multiple of 128 x Fsref.
       * The ADC does not allow odd Q values with N = 1.5 or 5.5.
       */

      q = mclk / (128 * fsref);
      if (mclk == q * 128 * fsref && q >= 2 && q <= 17 &&
          !(adc && (q & 1) != 0 &&
            (div == AIC26_FSDIV_1_5 || div == AIC26_FSDIV_5_5)))
        {
          clk->pll1 = AIC26_QVAL(q);
          clk->pll2 = 0;
          return OK;
        }

      /* Otherwise use the PLL.  K is rounded to four decimal places as in
       * the data sheet PLL programming table.
       */

      for (p = 1; p <= 8; p++)
        {
          k = (uint32_t)(((uint64_t)2048 * 10000 * p * fsref + mclk / 2) /
                         mclk);
          j = k / 10000;
          d = k % 10000;

          if (mclk > 20000000 * p ||
              mclk < (d == 0 ? 2000000 : 10000000) * p ||
              j < 4 || j > (d == 0 ? 55 : 11))
            {
              continue;
            }

          clk->pll1 = AIC26_PLLSEL | AIC26_PVAL(p) | AIC26_JVAL(j);
          clk->pll2 = AIC26_DVAL(d);
          return OK;
        }
    }

  auderr("ERROR: No clock settings for MCLK %" PRIu32 " Hz, Fs %" PRIu32
         " Hz\n", mclk, samprate);
  return -EINVAL;
}

/****************************************************************************
 * Name: aic26_seti2s
 *
 * Description:
 *   Configure the I2S interface for the current stream.
 *
 ****************************************************************************/

static int aic26_seti2s(FAR struct tlv320aic26_dev_s *priv)
{
  int ret;

  if (priv->capture)
    {
      ret = I2S_RXCHANNELS(priv->i2s, priv->nchannels);
      if (ret >= 0 || ret == -ENOTTY)
        {
          ret = I2S_RXDATAWIDTH(priv->i2s, priv->bpsamp);
        }

      if (ret >= 0 || ret == -ENOTTY)
        {
          ret = I2S_RXSAMPLERATE(priv->i2s, priv->samprate);
        }
    }
  else
    {
      ret = I2S_TXCHANNELS(priv->i2s, priv->nchannels);
      if (ret >= 0 || ret == -ENOTTY)
        {
          ret = I2S_TXDATAWIDTH(priv->i2s, priv->bpsamp);
        }

      if (ret >= 0 || ret == -ENOTTY)
        {
          ret = I2S_TXSAMPLERATE(priv->i2s, priv->samprate);
        }
    }

  return ret < 0 && ret != -ENOTTY ? ret : OK;
}

/****************************************************************************
 * Name: aic26_setstream
 *
 * Description:
 *   Configure the I2S interface and the codec for the current stream.
 *
 ****************************************************************************/

static int aic26_setstream(FAR struct tlv320aic26_dev_s *priv)
{
  FAR const struct tlv320aic26_lower_s *lower = priv->lower;
  struct aic26_clocks_s clk;
  uint16_t regval;
  uint32_t mclk;
  int ret;

  switch (priv->bpsamp)
    {
      case 16:
        regval = AIC26_WLEN_16;
        break;

      case 20:
        regval = AIC26_WLEN_20;
        break;

      case 24:
        regval = AIC26_WLEN_24;
        break;

      case 32:
        regval = AIC26_WLEN_32;
        break;

      default:
        auderr("ERROR: Unsupported bits per sample: %u\n", priv->bpsamp);
        return -ERANGE;
    }

  /* MCLK provided by the I2S controller may follow the sample rate */

  ret = aic26_seti2s(priv);
  if (ret < 0)
    {
      auderr("ERROR: I2S configuration failed: %d\n", ret);
      return ret;
    }

  mclk = lower->mclk;
  if (mclk == 0)
    {
      ret = I2S_GETMCLKFREQUENCY(priv->i2s);
      if (ret <= 0)
        {
          auderr("ERROR: Unknown MCLK frequency: %d\n", ret);
          return ret < 0 ? ret : -EINVAL;
        }

      mclk = ret;
    }

  ret = aic26_getclocks(mclk, priv->samprate, priv->capture, &clk);
  if (ret < 0)
    {
      return ret;
    }

  aic26_powerdown(priv);

  aic26_writereg(priv, AIC26_PLL2, clk.pll2);
  aic26_writereg(priv, AIC26_PLL1, clk.pll1);

  /* ADC and DAC run at the same rate so that LRCK is the common word
   * select and the PWD/ADWS pin keeps its hardware power-down function.
   */

  regval |= AIC26_ADCHPF_0045FS | AIC26_ADCIN(lower->adcin) |
            AIC26_DATFM_I2S | AIC26_DACFS(clk.fsdiv) |
            AIC26_ADCFS(clk.fsdiv);
  aic26_writereg(priv, AIC26_AUDIO_CTL1, regval);

  regval = AIC26_AGCNL_M60;
  if (clk.fsref44k)
    {
      regval |= AIC26_REFFS;
    }

  if (lower->master)
    {
      regval |= AIC26_SLVMS;
    }

  aic26_writereg(priv, AIC26_AUDIO_CTL3, regval);

  audinfo("MCLK %" PRIu32 " Hz Fs %" PRIu32 " Hz %u bits %u ch %s\n",
          mclk, priv->samprate, priv->bpsamp, priv->nchannels,
          priv->capture ? "capture" : "playback");
  return OK;
}

/****************************************************************************
 * Name: aic26_setgain
 *
 * Description:
 *   Apply the current volume, input gain and mute state.  The DAC volume
 *   maps {0..1000} linearly onto 0 dB..-63.5 dB of attenuation; zero
 *   mutes the output.  The ADC gain is controlled by the AGC; the input
 *   gain {0..1000} sets the maximum gain the AGC may apply, 0 dB..59.5 dB.
 *
 ****************************************************************************/

static void aic26_setgain(FAR struct tlv320aic26_dev_s *priv)
{
  bool mute = priv->mute || priv->paused;
  uint16_t regval = 0;
  uint16_t pga;

#ifndef CONFIG_AUDIO_EXCLUDE_VOLUME
  uint16_t atten;

  atten  = (uint32_t)(1000 - priv->volume) * AIC26_DAC_ATTEN_MAX / 1000;
  regval = AIC26_DALVL(atten) | AIC26_DARVL(atten);
  if (priv->volume == 0)
    {
      regval |= AIC26_DALMU | AIC26_DARMU;
    }
#endif

  if (mute)
    {
      regval |= AIC26_DALMU | AIC26_DARMU;
    }

  aic26_writereg(priv, AIC26_DAC_GAIN, regval);

  pga    = (uint32_t)priv->inpgain * AIC26_PGA_MAX / 1000;
  regval = aic26_readreg(priv, AIC26_AUDIO_CTL5) & ~AIC26_MAXAGCPGA_MASK;
  aic26_writereg(priv, AIC26_AUDIO_CTL5, regval | AIC26_MAXAGCPGA(pga));

  /* With the AGC enabled the ADC Gain register reads back the gain applied
   * by the AGC, so it is always written as a whole.
   */

  regval = AIC26_AGCTG_M12 | AIC26_AGCTC_8_100 | AIC26_AGCEN;
  if (mute)
    {
      regval |= AIC26_ADMUT;
    }

  aic26_writereg(priv, AIC26_ADC_GAIN, regval);
}

/****************************************************************************
 * Name: aic26_powerup
 *
 * Description:
 *   Power up the converter used by the current stream.
 *
 ****************************************************************************/

static void aic26_powerup(FAR struct tlv320aic26_dev_s *priv)
{
  uint16_t regval = AIC26_ASTPWD;

  aic26_setgain(priv);

  if (!priv->lower->vgnd)
    {
      regval |= AIC26_VGPWDN;
    }

  if (priv->lower->hpdrive)
    {
      regval |= AIC26_DAODRC;
    }

  regval |= priv->capture ? AIC26_DAPWDN : AIC26_ADPWDN;
  aic26_writereg(priv, AIC26_POWER_CTL, regval);
}

/****************************************************************************
 * Name: aic26_powerdown
 *
 * Description:
 *   Power down the codec.  MCLK must keep running until the converter
 *   power-down flags are set.
 *
 ****************************************************************************/

static void aic26_powerdown(FAR struct tlv320aic26_dev_s *priv)
{
  uint16_t regval;
  unsigned int i;

  regval = aic26_readreg(priv, AIC26_POWER_CTL) & AIC26_POWER_CTL_RSTMASK;
  aic26_writereg(priv, AIC26_POWER_CTL,
                 regval | AIC26_DAPWDN | AIC26_ADPWDN);

  for (i = 0; i < AIC26_PWRDN_RETRIES; i++)
    {
      regval = aic26_readreg(priv, AIC26_POWER_CTL);
      if ((regval & (AIC26_DAPWDF | AIC26_ADPWDF)) ==
          (AIC26_DAPWDF | AIC26_ADPWDF))
        {
          break;
        }

      nxsig_usleep(AIC26_PWRDN_POLL_US);
    }

  if (i >= AIC26_PWRDN_RETRIES)
    {
      audwarn("WARNING: Converter power down timed out: 0x%04x\n", regval);
    }

  aic26_writereg(priv, AIC26_POWER_CTL, AIC26_POWER_CTL_RSTVAL);
}

/****************************************************************************
 * Name: aic26_getcaps
 *
 * Description:
 *   Get the audio device capabilities.
 *
 ****************************************************************************/

static int aic26_getcaps(FAR struct audio_lowerhalf_s *dev, int type,
                         FAR struct audio_caps_s *caps)
{
  DEBUGASSERT(caps && caps->ac_len >= sizeof(struct audio_caps_s));
  audinfo("type=%d ac_type=%d\n", type, caps->ac_type);

  caps->ac_format.hw  = 0;
  caps->ac_controls.w = 0;

  switch (caps->ac_type)
    {
      case AUDIO_TYPE_QUERY:
        caps->ac_channels = 2;

        if (caps->ac_subtype == AUDIO_TYPE_QUERY)
          {
            caps->ac_controls.b[0] = AUDIO_TYPE_OUTPUT | AUDIO_TYPE_INPUT |
                                     AUDIO_TYPE_FEATURE;
            caps->ac_format.hw     = 1 << (AUDIO_FMT_PCM - 1);
          }
        else
          {
            caps->ac_controls.b[0] = AUDIO_SUBFMT_END;
          }
        break;

      case AUDIO_TYPE_OUTPUT:
      case AUDIO_TYPE_INPUT:
        caps->ac_channels = caps->ac_type == AUDIO_TYPE_OUTPUT ? 2 : 1;

        if (caps->ac_subtype == AUDIO_TYPE_QUERY)
          {
            caps->ac_controls.hw[0] =
              AUDIO_SAMP_RATE_8K  | AUDIO_SAMP_RATE_11K |
              AUDIO_SAMP_RATE_12K | AUDIO_SAMP_RATE_16K |
              AUDIO_SAMP_RATE_22K | AUDIO_SAMP_RATE_24K |
              AUDIO_SAMP_RATE_32K | AUDIO_SAMP_RATE_44K |
              AUDIO_SAMP_RATE_48K;
          }
        break;

      case AUDIO_TYPE_FEATURE:
        if (caps->ac_subtype == AUDIO_FU_UNDEF)
          {
#ifndef CONFIG_AUDIO_EXCLUDE_VOLUME
            caps->ac_controls.b[0] = AUDIO_FU_VOLUME | AUDIO_FU_MUTE;
#else
            caps->ac_controls.b[0] = AUDIO_FU_MUTE;
#endif
            caps->ac_controls.b[1] = AUDIO_FU_INP_GAIN >> 8;
          }
        break;

      default:
        caps->ac_subtype  = 0;
        caps->ac_channels = 0;
        break;
    }

  return caps->ac_len;
}

/****************************************************************************
 * Name: aic26_configure
 *
 * Description:
 *   Configure the audio device for the specified mode of operation.
 *
 ****************************************************************************/

#ifdef CONFIG_AUDIO_MULTI_SESSION
static int aic26_configure(FAR struct audio_lowerhalf_s *dev,
                           FAR void *session,
                           FAR const struct audio_caps_s *caps)
#else
static int aic26_configure(FAR struct audio_lowerhalf_s *dev,
                           FAR const struct audio_caps_s *caps)
#endif
{
  FAR struct tlv320aic26_dev_s *priv = (FAR struct tlv320aic26_dev_s *)dev;
  int ret = OK;

  DEBUGASSERT(priv != NULL && caps != NULL);
  audinfo("ac_type: %d\n", caps->ac_type);

  switch (caps->ac_type)
    {
      case AUDIO_TYPE_FEATURE:
        switch (caps->ac_format.hw)
          {
#ifndef CONFIG_AUDIO_EXCLUDE_VOLUME
            case AUDIO_FU_VOLUME:
              if (caps->ac_controls.hw[0] > 1000)
                {
                  ret = -EDOM;
                  break;
                }

              priv->volume = caps->ac_controls.hw[0];
              aic26_setgain(priv);
              break;
#endif

            case AUDIO_FU_MUTE:
              priv->mute = caps->ac_controls.hw[0] != 0;
              aic26_setgain(priv);
              break;

            case AUDIO_FU_INP_GAIN:
              if (caps->ac_controls.hw[0] > 1000)
                {
                  ret = -EDOM;
                  break;
                }

              priv->inpgain = caps->ac_controls.hw[0];
              aic26_setgain(priv);
              break;

            default:
              auderr("ERROR: Unrecognized feature unit\n");
              ret = -ENOTTY;
              break;
          }
        break;

      case AUDIO_TYPE_OUTPUT:
      case AUDIO_TYPE_INPUT:
        audinfo("  Number of channels: %u\n", caps->ac_channels);
        audinfo("  Sample rate:        %u\n", caps->ac_controls.hw[0]);
        audinfo("  Sample width:       %u\n", caps->ac_controls.b[2]);

        /* The mono ADC sends the same sample in both I2S channels */

        if (caps->ac_channels != 1 && caps->ac_channels != 2)
          {
            auderr("ERROR: Unsupported number of channels: %u\n",
                   caps->ac_channels);
            ret = -ERANGE;
            break;
          }

        if (caps->ac_controls.hw[0] == 0 ||
            (caps->ac_controls.b[2] != 16 && caps->ac_controls.b[2] != 20 &&
             caps->ac_controls.b[2] != 24 && caps->ac_controls.b[2] != 32))
          {
            auderr("ERROR: Unsupported format: %u Hz %u bits\n",
                   caps->ac_controls.hw[0], caps->ac_controls.b[2]);
            ret = -ERANGE;
            break;
          }

        priv->samprate  = caps->ac_controls.hw[0];
        priv->nchannels = caps->ac_channels;
        priv->bpsamp    = caps->ac_controls.b[2];
        priv->capture   = caps->ac_type == AUDIO_TYPE_INPUT;

        ret = aic26_setstream(priv);
        break;

      case AUDIO_TYPE_PROCESSING:
        break;

      default:
        ret = -ENOTTY;
        break;
    }

  return ret;
}

/****************************************************************************
 * Name: aic26_shutdown
 *
 * Description:
 *   Shutdown the codec.
 *
 ****************************************************************************/

static int aic26_shutdown(FAR struct audio_lowerhalf_s *dev)
{
  FAR struct tlv320aic26_dev_s *priv = (FAR struct tlv320aic26_dev_s *)dev;

  DEBUGASSERT(priv != NULL);

  aic26_writereg(priv, AIC26_RESET, AIC26_RESET_ALL);
  return OK;
}

/****************************************************************************
 * Name: aic26_processdone
 *
 * Description:
 *   I2S transfer complete callback.
 *
 ****************************************************************************/

static void aic26_processdone(FAR struct i2s_dev_s *i2s,
                              FAR struct ap_buffer_s *apb, FAR void *arg,
                              int result)
{
  FAR struct tlv320aic26_dev_s *priv = (FAR struct tlv320aic26_dev_s *)arg;
  struct audio_msg_s msg;
  irqstate_t flags;
  int ret;

  DEBUGASSERT(i2s && priv && priv->running && apb);
  audinfo("apb=%p inflight=%d result=%d\n", apb, priv->inflight, result);

  flags = enter_critical_section();
  dq_addlast((FAR dq_entry_t *)apb, &priv->doneq);

  DEBUGASSERT(priv->inflight > 0);
  priv->inflight--;
  leave_critical_section(flags);

  msg.msg_id = AUDIO_MSG_COMPLETE;
  ret = file_mq_send(&priv->mq, (FAR const char *)&msg, sizeof(msg),
                     CONFIG_TLV320AIC26_MSG_PRIO);
  if (ret < 0)
    {
      auderr("ERROR: file_mq_send failed: %d\n", ret);
    }
}

/****************************************************************************
 * Name: aic26_returnbuffer
 *
 * Description:
 *   Return an audio buffer to the upper half.
 *
 ****************************************************************************/

static void aic26_returnbuffer(FAR struct tlv320aic26_dev_s *priv,
                               FAR struct ap_buffer_s *apb, int result)
{
  audinfo("Returning: apb=%p curbyte=%d nbytes=%d flags=%04x\n",
          apb, apb->curbyte, apb->nbytes, apb->flags);

  if ((apb->flags & AUDIO_APB_FINAL) != 0)
    {
      priv->terminating = true;
    }

  apb_free(apb);

#ifdef CONFIG_AUDIO_MULTI_SESSION
  priv->dev.upper(priv->dev.priv, AUDIO_CALLBACK_DEQUEUE, apb, result, NULL);
#else
  priv->dev.upper(priv->dev.priv, AUDIO_CALLBACK_DEQUEUE, apb, result);
#endif
}

/****************************************************************************
 * Name: aic26_returnbuffers
 *
 * Description:
 *   Return all buffers in the done queue to the upper half.
 *
 ****************************************************************************/

static void aic26_returnbuffers(FAR struct tlv320aic26_dev_s *priv)
{
  FAR struct ap_buffer_s *apb;
  irqstate_t flags;

  flags = enter_critical_section();
  while ((apb = (FAR struct ap_buffer_s *)dq_remfirst(&priv->doneq)) !=
         NULL)
    {
      leave_critical_section(flags);
      aic26_returnbuffer(priv, apb, OK);
      flags = enter_critical_section();
    }

  leave_critical_section(flags);
}

/****************************************************************************
 * Name: aic26_processbegin
 *
 * Description:
 *   Hand pending buffers to the I2S driver.
 *
 ****************************************************************************/

static int aic26_processbegin(FAR struct tlv320aic26_dev_s *priv)
{
  FAR struct ap_buffer_s *apb;
  irqstate_t flags;
  uint32_t timeout;
  uint32_t nbytes;
  int ret;

  ret = nxmutex_lock(&priv->pendlock);
  if (ret < 0)
    {
      return ret;
    }

  while (priv->inflight < CONFIG_TLV320AIC26_INFLIGHT &&
         dq_peek(&priv->pendq) != NULL && !priv->paused &&
         !priv->terminating)
    {
      apb = (FAR struct ap_buffer_s *)dq_remfirst(&priv->pendq);

      flags = enter_critical_section();
      priv->inflight++;
      leave_critical_section(flags);

      /* Allow twice the expected transfer time:
       *
       *   2 * 1000 * 8 * nbytes / (bpsamp * nchannels * samprate) ms
       *
       * with 16000 approximated by (1 << 14).
       */

      nbytes  = priv->capture ? apb->nmaxbytes : apb->nbytes - apb->curbyte;
      timeout = MSEC2TICK((uint32_t)(((uint64_t)nbytes << 14) /
                                     (priv->samprate * priv->bpsamp *
                                      priv->nchannels)));

      if (priv->capture)
        {
          ret = I2S_RECEIVE(priv->i2s, apb, aic26_processdone, priv,
                            timeout);
        }
      else
        {
          ret = I2S_SEND(priv->i2s, apb, aic26_processdone, priv, timeout);
        }

      if (ret < 0)
        {
          auderr("ERROR: I2S transfer failed: %d\n", ret);

          flags = enter_critical_section();
          priv->inflight--;
          leave_critical_section(flags);

          aic26_returnbuffer(priv, apb, ret);
          break;
        }
    }

  nxmutex_unlock(&priv->pendlock);
  return ret;
}

/****************************************************************************
 * Name: aic26_start
 *
 * Description:
 *   Start the configured operation.
 *
 ****************************************************************************/

#ifdef CONFIG_AUDIO_MULTI_SESSION
static int aic26_start(FAR struct audio_lowerhalf_s *dev, FAR void *session)
#else
static int aic26_start(FAR struct audio_lowerhalf_s *dev)
#endif
{
  FAR struct tlv320aic26_dev_s *priv = (FAR struct tlv320aic26_dev_s *)dev;
  struct mq_attr attr;
  FAR char *argv[2];
  char arg1[32];
  int ret;

  audinfo("Entry\n");

  snprintf(priv->mqname, sizeof(priv->mqname), "/tmp/%" PRIXPTR,
           (uintptr_t)priv);

  attr.mq_maxmsg  = 16;
  attr.mq_msgsize = sizeof(struct audio_msg_s);
  attr.mq_curmsgs = 0;
  attr.mq_flags   = 0;

  ret = file_mq_open(&priv->mq, priv->mqname, O_RDWR | O_CREAT, 0644,
                     &attr);
  if (ret < 0)
    {
      auderr("ERROR: Couldn't allocate message queue: %d\n", ret);
      return ret;
    }

  aic26_joinworker(priv);
  aic26_powerup(priv);

  snprintf(arg1, sizeof(arg1), "%p", priv);
  argv[0] = arg1;
  argv[1] = NULL;

  ret = kthread_create("tlv320aic26", SCHED_PRIORITY_MAX - 3,
                       CONFIG_TLV320AIC26_WORKER_STACKSIZE,
                       aic26_workerthread, argv);
  if (ret < 0)
    {
      auderr("ERROR: kthread_create failed: %d\n", ret);
      aic26_powerdown(priv);
      file_mq_close(&priv->mq);
      file_mq_unlink(priv->mqname);
      return ret;
    }

  priv->pid = ret;
  return OK;
}

/****************************************************************************
 * Name: aic26_stop
 *
 * Description:
 *   Stop the configured operation.
 *
 ****************************************************************************/

#ifndef CONFIG_AUDIO_EXCLUDE_STOP
#ifdef CONFIG_AUDIO_MULTI_SESSION
static int aic26_stop(FAR struct audio_lowerhalf_s *dev, FAR void *session)
#else
static int aic26_stop(FAR struct audio_lowerhalf_s *dev)
#endif
{
  FAR struct tlv320aic26_dev_s *priv = (FAR struct tlv320aic26_dev_s *)dev;
  struct audio_msg_s term_msg;

  term_msg.msg_id = AUDIO_MSG_STOP;
  term_msg.u.data = 0;
  file_mq_send(&priv->mq, (FAR const char *)&term_msg, sizeof(term_msg),
               CONFIG_TLV320AIC26_MSG_PRIO);

  aic26_joinworker(priv);
  return OK;
}
#endif

/****************************************************************************
 * Name: aic26_pause
 *
 * Description:
 *   Pause the stream.
 *
 ****************************************************************************/

#ifndef CONFIG_AUDIO_EXCLUDE_PAUSE_RESUME
#ifdef CONFIG_AUDIO_MULTI_SESSION
static int aic26_pause(FAR struct audio_lowerhalf_s *dev, FAR void *session)
#else
static int aic26_pause(FAR struct audio_lowerhalf_s *dev)
#endif
{
  FAR struct tlv320aic26_dev_s *priv = (FAR struct tlv320aic26_dev_s *)dev;

  if (priv->running && !priv->paused)
    {
      priv->paused = true;
      aic26_setgain(priv);
    }

  return OK;
}

/****************************************************************************
 * Name: aic26_resume
 *
 * Description:
 *   Resume a paused stream.
 *
 ****************************************************************************/

#ifdef CONFIG_AUDIO_MULTI_SESSION
static int aic26_resume(FAR struct audio_lowerhalf_s *dev, FAR void *session)
#else
static int aic26_resume(FAR struct audio_lowerhalf_s *dev)
#endif
{
  FAR struct tlv320aic26_dev_s *priv = (FAR struct tlv320aic26_dev_s *)dev;

  if (priv->running && priv->paused)
    {
      priv->paused = false;
      aic26_setgain(priv);
      aic26_processbegin(priv);
    }

  return OK;
}
#endif /* CONFIG_AUDIO_EXCLUDE_PAUSE_RESUME */

/****************************************************************************
 * Name: aic26_enqueuebuffer
 *
 * Description:
 *   Enqueue an audio pipeline buffer for playback or capture.
 *
 ****************************************************************************/

static int aic26_enqueuebuffer(FAR struct audio_lowerhalf_s *dev,
                               FAR struct ap_buffer_s *apb)
{
  FAR struct tlv320aic26_dev_s *priv = (FAR struct tlv320aic26_dev_s *)dev;
  struct audio_msg_s msg;
  int ret;

  audinfo("Enqueueing: apb=%p curbyte=%d nbytes=%d flags=%04x\n",
          apb, apb->curbyte, apb->nbytes, apb->flags);

  ret = nxmutex_lock(&priv->pendlock);
  if (ret < 0)
    {
      return ret;
    }

  apb_reference(apb);
  dq_addlast(&apb->dq_entry, &priv->pendq);
  nxmutex_unlock(&priv->pendlock);

  ret = OK;
  if (priv->mq.f_inode != NULL)
    {
      msg.msg_id = AUDIO_MSG_ENQUEUE;
      msg.u.data = 0;

      ret = file_mq_send(&priv->mq, (FAR const char *)&msg, sizeof(msg),
                         CONFIG_TLV320AIC26_MSG_PRIO);
      if (ret < 0)
        {
          auderr("ERROR: file_mq_send failed: %d\n", ret);
        }
    }

  return ret;
}

/****************************************************************************
 * Name: aic26_cancelbuffer
 *
 * Description:
 *   Called when an enqueued buffer is being cancelled.
 *
 ****************************************************************************/

static int aic26_cancelbuffer(FAR struct audio_lowerhalf_s *dev,
                              FAR struct ap_buffer_s *apb)
{
  audinfo("apb=%p\n", apb);
  return OK;
}

/****************************************************************************
 * Name: aic26_ioctl
 *
 * Description:
 *   Perform a device ioctl.
 *
 ****************************************************************************/

static int aic26_ioctl(FAR struct audio_lowerhalf_s *dev, int cmd,
                       unsigned long arg)
{
  FAR struct tlv320aic26_dev_s *priv = (FAR struct tlv320aic26_dev_s *)dev;
#ifdef CONFIG_AUDIO_DRIVER_SPECIFIC_BUFFERS
  FAR struct ap_buffer_info_s *bufinfo;
#endif
  int ret = OK;

  switch (cmd)
    {
      case AUDIOIOC_HWRESET:
        aic26_writereg(priv, AIC26_RESET, AIC26_RESET_ALL);
        break;

#ifdef CONFIG_AUDIO_DRIVER_SPECIFIC_BUFFERS
      case AUDIOIOC_GETBUFFERINFO:
        bufinfo              = (FAR struct ap_buffer_info_s *)arg;
        bufinfo->buffer_size = CONFIG_TLV320AIC26_BUFFER_SIZE;
        bufinfo->nbuffers    = CONFIG_TLV320AIC26_NUM_BUFFERS;
        break;
#endif

      default:
        audinfo("Unhandled ioctl: %d\n", cmd);
        ret = -ENOTTY;
        break;
    }

  return ret;
}

/****************************************************************************
 * Name: aic26_reserve
 *
 * Description:
 *   Reserve the session (the only one we have).
 *
 ****************************************************************************/

#ifdef CONFIG_AUDIO_MULTI_SESSION
static int aic26_reserve(FAR struct audio_lowerhalf_s *dev,
                         FAR void **session)
#else
static int aic26_reserve(FAR struct audio_lowerhalf_s *dev)
#endif
{
  FAR struct tlv320aic26_dev_s *priv = (FAR struct tlv320aic26_dev_s *)dev;
  int ret;

  ret = nxmutex_lock(&priv->pendlock);
  if (ret < 0)
    {
      return ret;
    }

  if (priv->reserved)
    {
      ret = -EBUSY;
    }
  else
    {
#ifdef CONFIG_AUDIO_MULTI_SESSION
      *session          = NULL;
#endif
      priv->inflight    = 0;
      priv->running     = false;
      priv->paused      = false;
      priv->terminating = false;
      priv->reserved    = true;
    }

  nxmutex_unlock(&priv->pendlock);
  return ret;
}

/****************************************************************************
 * Name: aic26_release
 *
 * Description:
 *   Release the session.
 *
 ****************************************************************************/

#ifdef CONFIG_AUDIO_MULTI_SESSION
static int aic26_release(FAR struct audio_lowerhalf_s *dev,
                         FAR void *session)
#else
static int aic26_release(FAR struct audio_lowerhalf_s *dev)
#endif
{
  FAR struct tlv320aic26_dev_s *priv = (FAR struct tlv320aic26_dev_s *)dev;
  FAR struct ap_buffer_s *apb;
  int ret;

  aic26_joinworker(priv);

  ret = nxmutex_lock(&priv->pendlock);
  if (ret < 0)
    {
      return ret;
    }

  while ((apb = (FAR struct ap_buffer_s *)dq_remfirst(&priv->pendq)) !=
         NULL)
    {
      apb_free(apb);
    }

  priv->reserved = false;
  nxmutex_unlock(&priv->pendlock);
  return OK;
}

/****************************************************************************
 * Name: aic26_joinworker
 *
 * Description:
 *   Wait for the worker thread of the previous stream to exit.
 *
 ****************************************************************************/

static void aic26_joinworker(FAR struct tlv320aic26_dev_s *priv)
{
  if (priv->pid > 0)
    {
      nxsem_wait_uninterruptible(&priv->exitsem);
      priv->pid = 0;
    }
}

/****************************************************************************
 * Name: aic26_workerthread
 *
 * Description:
 *   Feed the buffers to I2S and keep the stream going.
 *
 ****************************************************************************/

static int aic26_workerthread(int argc, FAR char *argv[])
{
  FAR struct tlv320aic26_dev_s *priv =
    (FAR struct tlv320aic26_dev_s *)((uintptr_t)strtoul(argv[1], NULL, 16));
  FAR struct ap_buffer_s *apb;
  struct audio_msg_s msg;
  unsigned int prio;
  ssize_t msglen;

  audinfo("Entry\n");

  priv->terminating = false;
  priv->running     = true;

  for (; ; )
    {
      aic26_processbegin(priv);

      if (priv->terminating && priv->inflight == 0)
        {
          break;
        }

      msglen = file_mq_receive(&priv->mq, (FAR char *)&msg, sizeof(msg),
                               &prio);
      if (msglen < (ssize_t)sizeof(struct audio_msg_s))
        {
          auderr("ERROR: Message too small: %zd\n", msglen);
          continue;
        }

      switch (msg.msg_id)
        {
          case AUDIO_MSG_DATA_REQUEST:
          case AUDIO_MSG_ENQUEUE:
            break;

#ifndef CONFIG_AUDIO_EXCLUDE_STOP
          case AUDIO_MSG_STOP:
            priv->terminating = true;
            break;
#endif

          case AUDIO_MSG_COMPLETE:
            aic26_returnbuffers(priv);
            break;

          default:
            auderr("ERROR: Ignoring message ID %d\n", msg.msg_id);
            break;
        }
    }

  priv->running = false;
  aic26_powerdown(priv);

  nxmutex_lock(&priv->pendlock);
  while ((apb = (FAR struct ap_buffer_s *)dq_remfirst(&priv->pendq)) !=
         NULL)
    {
      aic26_returnbuffer(priv, apb, OK);
    }

  nxmutex_unlock(&priv->pendlock);
  aic26_returnbuffers(priv);

  file_mq_close(&priv->mq);
  file_mq_unlink(priv->mqname);

#ifdef CONFIG_AUDIO_MULTI_SESSION
  priv->dev.upper(priv->dev.priv, AUDIO_CALLBACK_COMPLETE, NULL, OK, NULL);
#else
  priv->dev.upper(priv->dev.priv, AUDIO_CALLBACK_COMPLETE, NULL, OK);
#endif

  audinfo("Exit\n");
  nxsem_post(&priv->exitsem);
  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: tlv320aic26_initialize
 *
 * Description:
 *   Initialize the TLV320AIC26 codec.  The codec registers are controlled
 *   over SPI and the audio data is streamed over I2S.  The board is
 *   responsible for releasing the RESET pin and for holding the PWD/ADWS
 *   pin high before calling this function.
 *
 * Input Parameters:
 *   spi   - An instance of the SPI interface used to control the codec
 *   i2s   - An instance of the I2S interface used for the audio data
 *   lower - Persistent board configuration data
 *
 * Returned Value:
 *   A new lower half audio interface for the TLV320AIC26 on success; NULL
 *   on failure.
 *
 ****************************************************************************/

FAR struct audio_lowerhalf_s *
tlv320aic26_initialize(FAR struct spi_dev_s *spi,
                       FAR struct i2s_dev_s *i2s,
                       FAR const struct tlv320aic26_lower_s *lower)
{
  FAR struct tlv320aic26_dev_s *priv;
  uint16_t regval;

  DEBUGASSERT(spi != NULL && i2s != NULL && lower != NULL &&
              lower->adcin <= TLV320AIC26_ADCIN_DIFF);

  priv = kmm_zalloc(sizeof(struct tlv320aic26_dev_s));
  if (priv == NULL)
    {
      auderr("ERROR: Failed to allocate the device structure\n");
      return NULL;
    }

  priv->dev.ops   = &g_audioops;
  priv->lower     = lower;
  priv->spi       = spi;
  priv->i2s       = i2s;
  priv->samprate  = AIC26_DEFAULT_SAMPRATE;
  priv->nchannels = AIC26_DEFAULT_NCHANNELS;
  priv->bpsamp    = AIC26_DEFAULT_BPSAMP;
#ifndef CONFIG_AUDIO_EXCLUDE_VOLUME
  priv->volume    = CONFIG_TLV320AIC26_INITVOLUME;
#endif
  priv->inpgain   = CONFIG_TLV320AIC26_INITINPGAIN;

  nxmutex_init(&priv->pendlock);
  nxsem_init(&priv->exitsem, 0, 0);
  dq_init(&priv->pendq);
  dq_init(&priv->doneq);

  aic26_writereg(priv, AIC26_RESET, AIC26_RESET_ALL);

  regval = aic26_readreg(priv, AIC26_POWER_CTL);
  if ((regval & AIC26_POWER_CTL_RSTMASK) != AIC26_POWER_CTL_RSTVAL)
    {
      auderr("ERROR: No TLV320AIC26 found (0x%04x)\n", regval);
      nxmutex_destroy(&priv->pendlock);
      nxsem_destroy(&priv->exitsem);
      kmm_free(priv);
      return NULL;
    }

  return &priv->dev;
}
