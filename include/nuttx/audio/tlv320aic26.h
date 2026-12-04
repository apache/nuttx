/****************************************************************************
 * include/nuttx/audio/tlv320aic26.h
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

#ifndef __INCLUDE_NUTTX_AUDIO_TLV320AIC26_H
#define __INCLUDE_NUTTX_AUDIO_TLV320AIC26_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stdint.h>

#ifdef CONFIG_AUDIO_TLV320AIC26

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Audio ADC input selection (struct tlv320aic26_lower_s adcin field) */

#define TLV320AIC26_ADCIN_MIC   0 /* Single-ended MICIN */
#define TLV320AIC26_ADCIN_AUX   1 /* Single-ended AUX */
#define TLV320AIC26_ADCIN_DIFF  2 /* Differential MICIN/AUX */

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* A reference to a structure of this type must be passed to the TLV320AIC26
 * driver.  This structure describes how the codec is wired on the board.
 *
 * Memory for this structure is provided by the caller.  It is not copied
 * by the driver and is presumed to persist while the driver is active.
 */

struct tlv320aic26_lower_s
{
  /* SPI control port characterization */

  uint32_t frequency;  /* SPI frequency (Hz) */
  uint32_t devid;      /* SPI device ID, e.g. SPIDEV_AUDIO_CTRL(0) */

  /* Clocking.  The codec always requires an MCLK input while the audio ADC
   * or DAC is in use.  If mclk is zero, the frequency is read from the I2S
   * driver (I2S_GETMCLKFREQUENCY) after the stream has been configured.
   */

  uint32_t mclk;       /* MCLK frequency (Hz) or zero */
  bool     master;     /* true: the codec drives BCLK and LRCK */

  /* Analog configuration */

  uint8_t  adcin;      /* Audio ADC input: TLV320AIC26_ADCIN_* */
  bool     hpdrive;    /* true: high-power output drivers (16 ohm loads) */
  bool     vgnd;       /* true: capless output, VGND amplifier powered */
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

struct spi_dev_s;
struct i2s_dev_s;
struct audio_lowerhalf_s;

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
                       FAR const struct tlv320aic26_lower_s *lower);

#ifdef __cplusplus
}
#endif

#endif /* CONFIG_AUDIO_TLV320AIC26 */
#endif /* __INCLUDE_NUTTX_AUDIO_TLV320AIC26_H */
