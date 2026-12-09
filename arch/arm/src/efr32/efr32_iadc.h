/****************************************************************************
 * arch/arm/src/efr32/efr32_iadc.h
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

#ifndef __ARCH_ARM_SRC_EFR32_EFR32_IADC_H
#define __ARCH_ARM_SRC_EFR32_EFR32_IADC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>

#include <nuttx/analog/adc.h>

#include "hardware/efr32_iadc.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Most channels in one scan: one per entry of the scan data FIFO, so that
 * a scan never overflows it.
 */

#define EFR32_IADC_MAXCHANNELS     EFR32_IADC_FIFODEPTH

/* Inputs of a channel (struct efr32_iadc_chan_s) */

#define EFR32_IADC_INPUT(port, pin) ((uint8_t)(((port) << 4) | (pin)))

#define EFR32_IADC_GND             EFR32_IADC_INPUT(IADC_PORT_GND, 0)
#define EFR32_IADC_PA(n)           EFR32_IADC_INPUT(IADC_PORT_PORTA, n)
#define EFR32_IADC_PB(n)           EFR32_IADC_INPUT(IADC_PORT_PORTB, n)
#define EFR32_IADC_PC(n)           EFR32_IADC_INPUT(IADC_PORT_PORTC, n)
#define EFR32_IADC_PD(n)           EFR32_IADC_INPUT(IADC_PORT_PORTD, n)

/* Internal inputs, positive input only.  AVDD, IOVDD and DVDD are divided
 * by 4 before conversion.
 */

#define EFR32_IADC_AVDD            EFR32_IADC_INPUT(IADC_PORT_SUPPLY, \
                                                    IADC_SUPPLY_AVDD)
#define EFR32_IADC_IOVDD           EFR32_IADC_INPUT(IADC_PORT_SUPPLY, \
                                                    IADC_SUPPLY_IOVDD)
#define EFR32_IADC_VSS             EFR32_IADC_INPUT(IADC_PORT_SUPPLY, \
                                                    IADC_SUPPLY_VSS)
#define EFR32_IADC_DVDD            EFR32_IADC_INPUT(IADC_PORT_SUPPLY, \
                                                    IADC_SUPPLY_DVDD)
#define EFR32_IADC_DECOUPLE        EFR32_IADC_INPUT(IADC_PORT_SUPPLY, \
                                                    IADC_SUPPLY_DECOUPLE)

#ifndef __ASSEMBLY__

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* One ADC channel: a single-ended input (neg = EFR32_IADC_GND) or a
 * differential pair.  A differential pair takes one even and one odd pin
 * (an internal input counts as even).
 */

struct efr32_iadc_chan_s
{
  uint8_t pos;                     /* Positive input, EFR32_IADC_* */
  uint8_t neg;                     /* Negative input, EFR32_IADC_* */
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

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
                      int nchannels);

#ifdef __cplusplus
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_EFR32_EFR32_IADC_H */
