/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_adc.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_ADC_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_ADC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>

#include <nuttx/analog/adc.h>

#include "chip.h"
#include "hardware/gd32h7_adc.h"

#ifndef __ASSEMBLY__

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_adc_initialize
 *
 * Description:
 *   Initialize one ADC for the routine sequence given by chanlist.  The
 *   conversions are started by software (ANIOC_TRIGGER) or by a timer and
 *   each converted value is passed to the upper half driver.  The board
 *   must configure the pins of the channels as analog inputs before the
 *   device is opened.  The internal channels (ADCn_CHANNEL_* in
 *   hardware/gd32h7_adc.h) need no pin; the driver connects them while
 *   the device is open.
 *
 * Input Parameters:
 *   intf      - The ADC number: 0, 1 or 2
 *   chanlist  - The channels (0..20, or 0..21 on the GD32H77x/78x) to
 *               convert, in sequence order
 *   nchannels - Number of entries of chanlist (1..16)
 *
 * Returned Value:
 *   A valid ADC device structure reference on success; NULL on failure.
 *
 ****************************************************************************/

struct adc_dev_s *gd32_adc_initialize(int intf, const uint8_t *chanlist,
                                      int nchannels);

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_ADC_H */
