/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_dac.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_DAC_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_DAC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <nuttx/analog/dac.h>

#include "chip.h"
#include "hardware/gd32h7_dac.h"

#ifndef __ASSEMBLY__

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_dac_initialize
 *
 * Description:
 *   Initialize DAC0.  One device serves the enabled outputs: the channel of
 *   each message selects OUT0 (PA4) or OUT1 (PA5).  The data is 12-bit,
 *   right aligned.  The output follows the data one APB clock after the
 *   write or, with CONFIG_GD32H7_DAC_TIMTRIG, on the next period of the
 *   trigger timer.
 *
 * Returned Value:
 *   A valid DAC device structure reference on success; NULL on failure.
 *
 ****************************************************************************/

struct dac_dev_s *gd32_dac_initialize(void);

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_DAC_H */
