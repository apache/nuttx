/****************************************************************************
 * arch/arm/src/n32h7/n32_bkpreg.h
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

#ifndef __ARCH_ARM_SRC_N32H7_N32_BKPREG_H
#define __ARCH_ARM_SRC_N32H7_N32_BKPREG_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* RTC_BKP1 .. RTC_BKP32 */

#define N32_BKPREG_COUNT 32

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/* The backup registers belong to the battery-backed domain of the RTC: they
 * keep their value over every reset while the chip is powered, and lose it
 * with the power. The calendar and a clock source of the RTC are not needed
 * for them. reg counts from 1.
 */

#if defined(__cplusplus)
extern "C"
{
#endif

uint32_t n32_bkpreg_read(unsigned reg);
void n32_bkpreg_write(unsigned reg, uint32_t value);

#if defined(__cplusplus)
}
#endif

#endif /* __ARCH_ARM_SRC_N32H7_N32_BKPREG_H */
