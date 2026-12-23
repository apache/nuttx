/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_trigsel.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_TRIGSEL_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_TRIGSEL_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The trigger selection controller (TRIGSEL) routes one trigger source to
 * each trigger input (target) of the peripherals.  A target is a byte
 * address: its register is the target with the two low bits cleared and
 * its 8-bit input selection field is at byte (target & 3) of the register.
 * Bit 31 of every register locks it until the next reset.
 */

/* Register addresses *******************************************************/

#define GD32H7_TRIGSEL_REG(t)          (GD32H7_TRIGSEL_BASE + ((t) & ~3))

/* Register bit definitions *************************************************/

#define TRIGSEL_INSEL_SHIFT(t)         (((t) & 3) << 3)
#define TRIGSEL_INSEL_MASK(t)          (0xff << TRIGSEL_INSEL_SHIFT(t))
#define TRIGSEL_TARGET_LK              (1u << 31) /* Register lock */

/* Trigger targets (outputs of TRIGSEL) *************************************/

#define TRIGSEL_OUTPUT_ADC0_ROUTRG     0x10  /* ADC0 routine sequence */
#define TRIGSEL_OUTPUT_ADC0_INSTRG     0x11  /* ADC0 inserted sequence */
#define TRIGSEL_OUTPUT_ADC1_ROUTRG     0x14  /* ADC1 routine sequence */
#define TRIGSEL_OUTPUT_ADC1_INSTRG     0x15  /* ADC1 inserted sequence */
#define TRIGSEL_OUTPUT_ADC2_ROUTRG     0x18  /* ADC2 routine sequence */
#define TRIGSEL_OUTPUT_ADC2_INSTRG     0x19  /* ADC2 inserted sequence */
#define TRIGSEL_OUTPUT_DAC0_OUT0_EXTRG 0x1c  /* DAC0 OUT0 trigger */
#define TRIGSEL_OUTPUT_DAC0_OUT1_EXTRG 0x20  /* DAC0 OUT1 trigger */
#define TRIGSEL_OUTPUT_EDOUT_TRG       0x84  /* EDOUT update period */
#define TRIGSEL_OUTPUT_RDCM_NCO        0xd4  /* RDCM NCO (H77x/78x) */
#define TRIGSEL_OUTPUT_RDCM_TS         0xd5  /* RDCM timestamp capture */
#define TRIGSEL_OUTPUT_RDCM_MAINCAL    0xd6  /* RDCM main chain */

/* Trigger sources (inputs of TRIGSEL) **************************************/

#define TRIGSEL_INPUT_TIMER0_TRGO0     0x11  /* TIMER0 TRGO0 */
#define TRIGSEL_INPUT_TIMER1_TRGO0     0x25  /* TIMER1 TRGO0 */
#define TRIGSEL_INPUT_TIMER2_TRGO0     0x2b  /* TIMER2 TRGO0 */
#define TRIGSEL_INPUT_TIMER3_TRGO0     0x31  /* TIMER3 TRGO0 */
#define TRIGSEL_INPUT_TIMER4_TRGO0     0x37  /* TIMER4 TRGO0 */
#define TRIGSEL_INPUT_TIMER5_TRGO0     0x3d  /* TIMER5 TRGO0 */
#define TRIGSEL_INPUT_TIMER6_TRGO0     0x3e  /* TIMER6 TRGO0 */
#define TRIGSEL_INPUT_TIMER7_TRGO0     0x3f  /* TIMER7 TRGO0 */

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_TRIGSEL_H */
