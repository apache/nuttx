/****************************************************************************
 * arch/arm/src/um324xf/hardware/um324xf_gpio.h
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

#ifndef __ARCH_ARM_SRC_UM324XF_HARDWARE_UM324XF_GPIO_H
#define __ARCH_ARM_SRC_UM324XF_HARDWARE_UM324XF_GPIO_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "hardware/um324xf_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* GPIO Port Indices (0..4 = PA..PE, 5 = PH in driver table, HW code 7) *****/

#define UM324XF_GPIO_PORTA          0
#define UM324XF_GPIO_PORTB          1
#define UM324XF_GPIO_PORTC          2
#define UM324XF_GPIO_PORTD          3
#define UM324XF_GPIO_PORTE          4
#define UM324XF_GPIO_PORTH          5

/* GPIO Register Offsets ****************************************************/

#define UM324XF_GPIO_MODE_OFFSET    0x0000 /* 2 bits/pin: 0=In,1=Out,2=AF,3=Analog */
#define UM324XF_GPIO_SET_OFFSET     0x0004 /* Write-only atomic bit set */
#define UM324XF_GPIO_CLR_OFFSET     0x0008 /* Write-only atomic bit clear */
#define UM324XF_GPIO_ODATA_OFFSET   0x000c /* Output data register */
#define UM324XF_GPIO_IDATA_OFFSET   0x0010 /* Input data register */
#define UM324XF_GPIO_IEN_OFFSET     0x0014 /* Per-pin interrupt enable */
#define UM324XF_GPIO_IS_OFFSET      0x0018 /* 0=Edge, 1=Level */
#define UM324XF_GPIO_IBE_OFFSET     0x001c /* 1=Both edges */
#define UM324XF_GPIO_IEV_OFFSET     0x0020 /* 0=Falling/Low, 1=Rising/High */
#define UM324XF_GPIO_IC_OFFSET      0x0024 /* Write-only interrupt clear */
#define UM324XF_GPIO_RIS_OFFSET     0x0028 /* Raw interrupt status */
#define UM324XF_GPIO_MIS_OFFSET     0x002c /* Masked interrupt status */
#define UM324XF_GPIO_DBEN_OFFSET    0x0030 /* Debounce enable (one pin/port) */
#define UM324XF_GPIO_DBL_OFFSET     0x0034 /* Debounce length */
#define UM324XF_GPIO_LOCK_OFFSET    0x0038 /* Pin config lock until reset */
#define UM324XF_GPIO_IM_OFFSET      0x003c /* Input buffer: 0=CMOS, 1=Schmitt */
#define UM324XF_GPIO_PULL_OFFSET    0x0040 /* [15:0]=PS (1=Up,0=Down), [31:16]=PE */
#define UM324XF_GPIO_SR_OFFSET      0x0048 /* Slew rate: 0=High, 1=Low */
#define UM324XF_GPIO_DS_OFFSET      0x004c /* 2 bits/pin drive: 0=2,1=4,2=8,3=12mA */
#define UM324XF_GPIO_AFL_OFFSET     0x0050 /* 4 bits/pin AF for pins 0..7 */
#define UM324XF_GPIO_AFH_OFFSET     0x0054 /* 4 bits/pin AF for pins 8..15 */

/* GPIO Mode Values (2-bit per pin) *****************************************/

#define UM324XF_GPIO_HWMODE_INPUT   0x0ul
#define UM324XF_GPIO_HWMODE_OUTPUT  0x1ul
#define UM324XF_GPIO_HWMODE_AF      0x2ul
#define UM324XF_GPIO_HWMODE_ANALOG  0x3ul

/* SYSCFG Register Offsets (EXTI Port Routing & Debug Freeze) ***************/

#define UM324XF_SYSCFG_EMACMR_OFFSET  0x0004
#define UM324XF_SYSCFG_ADCETSR_OFFSET 0x0008
#define UM324XF_SYSCFG_TIMCFGR_OFFSET 0x000c
#define UM324XF_SYSCFG_EXTICR0_OFFSET 0x0010
#define UM324XF_SYSCFG_EXTICR1_OFFSET 0x0014
#define UM324XF_SYSCFG_EXTICR2_OFFSET 0x0018
#define UM324XF_SYSCFG_EXTICR3_OFFSET 0x001c
#define UM324XF_SYSCFG_EXTIWR_OFFSET  0x0020
#define UM324XF_SYSCFG_MISCCR_OFFSET  0x0024
#define UM324XF_SYSCFG_SCRVR_OFFSET   0x0028

#define UM324XF_SYSCFG_TIMCFGR        (UM324XF_SYSCFG_BASE + UM324XF_SYSCFG_TIMCFGR_OFFSET)
#define UM324XF_SYSCFG_EXTICR(n)      (UM324XF_SYSCFG_BASE + UM324XF_SYSCFG_EXTICR0_OFFSET + ((n) * 4))
#define UM324XF_SYSCFG_EXTIWR         (UM324XF_SYSCFG_BASE + UM324XF_SYSCFG_EXTIWR_OFFSET)

#define SYSCFG_TIMCFGR_DEBUG_STOP     (1ul << 4)
#define SYSCFG_EXTI_PORTA             0x0ul
#define SYSCFG_EXTI_PORTB             0x1ul
#define SYSCFG_EXTI_PORTC             0x2ul
#define SYSCFG_EXTI_PORTD             0x3ul
#define SYSCFG_EXTI_PORTE             0x4ul
#define SYSCFG_EXTI_PORTH             0x7ul

#endif /* __ARCH_ARM_SRC_UM324XF_HARDWARE_UM324XF_GPIO_H */
