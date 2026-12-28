/****************************************************************************
 * arch/arm/src/ra6m3/hardware/ra6m3_icu.h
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

#ifndef __ARCH_ARM_SRC_RA6M3_HARDWARE_RA6M3_ICU_H
#define __ARCH_ARM_SRC_RA6M3_HARDWARE_RA6M3_ICU_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include "chip.h"
#include "hardware/ra_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define EVENT_NONE              (0x000)  /* Link disabled */
#define EVENT_ICU_IRQ0          (0x001)  /* External pin interrupt 0 */
#define EVENT_ICU_IRQ1          (0x002)  /* External pin interrupt 1 */
#define EVENT_ICU_IRQ2          (0x003)  /* External pin interrupt 2 */
#define EVENT_ICU_IRQ3          (0x004)  /* External pin interrupt 3 */
#define EVENT_ICU_IRQ4          (0x005)  /* External pin interrupt 4 */
#define EVENT_ICU_IRQ5          (0x006)  /* External pin interrupt 5 */
#define EVENT_ICU_IRQ6          (0x007)  /* External pin interrupt 6 */
#define EVENT_ICU_IRQ7          (0x008)  /* External pin interrupt 7 */
#define EVENT_ICU_IRQ8          (0x009)  /* External pin interrupt 8 */
#define EVENT_ICU_IRQ9          (0x00A)  /* External pin interrupt 9 */
#define EVENT_ICU_IRQ10         (0x00B)  /* External pin interrupt 10 */
#define EVENT_ICU_IRQ11         (0x00C)  /* External pin interrupt 11 */
#define EVENT_ICU_IRQ12         (0x00D)  /* External pin interrupt 12 */
#define EVENT_ICU_IRQ13         (0x00E)  /* External pin interrupt 13 */
#define EVENT_ICU_IRQ14         (0x00F)  /* External pin interrupt 14 */
#define EVENT_ICU_IRQ15         (0x010)  /* External pin interrupt 15 */
#define EVENT_SCI0_RXI          (0x174)  /* Receive data full */
#define EVENT_SCI0_TXI          (0x175)  /* Transmit data empty */
#define EVENT_SCI0_TEI          (0x176)  /* Transmit end */
#define EVENT_SCI0_ERI          (0x177)  /* Receive error */
#define EVENT_SCI0_AM           (0x178)  /* Address match event */
#define EVENT_SCI0_RXI_OR_ERI   (0x179)  /* Receive data full/Receive error */
#define EVENT_SCI1_RXI          (0x17A)  /* Receive data full */
#define EVENT_SCI1_TXI          (0x17B)  /* Transmit data empty */
#define EVENT_SCI1_TEI          (0x17C)  /* Transmit end */
#define EVENT_SCI1_ERI          (0x17D)  /* Receive error */
#define EVENT_SCI1_AM           (0x17E)  /* Address match event */
#define EVENT_SCI2_RXI          (0x180)  /* Receive data full */
#define EVENT_SCI2_TXI          (0x181)  /* Transmit data empty */
#define EVENT_SCI2_TEI          (0x182)  /* Transmit end */
#define EVENT_SCI2_ERI          (0x183)  /* Receive error */
#define EVENT_SCI2_AM           (0x184)  /* Address match event */
#define EVENT_SCI3_RXI          (0x186)  /* Receive data full */
#define EVENT_SCI3_TXI          (0x187)  /* Transmit data empty */
#define EVENT_SCI3_TEI          (0x188)  /* Transmit end */
#define EVENT_SCI3_ERI          (0x189)  /* Receive error */
#define EVENT_SCI3_AM           (0x18A)  /* Address match event */
#define EVENT_SCI4_RXI          (0x18C)  /* Receive data full */
#define EVENT_SCI4_TXI          (0x18D)  /* Transmit data empty */
#define EVENT_SCI4_TEI          (0x18E)  /* Transmit end */
#define EVENT_SCI4_ERI          (0x18F)  /* Receive error */
#define EVENT_SCI4_AM           (0x190)  /* Address match event */
#define EVENT_SCI5_RXI          (0x192)  /* Receive data full */
#define EVENT_SCI5_TXI          (0x193)  /* Transmit data empty */
#define EVENT_SCI5_TEI          (0x194)  /* Transmit end */
#define EVENT_SCI5_ERI          (0x195)  /* Receive error */
#define EVENT_SCI5_AM           (0x196)  /* Address match event */
#define EVENT_SCI6_RXI          (0x198)  /* Receive data full */
#define EVENT_SCI6_TXI          (0x199)  /* Transmit data empty */
#define EVENT_SCI6_TEI          (0x19A)  /* Transmit end */
#define EVENT_SCI6_ERI          (0x19B)  /* Receive error */
#define EVENT_SCI6_AM           (0x19C)  /* Address match event */
#define EVENT_SCI7_RXI          (0x19E)  /* Receive data full */
#define EVENT_SCI7_TXI          (0x19F)  /* Transmit data empty */
#define EVENT_SCI7_TEI          (0x1A0)  /* Transmit end */
#define EVENT_SCI7_ERI          (0x1A1)  /* Receive error */
#define EVENT_SCI7_AM           (0x1A2)  /* Address match event */
#define EVENT_SCI8_RXI          (0x1A4)  /* Receive data full */
#define EVENT_SCI8_TXI          (0x1A5)  /* Transmit data empty */
#define EVENT_SCI8_TEI          (0x1A6)  /* Transmit end */
#define EVENT_SCI8_ERI          (0x1A7)  /* Receive error */
#define EVENT_SCI8_AM           (0x1A8)  /* Address match event */
#define EVENT_SCI9_RXI          (0x1AA)  /* Receive data full */
#define EVENT_SCI9_TXI          (0x1AB)  /* Transmit data empty */
#define EVENT_SCI9_TEI          (0x1AC)  /* Transmit end */
#define EVENT_SCI9_ERI          (0x1AD)  /* Receive error */
#define EVENT_SCI9_AM           (0x1AE)  /* Address match event */

/****************************************************************************
 * Public Types
 ****************************************************************************/

/****************************************************************************
 * Public Data
 ****************************************************************************/

/****************************************************************************
 * Public Functions Prototypes
 ****************************************************************************/

#endif /* __ARCH_ARM_SRC_RA6M3_HARDWARE_RA6M3_ICU_H */
