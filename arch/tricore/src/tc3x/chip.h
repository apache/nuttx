/****************************************************************************
 * arch/tricore/src/tc3x/chip.h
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

#ifndef __ARCH_TRICORE_SRC_TC3X_CHIP_H
#define __ARCH_TRICORE_SRC_TC3X_CHIP_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "hardware/tc3x_cpu.h"
#include "aurix/tricore_gpio.h"

/* UART0 pins: ASCLIN0 RXA on P14.1 with pull-up, TX on P14.0 as alternate
 * output 2
 */

#define UART0_PIN_RX               (GPIO_PORT(14) | GPIO_PIN(1) | \
                                    GPIO_INPUT | GPIO_PULLUP)
#define UART0_PIN_TX               (GPIO_PORT(14) | GPIO_PIN(0) | \
                                    GPIO_OUTPUT | GPIO_ALT(2))

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Global CSFR base address of each cpu. */

#define TRICORE_GLOBAL_CSFR_BASE(cpu) \
  (0xf8800000 + ((cpu) < 5 ? (cpu) * 0x20000 : 0x40000))

/* Set entry address and release core registers. */

#define TRICORE_START_PC_OFFSET    0x1fe08u
#define TRICORE_START_HALT_OFFSET  0x1fe14u
#define TRICORE_START_BHALT        (1u << 24)

#define TRICORE_START_PC(cpu) \
  (TRICORE_GLOBAL_CSFR_BASE(cpu) + TRICORE_START_PC_OFFSET)
#define TRICORE_START_HALT(cpu) \
  (TRICORE_GLOBAL_CSFR_BASE(cpu) + TRICORE_START_HALT_OFFSET)

/* WDTCPU registers for early startup ENDINIT handling */

#define TRICORE_WDTCPU_CON0(cpu) (0xf003624c + (cpu) * 0xc)
#define TRICORE_WDTCPU_CON1(cpu) (0xf0036250 + (cpu) * 0xc)

#endif /* __ARCH_TRICORE_SRC_TC3X_CHIP_H */
