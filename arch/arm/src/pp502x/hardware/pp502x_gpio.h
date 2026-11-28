/****************************************************************************
 * arch/arm/src/pp502x/hardware/pp502x_gpio.h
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

#ifndef __ARCH_ARM_SRC_PP502X_HARDWARE_PP502X_GPIO_H
#define __ARCH_ARM_SRC_PP502X_HARDWARE_PP502X_GPIO_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "hardware/pp502x_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Twelve ports, A to L, of eight pins.  Four ports make a module and each
 * module has one interrupt.
 */

#define PP502X_GPIO_NPORTS            12
#define PP502X_GPIO_NPORTPINS         8
#define PP502X_GPIO_MODULE_NPORTS     4

/* Register Offsets *********************************************************/

/* Each register is a group of four words in a module, one word per port */

#define PP502X_GPIO_ENABLE_OFFSET     0x00  /* 1 = GPIO, 0 = peripheral */
#define PP502X_GPIO_OUTPUT_EN_OFFSET  0x10  /* 1 = drive the pin */
#define PP502X_GPIO_OUTPUT_VAL_OFFSET 0x20  /* Output value */
#define PP502X_GPIO_INPUT_VAL_OFFSET  0x30  /* Pin level */
#define PP502X_GPIO_INT_STAT_OFFSET   0x40  /* Latched interrupt status */
#define PP502X_GPIO_INT_EN_OFFSET     0x50  /* Interrupt enable */
#define PP502X_GPIO_INT_LEV_OFFSET    0x60  /* 1 = interrupt while high */
#define PP502X_GPIO_INT_CLR_OFFSET    0x70  /* Write 1 to clear the status */

#define PP502X_GPIO_MODULE_SIZE       0x80
#define PP502X_GPIO_BITWISE_OFFSET    0x800 /* Same registers, masked write */

/* Register Addresses *******************************************************/

#define PP502X_GPIO_REG(port, offset) \
  (PP502X_GPIO_BASE + \
   ((port) / PP502X_GPIO_MODULE_NPORTS) * PP502X_GPIO_MODULE_SIZE + \
   (offset) + 4 * ((port) % PP502X_GPIO_MODULE_NPORTS))

#define PP502X_GPIO_ENABLE(port) \
  PP502X_GPIO_REG(port, PP502X_GPIO_ENABLE_OFFSET)
#define PP502X_GPIO_OUTPUT_EN(port) \
  PP502X_GPIO_REG(port, PP502X_GPIO_OUTPUT_EN_OFFSET)
#define PP502X_GPIO_OUTPUT_VAL(port) \
  PP502X_GPIO_REG(port, PP502X_GPIO_OUTPUT_VAL_OFFSET)
#define PP502X_GPIO_INPUT_VAL(port) \
  PP502X_GPIO_REG(port, PP502X_GPIO_INPUT_VAL_OFFSET)
#define PP502X_GPIO_INT_STAT(port) \
  PP502X_GPIO_REG(port, PP502X_GPIO_INT_STAT_OFFSET)
#define PP502X_GPIO_INT_EN(port) \
  PP502X_GPIO_REG(port, PP502X_GPIO_INT_EN_OFFSET)
#define PP502X_GPIO_INT_LEV(port) \
  PP502X_GPIO_REG(port, PP502X_GPIO_INT_LEV_OFFSET)
#define PP502X_GPIO_INT_CLR(port) \
  PP502X_GPIO_REG(port, PP502X_GPIO_INT_CLR_OFFSET)

/* Register Bitfield Definitions ********************************************/

/* A write to a register at PP502X_GPIO_BITWISE_OFFSET changes the pins of
 * bits 15:8 to the values of bits 7:0 and leaves the other pins.
 */

#define PP502X_GPIO_BITWISE_WORD(mask, value) \
  ((((uint32_t)(mask) & 0xff) << 8) | ((uint32_t)(value) & 0xff))

#endif /* __ARCH_ARM_SRC_PP502X_HARDWARE_PP502X_GPIO_H */
