/****************************************************************************
 * arch/arm/src/pp502x/hardware/pp502x_i2c.h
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

#ifndef __ARCH_ARM_SRC_PP502X_HARDWARE_PP502X_I2C_H
#define __ARCH_ARM_SRC_PP502X_HARDWARE_PP502X_I2C_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "hardware/pp502x_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Register Offsets *********************************************************/

/* Every register is one byte wide.  There are four data registers. */

#define PP502X_I2C_CTRL_OFFSET      0x0000  /* Control */
#define PP502X_I2C_ADDR_OFFSET      0x0004  /* Slave address and direction */
#define PP502X_I2C_DATA_OFFSET(n)   (0x000c + 4 * (n))
#define PP502X_I2C_STATUS_OFFSET    0x001c  /* Status */

/* Register Addresses *******************************************************/

#define PP502X_I2C_CTRL     (PP502X_I2C_BASE + PP502X_I2C_CTRL_OFFSET)
#define PP502X_I2C_ADDR     (PP502X_I2C_BASE + PP502X_I2C_ADDR_OFFSET)
#define PP502X_I2C_DATA(n)  (PP502X_I2C_BASE + PP502X_I2C_DATA_OFFSET(n))
#define PP502X_I2C_STATUS   (PP502X_I2C_BASE + PP502X_I2C_STATUS_OFFSET)

/* Register Bitfield Definitions ********************************************/

/* CTRL */

#define PP502X_I2C_CTRL_LEN_SHIFT   1          /* Bits 1-2: Bytes less one */
#define PP502X_I2C_CTRL_LEN_MASK    (3 << PP502X_I2C_CTRL_LEN_SHIFT)
#define PP502X_I2C_CTRL_READ        (1 << 5)   /* Read from the slave */
#define PP502X_I2C_CTRL_SEND        (1 << 7)   /* Start the transfer */

/* ADDR */

#define PP502X_I2C_ADDR_READ        (1 << 0)   /* Read from the slave */
#define PP502X_I2C_ADDR_SHIFT       1          /* Bits 1-7: Slave address */

/* STATUS */

#define PP502X_I2C_STATUS_NACK      (1 << 0)   /* No acknowledge */
#define PP502X_I2C_STATUS_BUSY      (1 << 6)   /* Transfer in progress */

#endif /* __ARCH_ARM_SRC_PP502X_HARDWARE_PP502X_I2C_H */
