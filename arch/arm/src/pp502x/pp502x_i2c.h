/****************************************************************************
 * arch/arm/src/pp502x/pp502x_i2c.h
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

#ifndef __ARCH_ARM_SRC_PP502X_PP502X_I2C_H
#define __ARCH_ARM_SRC_PP502X_PP502X_I2C_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <nuttx/i2c/i2c_master.h>

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Name: pp502x_i2cbus_initialize
 *
 * Description:
 *   Enable and reset the I2C controller and return the bus.
 *
 * Input Parameters:
 *   port - Bus number; only 0 exists
 *
 * Returned Value:
 *   An I2C master on success; NULL on failure.
 *
 ****************************************************************************/

struct i2c_master_s *pp502x_i2cbus_initialize(int port);

/****************************************************************************
 * Name: pp502x_i2cbus_uninitialize
 *
 * Description:
 *   Release the bus.  The last release stops the clock of the controller.
 *
 * Input Parameters:
 *   dev - The bus returned by pp502x_i2cbus_initialize()
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure.
 *
 ****************************************************************************/

int pp502x_i2cbus_uninitialize(struct i2c_master_s *dev);

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */

#endif /* __ARCH_ARM_SRC_PP502X_PP502X_I2C_H */
