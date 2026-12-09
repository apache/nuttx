/****************************************************************************
 * arch/arm/src/efr32/efr32_i2c.h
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

#ifndef __ARCH_ARM_SRC_EFR32_EFR32_I2C_H
#define __ARCH_ARM_SRC_EFR32_EFR32_I2C_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <nuttx/i2c/i2c_master.h>

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Name: efr32_i2cbus_initialize
 *
 * Description:
 *   Initialize one I2C bus as a leader (master) and return its
 *   i2c_master_s interface.  The instance must be enabled with
 *   CONFIG_EFR32_I2Cn, and the board must define its pins as
 *   GPIO_I2Cn_SCL and GPIO_I2Cn_SDA in board.h.  Repeated calls for the
 *   same bus return the same interface and count references.
 *
 * Input Parameters:
 *   port - The I2C instance, 0 or 1
 *
 * Returned Value:
 *   The I2C interface on success; NULL if the instance is not enabled.
 *
 ****************************************************************************/

FAR struct i2c_master_s *efr32_i2cbus_initialize(int port);

/****************************************************************************
 * Name: efr32_i2cbus_uninitialize
 *
 * Description:
 *   Release one reference to an I2C bus.  The last reference disables the
 *   instance, frees its pins and turns its clock off.
 *
 * Input Parameters:
 *   dev - The interface returned by efr32_i2cbus_initialize()
 *
 * Returned Value:
 *   Zero (OK) on success; -ENODEV if the bus holds no reference.
 *
 ****************************************************************************/

int efr32_i2cbus_uninitialize(FAR struct i2c_master_s *dev);

#ifdef __cplusplus
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_EFR32_EFR32_I2C_H */
