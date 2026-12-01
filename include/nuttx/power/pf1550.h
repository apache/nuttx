/****************************************************************************
 * include/nuttx/power/pf1550.h
 *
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

#ifndef __INCLUDE_NUTTX_POWER_PF1550_H
#define __INCLUDE_NUTTX_POWER_PF1550_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

struct i2c_master_s;
struct battery_charger_dev_s;

/****************************************************************************
 * Name: pf1550_initialize
 *
 * Description:
 *   Initialize the PF1550 battery charger lower half.  The device ID is
 *   checked, the charger settings are left as programmed by the OTP or the
 *   bootloader.
 *
 * Input Parameters:
 *   i2c       - The I2C bus of the PF1550
 *   addr      - The I2C address, set by the OTP (0x08 by default)
 *   frequency - The I2C frequency
 *
 * Returned Value:
 *   An instance to register with battery_charger_register(), or NULL on
 *   failure.
 *
 ****************************************************************************/

FAR struct battery_charger_dev_s *
pf1550_initialize(FAR struct i2c_master_s *i2c, uint8_t addr,
                  uint32_t frequency);

#ifdef __cplusplus
}
#endif
#endif /* __INCLUDE_NUTTX_POWER_PF1550_H */
