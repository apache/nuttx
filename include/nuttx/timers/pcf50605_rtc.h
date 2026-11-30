/****************************************************************************
 * include/nuttx/timers/pcf50605_rtc.h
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

#ifndef __INCLUDE_NUTTX_TIMERS_PCF50605_RTC_H
#define __INCLUDE_NUTTX_TIMERS_PCF50605_RTC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#ifdef CONFIG_RTC_PCF50605

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Name: pcf50605_rtc_initialize
 *
 * Description:
 *   Bind the RTC of the PCF50605 to an I2C bus and make it the system RTC.
 *   This function is called once from board-specific logic, after the I2C
 *   bus has been initialized.
 *
 *   After pcf50605_rtc_initialize() is called, the OS function
 *   clock_synchronize() should also be called to synchronize the system
 *   timer to the RTC.  That operation is normally performed automatically
 *   by the system during clock initialization, but an external RTC is not
 *   available that early, so the board logic must do it explicitly.
 *   clock_synchronize(NULL) reads the RTC with interrupts disabled; a
 *   board whose I2C driver cannot time out there reads the time with
 *   up_rtc_getdatetime() and passes it to clock_synchronize().
 *
 * Input Parameters:
 *   i2c - The I2C bus the chip is attached to
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno on failure (for example when the
 *   chip does not respond on the bus).
 *
 ****************************************************************************/

struct i2c_master_s; /* Forward reference */
int pcf50605_rtc_initialize(FAR struct i2c_master_s *i2c);

#ifdef __cplusplus
}
#endif

#endif /* CONFIG_RTC_PCF50605 */
#endif /* __INCLUDE_NUTTX_TIMERS_PCF50605_RTC_H */
