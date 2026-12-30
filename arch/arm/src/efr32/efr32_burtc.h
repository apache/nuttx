/****************************************************************************
 * arch/arm/src/efr32/efr32_burtc.h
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

#ifndef __ARCH_ARM_SRC_EFR32_EFR32_BURTC_H
#define __ARCH_ARM_SRC_EFR32_EFR32_BURTC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <nuttx/timers/rtc.h>

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__

#ifdef __cplusplus
extern "C"
{
#endif

#ifdef CONFIG_RTC_DRIVER
/****************************************************************************
 * Name: efr32_burtc_lowerhalf
 *
 * Description:
 *   Get the RTC lower half driver of the BURTC, to be registered with
 *   rtc_initialize().
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   The lower half driver.
 *
 ****************************************************************************/

FAR struct rtc_lowerhalf_s *efr32_burtc_lowerhalf(void);
#endif

#ifdef __cplusplus
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_EFR32_EFR32_BURTC_H */
