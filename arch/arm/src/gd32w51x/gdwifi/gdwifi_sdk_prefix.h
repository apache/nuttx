/****************************************************************************
 * arch/arm/src/gd32w51x/gdwifi/gdwifi_sdk_prefix.h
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

/* Included first in every SDK side unit of the Wi-Fi (Wireless.mk).
 *
 * The CMSIS header of the vendor (gd32w51x.h) declares
 * "typedef enum {ERROR = 0, SUCCESS = !ERROR} ErrStatus;", and the NuttX
 * <sys/types.h>, which every libc header includes, an enum with
 * ERROR = -1.  Pull the NuttX one in first, then rename the name of the
 * vendor: the SDK sources only compare ErrStatus values with ERROR, and
 * they all see the same name.
 */

#ifndef __ARCH_ARM_SRC_GD32W51X_GDWIFI_GDWIFI_SDK_PREFIX_H
#define __ARCH_ARM_SRC_GD32W51X_GDWIFI_GDWIFI_SDK_PREFIX_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <sys/types.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define ERROR GDWIFI_SDK_ERROR

#endif /* __ARCH_ARM_SRC_GD32W51X_GDWIFI_GDWIFI_SDK_PREFIX_H */
