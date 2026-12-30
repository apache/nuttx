/****************************************************************************
 * arch/arm/src/efr32/hardware/efr32_buram.h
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

#ifndef __ARCH_ARM_SRC_EFR32_HARDWARE_EFR32_BURAM_H
#define __ARCH_ARM_SRC_EFR32_HARDWARE_EFR32_BURAM_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include "hardware/efr32_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The backup RAM: 32 words that keep their value through every reset but a
 * power-on or a brown-out one, and in EM4.  They are undefined at power-on.
 */

#define EFR32_BURAM_NWORDS           32

/* Register offsets *********************************************************/

#define EFR32_BURAM_RET_OFFSET(n)    (0x0000 + ((n) << 2))

/* Register addresses *******************************************************/

#define EFR32_BURAM_RET(n)           (EFR32_BURAM_BASE + EFR32_BURAM_RET_OFFSET(n))

#endif /* __ARCH_ARM_SRC_EFR32_HARDWARE_EFR32_BURAM_H */
