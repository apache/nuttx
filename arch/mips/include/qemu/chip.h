/****************************************************************************
 * arch/mips/include/qemu/chip.h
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

#ifndef __ARCH_MIPS_INCLUDE_QEMU_CHIP_H
#define __ARCH_MIPS_INCLUDE_QEMU_CHIP_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* This chip runs in MIPS32 compatible interrupt mode (ARCH_HAVE_EIC is not
 * selected), so the Status.IM / Cause.IP interrupt model in
 * arch/mips/include/mips32/cp0.h applies and none of the PIC32 EIC priority
 * macros (CHIP_SW0_PRIORITY / CHIP_MAX_PRIORITY) are needed here.
 */

#endif /* __ARCH_MIPS_INCLUDE_QEMU_CHIP_H */
