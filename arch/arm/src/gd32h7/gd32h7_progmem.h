/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_progmem.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_PROGMEM_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_PROGMEM_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__

#if defined(__cplusplus)
extern "C"
{
#endif

#if defined(CONFIG_GD32H7_PROGMEM) || defined(CONFIG_GD32H7_ECNVM_MTD) || \
    defined(CONFIG_GD32H7_OTP)

/****************************************************************************
 * Name: gd32h7_nvmc_take / gd32h7_nvmc_give
 *
 * Description:
 *   Take and give back the flash controller (NVMC), shared by the progmem
 *   region, the ECNVM MTD device and the OTP.  With program true,
 *   gd32h7_nvmc_take() also unlocks the control registers of the CNVM and
 *   of the ECNVM (their PG bit programs the OTP as well) and fails with
 *   -EACCES if they stay locked; gd32h7_nvmc_give() locks them again.
 *
 * Returned Value:
 *   gd32h7_nvmc_take(): zero (OK) on success, a negated errno on failure.
 *
 ****************************************************************************/

int gd32h7_nvmc_take(bool program);
void gd32h7_nvmc_give(bool program);
#endif

#ifdef CONFIG_GD32H7_ECNVM_MTD
struct mtd_dev_s;

/****************************************************************************
 * Name: gd32h7_ecnvm_initialize
 *
 * Description:
 *   Return the MTD device of the start of the extended flash (ECNVM), from
 *   0x08200000, CONFIG_GD32H7_ECNVM_MTD_SIZE bytes: 8 byte blocks in 4 KB
 *   erase blocks, erased state 0xff.  It can be used together with the
 *   progmem region in the CNVM.  An erase or a program operation that
 *   overlaps the running firmware fails with -EFAULT.
 *
 ****************************************************************************/

FAR struct mtd_dev_s *gd32h7_ecnvm_initialize(void);
#endif

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_PROGMEM_H */
