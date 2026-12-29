/****************************************************************************
 * arch/arm/src/um324xf/um324xf_rcc.h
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

#ifndef __ARCH_ARM_SRC_UM324XF_UM324XF_RCC_H
#define __ARCH_ARM_SRC_UM324XF_UM324XF_RCC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <stdint.h>
#include <stdbool.h>

#include "hardware/um324xf_rcm.h"

#ifndef __ASSEMBLY__

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

void um324xf_clockconfig(void);
void um324xf_icache_restart(void);
void um324xf_dcache_restart(void);

uint32_t um324xf_get_sysclk(void);
uint32_t um324xf_get_hclk(void);
uint32_t um324xf_get_pclk0(void);
uint32_t um324xf_get_pclk1(void);
uint32_t um324xf_get_pclk2(void);
uint32_t um324xf_get_pclk3(void);
bool um324xf_using_xth(void);

#ifdef __cplusplus
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_UM324XF_UM324XF_RCC_H */
