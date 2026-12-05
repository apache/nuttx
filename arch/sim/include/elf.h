/****************************************************************************
 * arch/sim/include/elf.h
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

#ifndef __ARCH_SIM_INCLUDE_ELF_H
#define __ARCH_SIM_INCLUDE_ELF_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#if defined(CONFIG_HOST_X86_64) && !defined(CONFIG_SIM_M32)
#  include "../../x86_64/include/elf.h"
#elif defined(CONFIG_HOST_X86) || defined(CONFIG_SIM_M32)
#  include "../../x86/include/elf.h"
#elif defined(CONFIG_HOST_ARM)
#  include "../../arm/include/elf.h"
#elif defined(CONFIG_HOST_ARM64)
#  include "../../arm64/include/elf.h"
#endif

#endif /* __ARCH_SIM_INCLUDE_ELF_H */
