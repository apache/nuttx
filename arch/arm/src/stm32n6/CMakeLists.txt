# ##############################################################################
# arch/arm/src/stm32n6/CMakeLists.txt
#
# SPDX-License-Identifier: Apache-2.0
#
# Licensed to the Apache Software Foundation (ASF) under one or more contributor
# license agreements.  See the NOTICE file distributed with this work for
# additional information regarding copyright ownership.  The ASF licenses this
# file to you under the Apache License, Version 2.0 (the "License"); you may not
# use this file except in compliance with the License.  You may obtain a copy of
# the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
# WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
# License for the specific language governing permissions and limitations under
# the License.
#
# ##############################################################################

add_subdirectory(${NUTTX_DIR}/arch/arm/src/common/stm32 stm32_common)

set(SRCS)

# Required STM32N6 files

list(
  APPEND
  SRCS
  stm32_irq.c
  stm32_rcc.c
  stm32_start.c
  stm32_pwr.c
  stm32_rif.c
  stm32_allocateheap.c)

if(NOT CONFIG_ARCH_IDLE_CUSTOM)
  list(APPEND SRCS stm32_idle.c)
endif()

if(CONFIG_STM32_OTGHS)
  list(APPEND SRCS stm32_otg_phyif.c)
endif()

if(CONFIG_STM32_DCMIPP)
  list(APPEND SRCS stm32_csi.c stm32_dcmipp.c)
endif()

if(CONFIG_STM32_XSPI)
  list(APPEND SRCS stm32n6xx_xspi.c)
endif()

if(CONFIG_BUILD_PROTECTED)
  list(APPEND SRCS stm32_mpuinit.c
       ${NUTTX_DIR}/arch/arm/src/common/stm32/stm32_userspace_v1.c)
endif()

# Chip-specific RCC

if(CONFIG_STM32_STM32N6XXXX)
  list(APPEND SRCS stm32n6xx_rcc.c)
endif()

target_sources(arch PRIVATE ${SRCS})
