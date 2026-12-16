# ##############################################################################
# arch/tricore/src/cmake/chip.cmake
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

set(PLATFORM_FLAGS)

if(CONFIG_ARCH_CHIP_TC3X)
  if(CONFIG_TRICORE_TOOLCHAIN_TASKING)
    add_compile_options(--default-near-size=0)
    if(CONFIG_ARCH_CHIP_TC375)
      add_compile_options(--cpu=tc37x)
      add_link_options(-Ctc37x)
    else()
      add_compile_options(--cpu=tc39xb)
      add_link_options(-Ctc39xb)
    endif()
    add_link_options(--user-provided-initialization-code)
  elseif(CONFIG_TRICORE_TOOLCHAIN_LLVM)
    list(APPEND PLATFORM_FLAGS -march=tc162 -mcpu=tc3xx)
  elseif(CONFIG_ARCH_CHIP_TC375)
    list(APPEND PLATFORM_FLAGS -mtc162)
  else()
    list(APPEND PLATFORM_FLAGS -mcpu=tc39xx -mtc162)
  endif()
elseif(CONFIG_ARCH_CHIP_TC4DX)
  if(CONFIG_TRICORE_TOOLCHAIN_TASKING)
    add_compile_options(--misrac-version=2004 --user-mode=hypervisor)
    add_compile_options(--default-near-size=0)
    add_link_options(-Ctc4dx)
    add_link_options(--user-provided-initialization-code)
  elseif(CONFIG_TRICORE_TOOLCHAIN_LLVM)
    list(APPEND PLATFORM_FLAGS -march=tc18 -mcpu=tc4xx)
  else()
    list(APPEND PLATFORM_FLAGS -mcpu=tc4DAx -mtc18)
  endif()
elseif(CONFIG_ARCH_CHIP_TC48X)
  if(CONFIG_TRICORE_TOOLCHAIN_TASKING)
    add_compile_options(--misrac-version=2004 --user-mode=hypervisor)
    add_compile_options(--default-near-size=0)
    add_link_options(-Ctc48x)
    add_link_options(--user-provided-initialization-code)
  elseif(CONFIG_TRICORE_TOOLCHAIN_LLVM)
    list(APPEND PLATFORM_FLAGS -march=tc18 -mcpu=tc4xx)
  else()
    list(APPEND PLATFORM_FLAGS -mcpu=tc48xx -mtc18)
  endif()
elseif(CONFIG_ARCH_CHIP_TC4ZX)
  if(CONFIG_TRICORE_TOOLCHAIN_TASKING)
    add_compile_options(--misrac-version=2004 --user-mode=hypervisor)
    add_compile_options(--default-near-size=0)
    add_link_options(-Ctc4zx)
    add_link_options(--user-provided-initialization-code)
  elseif(CONFIG_TRICORE_TOOLCHAIN_LLVM)
    list(APPEND PLATFORM_FLAGS -march=tc18 -mcpu=tc4xx)
  else()
    list(APPEND PLATFORM_FLAGS -mcpu=tc4Zxx -mtc18)
  endif()
endif()

if(NOT CONFIG_ARCH_HAVE_FPU AND CONFIG_TRICORE_TOOLCHAIN_GNU)
  list(APPEND PLATFORM_FLAGS -msoft-sp-float -msoft-dp-float)
endif()

add_compile_options(${PLATFORM_FLAGS})
add_link_options(${PLATFORM_FLAGS})
