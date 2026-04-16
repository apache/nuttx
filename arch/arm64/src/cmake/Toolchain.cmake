# ##############################################################################
# arch/arm64/src/cmake/Toolchain.cmake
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

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_VERSION 1)
set(CMAKE_C_COMPILER_FORCED TRUE)
set(CMAKE_CXX_COMPILER_FORCED TRUE)

set(OPTION_MARCH_FEATURE)

if(CONFIG_ARM64_MTE)
  set(OPTION_MARCH_FEATURE ${OPTION_MARCH_FEATURE}+memtag)
endif()

# Set default LLVM arch/abi for all arm64 targets
set(LLVM_ARCHTYPE aarch64)
set(LLVM_ABITYPE aapcs64)

if(CONFIG_ARCH_CORTEX_A53)
  add_compile_options(-mcpu=cortex-a53)
elseif(CONFIG_ARCH_CORTEX_A55)
  add_compile_options(-mcpu=cortex-a55)
elseif(CONFIG_ARCH_CORTEX_A57)
  add_compile_options(-mcpu=cortex-a57)
elseif(CONFIG_ARCH_CORTEX_A72)
  add_compile_options(-mcpu=cortex-a72)
elseif(CONFIG_ARCH_CORTEX_R82AE)
  set(LLVM_CPUTYPE cortex-r82ae)
  add_compile_options(-mcpu=cortex-r82ae)
elseif(CONFIG_ARCH_CORTEX_R82)
  set(LLVM_CPUTYPE cortex-r82)
  add_compile_options(-mcpu=cortex-r82)
endif()

# No specific CPU selected, fall back to generic -march
if(CONFIG_ARCH_ARMV8A)
  set(LLVM_CPUTYPE generic)
  if(CONFIG_ARCH_ARMV8_5A)
    set(LLVM_ARCHTYPE armv8.5-a${OPTION_MARCH_FEATURE})
    add_compile_options(-march=armv8.5-a${OPTION_MARCH_FEATURE})
  elseif(CONFIG_ARCH_ARMV8_2A)
    set(LLVM_ARCHTYPE armv8.2-a${OPTION_MARCH_FEATURE})
    add_compile_options(-march=armv8.2-a${OPTION_MARCH_FEATURE})
  else()
    set(LLVM_ARCHTYPE armv8-a${OPTION_MARCH_FEATURE})
    add_compile_options(-march=armv8-a${OPTION_MARCH_FEATURE})
  endif()
elseif(CONFIG_ARCH_ARMV8R)
  set(LLVM_CPUTYPE generic)
  if(CONFIG_ARCH_FPU)
    set(LLVM_ARCHTYPE armv8-r${OPTION_MARCH_FEATURE})
    add_compile_options(-march=armv8-r${OPTION_MARCH_FEATURE})
  else()
    set(LLVM_ARCHTYPE armv8-r+nofp${OPTION_MARCH_FEATURE})
    add_compile_options(-march=armv8-r+nofp${OPTION_MARCH_FEATURE})
  endif()
endif()

# include the toolchain specific cmake file

if(CONFIG_ARCH_TOOLCHAIN_CLANG)
  include(${CMAKE_CURRENT_LIST_DIR}/clang.cmake)
elseif(CONFIG_ARCH_TOOLCHAIN_GCC) # gcc
  include(${CMAKE_CURRENT_LIST_DIR}/gcc.cmake)
elseif(CONFIG_ARCH_TOOLCHAIN_ARMCLANG) # armclang
  include(${CMAKE_CURRENT_LIST_DIR}/armclang.cmake)
endif()
