# ##############################################################################
# libs/libc/machine/CMakeLists.txt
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

add_subdirectory(${CONFIG_ARCH})

target_sources(c PRIVATE arch_atomic.c)

if(NOT CONFIG_LIBC_ATOMIC_IRQ AND NOT CONFIG_LIBC_ATOMIC_HWSPINLOCK)
  target_sources(c PRIVATE arch_atomic_spinlock.c)
endif()

if(CONFIG_MM_KASAN)
  target_sources(c PRIVATE arch_libc.c)
  target_compile_options(c PRIVATE -fno-builtin-__asan_loadN
                                   -fno-builtin-__asan_storeN)
endif()

# The weak up_umulh64() fallback must come after the per-architecture sources:
# libc.a members are scanned in order and a weak definition satisfies the
# reference before the strong one is reached.

target_sources(c PRIVATE up_umulh64.c)
