# ##############################################################################
# arch/tricore/src/common/CMakeLists.txt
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

set(SRCS
    tricore_allocateheap.c
    tricore_cache.c
    tricore_checkstack.c
    tricore_createstack.c
    tricore_csa.c
    tricore_exit.c
    tricore_getintstack.c
    tricore_idle.c
    tricore_initialize.c
    tricore_initialstate.c
    tricore_irq.c
    tricore_main.c
    tricore_nputs.c
    tricore_perf.c
    tricore_registerdump.c
    tricore_releasestack.c
    tricore_saveusercontext.c
    tricore_stackframe.c
    tricore_svcall.c
    tricore_tcbinfo.c
    tricore_trapcall.c
    tricore_stm.c
    tricore_usestack.c
    tricore_fork.c)

if(CONFIG_BUILD_PROTECTED OR CONFIG_BUILD_KERNEL)
  list(APPEND SRCS tricore_task_start.c tricore_pthread_start.c
       tricore_signal_dispatch.c)

  if(CONFIG_BUILD_PROTECTED)
    target_sources(arch_interface PRIVATE tricore_signal_handler.c)
  endif()

  if(CONFIG_ARCH_PERF_EVENTS_USER_ACCESS)
    target_sources(arch_interface PRIVATE tricore_perf.c)
  endif()
endif()

if(CONFIG_TRICORE_TOOLCHAIN_LLVM)
  list(APPEND SRCS tricore_llvm.c)
endif()

if(CONFIG_SCHED_BACKTRACE)
  list(APPEND SRCS tricore_backtrace.c)
endif()

if(CONFIG_ENABLE_ALL_SIGNALS)
  list(APPEND SRCS tricore_schedulesigaction.c tricore_sigdeliver.c)
endif()

if(CONFIG_ARCH_USE_MPU)
  list(APPEND SRCS tricore_mpu.c)
endif()

if(CONFIG_ARCH_HAVE_FPU)
  list(APPEND SRCS tricore_fpu.c)
endif()

if(CONFIG_ARCH_HAVE_DEBUG)
  list(APPEND SRCS tricore_hwdebug.c)
endif()

target_sources(arch PRIVATE ${SRCS})
target_sources(nuttx PRIVATE tricore_doirq.c)

# The trap vectors are placed by the linker script and not referenced by symbol,
# link them directly instead of from the archive.

if(CONFIG_TRICORE_TOOLCHAIN_TASKING)
  target_sources(nuttx PRIVATE tasking/tricore_vectors.${ASMEXT})
  target_sources(nuttx PRIVATE tasking/tricore_head.${ASMEXT})
else()
  target_sources(nuttx PRIVATE gnu/tricore_vectors.${ASMEXT})
  target_sources(nuttx PRIVATE gnu/tricore_head.${ASMEXT})
endif()
target_include_directories(
  nuttx SYSTEM PRIVATE ${NUTTX_DIR}/include ${NUTTX_BINARY_DIR}/include
                       ${NUTTX_BINARY_DIR}/include_arch)
# TASKING toolchain: build a fake libc_fpu.a to override the toolchain's default
# C library and provide stubs for the symbols the linker still references (see
# tricore_libc.c for details).

if(CONFIG_TRICORE_TOOLCHAIN_TASKING)
  nuttx_add_kernel_library(c_fpu)
  target_sources(c_fpu PRIVATE tricore_libc.c)
  target_link_options(nuttx PRIVATE
                      --library-directory=${CMAKE_CURRENT_BINARY_DIR})

  # Scope the delete-unreferenced-sections optimization to the kernel image
  # only: applied globally it also strips sections of the user library that are
  # still needed.

  target_link_options(nuttx PRIVATE -OtxYcL)
  if(CONFIG_BUILD_PROTECTED)
    target_link_options(nuttx_user PRIVATE --optimize=0)
  endif()
endif()

if(CONFIG_TRICORE_TOOLCHAIN_GNU)
  target_link_options(nuttx PRIVATE -Wl,-u,memcpy -Wl,-u,memset -Wl,-u,memmove
                      -Wl,-u,memcmp)
endif()
