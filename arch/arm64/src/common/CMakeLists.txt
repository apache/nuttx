# ##############################################################################
# arch/arm64/src/common/CMakeLists.txt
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

target_sources(nuttx PRIVATE arm64_head.S)

list(APPEND SRCS arm64_vector_table.S arm64_vectors.S)
list(APPEND SRCS arm64_fork_func.S)

# Common C source files ( OS call up_xxx)
list(APPEND SRCS arm64_initialize.c arm64_initialstate.c arm64_boot.c)
list(APPEND SRCS arm64_nputs.c arm64_createstack.c)
list(APPEND SRCS arm64_releasestack.c arm64_stackframe.c arm64_usestack.c)
list(APPEND SRCS arm64_exit.c arm64_fork.c)
list(APPEND SRCS arm64_getintstack.c arm64_registerdump.c)
list(APPEND SRCS arm64_perf.c arm64_tcbinfo.c arm64_cpuidlestack.c)

# Common C source files ( hardware BSP )
if(CONFIG_ARM64_GENERIC_TIMER)
  list(APPEND SRCS arm64_arch_timer.c)
endif()

list(APPEND SRCS arm64_cache.c)
list(APPEND SRCS arm64_doirq.c arm64_fatal.c)
list(APPEND SRCS arm64_syscall.c)
list(APPEND SRCS arm64_modifyreg8.c arm64_modifyreg16.c arm64_modifyreg32.c)

# Use common heap allocation for now (may need to be customized later)
list(APPEND SRCS arm64_allocateheap.c)

if(CONFIG_ENABLE_ALL_SIGNALS)
  list(APPEND SRCS arm64_schedulesigaction.c arm64_sigdeliver.c)
endif()

if(NOT CONFIG_ARCH_IDLE_CUSTOM)
  list(APPEND SRCS arm64_idle.c)
endif()

if(CONFIG_ARM64_GIC_VERSION EQUAL 3)
  list(APPEND SRCS arm64_gicv3.c)
endif()

if(CONFIG_ARM64_GIC_VERSION EQUAL 2)
  list(APPEND SRCS arm64_gicv2.c)
  if(CONFIG_ARM64_GICV2M)
    list(APPEND SRCS arm64_gicv2m.c)
  endif()
endif()

if(CONFIG_ARCH_HAVE_DEBUG)
  list(APPEND SRCS arm64_hwdebug.c)
endif()

if(CONFIG_ARM64_PSCI
   OR CONFIG_ARCH_TRUSTZONE_NONSECURE
   OR CONFIG_ARCH_TRUSTZONE_SECURE)
  list(APPEND SRCS arm64_smccc.S)
endif()

if(CONFIG_ARCH_HAVE_BOOT_ENTRY)
  list(APPEND SRCS arm64_boot_image.S)
endif()

if(CONFIG_ARCH_HAVE_MMU)
  list(APPEND SRCS arm64_mmu.c)
  if(CONFIG_ARCH_TOOLCHAIN_CLANG)
    set_source_files_properties(
      arm64_mmu.c DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/../../..
      PROPERTIES COMPILE_FLAGS
                 "-fno-profile-instr-generate -fno-coverage-mapping")
  else()
    set_source_files_properties(
      arm64_mmu.c DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/../../..
      PROPERTIES COMPILE_FLAGS "-fno-profile-arcs")
  endif()

  # Outside a kernel build, drivers/misc/addrenv.c defines the same entry point
  # from a table.

  if(NOT CONFIG_DEV_SIMPLE_ADDRENV OR CONFIG_BUILD_KERNEL)
    list(APPEND SRCS arm64_physpgaddr.c)
  endif()
endif()

if(CONFIG_ARM64_CRYPTO_AES)
  list(APPEND SRCS arm64_aes.c)
endif()

if(CONFIG_ARM64_CRYPTO_AES AND CONFIG_CRYPTO_CRYPTODEV_HARDWARE)
  list(APPEND SRCS arm64_crypto.c)
endif()

if(CONFIG_ARM64_MTE)
  list(APPEND SRCS arm64_mte.c)
endif()

if(CONFIG_ARCH_HAVE_MPU)
  list(APPEND SRCS arm64_mpu.c)
endif()

if(CONFIG_ARM64_PSCI)
  list(APPEND SRCS arm64_cpu_psci.c)
endif()

if(NOT CONFIG_UP)
  list(APPEND SRCS arm64_cpustart.c)
endif()

if(NOT CONFIG_UP)
  list(APPEND SRCS arm64_cpucall.c)
endif()

if(CONFIG_BUILD_KERNEL OR CONFIG_BUILD_PROTECTED)
  list(APPEND SRCS arm64_task_start.c arm64_pthread_start.c)
  if(CONFIG_ENABLE_ALL_SIGNALS)
    list(APPEND SRCS arm64_signal_dispatch.c)
  endif()
endif()

if(CONFIG_ARCH_KERNEL_STACK)
  list(APPEND SRCS arm64_addrenv_kstack.c)
endif()

if(CONFIG_ARCH_ADDRENV)
  if(CONFIG_ARCH_USE_MMU)
    list(APPEND SRCS arm64_addrenv_mmu.c arm64_pgalloc.c arm64_addrenv_perms.c)
    list(APPEND SRCS arm64_addrenv_utils.c arm64_addrenv_shm.c)
    list(APPEND SRCS arm64_addrenv_pgmap.c)
  elseif(CONFIG_ARCH_USE_MPU)
    list(APPEND SRCS arm64_addrenv_mpu.c)
  endif()

  if(CONFIG_ARCH_STACK_DYNAMIC)
    list(APPEND SRCS arm64_addrenv_ustack.c)
  endif()
endif()

if(CONFIG_ARCH_FPU)
  list(APPEND SRCS arm64_fpu.c)
  list(APPEND SRCS arm64_fpu_func.S)
endif()

if(CONFIG_STACK_COLORATION)
  list(APPEND SRCS arm64_checkstack.c)
endif()

if(CONFIG_SCHED_BACKTRACE)
  if(CONFIG_ARM64_UNWINDER_LIBUNWIND)
    list(APPEND SRCS arm64_backtrace_libunwind.c)
    target_include_directories(
      arch PRIVATE ${NUTTX_DIR}/libs/libbuiltin/libunwind/libunwind/include)
  else()
    list(APPEND SRCS arm64_backtrace.c)
  endif()
endif()

if(CONFIG_ARM64_SEMIHOSTING_HOSTFS)
  list(APPEND SRCS arm64_hostfs.c)
endif()

if(CONFIG_ARM64_SEMIHOSTING_POWEROFF)
  list(APPEND SRCS arm64_poweroff.c)
endif()

if(CONFIG_PERF_EVENTS)
  list(APPEND SRCS arm64_pmuv3.c)
endif()

target_sources(arch PRIVATE ${SRCS})

if(NOT CONFIG_BUILD_FLAT AND CONFIG_ARCH_PERF_EVENTS_USER_ACCESS)
  target_sources(arch_interface PRIVATE arm64_perf.c)
  target_include_directories(arch_interface PRIVATE ${NUTTX_CHIP_ABS_DIR})
endif()

nuttx_add_aux_library(STARTUP_OBJS crt0.c)

target_compile_options(
  STARTUP_OBJS
  PRIVATE
    $<GENEX_EVAL:$<TARGET_PROPERTY:nuttx_global,NUTTX_ELF_APP_COMPILE_OPTIONS>>)
