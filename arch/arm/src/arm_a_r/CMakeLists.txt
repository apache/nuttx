# ##############################################################################
# arch/arm/src/arm_a_r/CMakeLists.txt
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

# All classic ARM and Cortex-A/R targets enter this directory directly via
# ARCH_SUBDIR.  Unlike Make.defs, the parent CMakeLists.txt adds common/.

target_sources(nuttx PRIVATE arm_vectortab.S)

set(CSRCS arm_vectors.S arm_saveusercontext.S arm_head.S)

if(CONFIG_ENABLE_ALL_SIGNALS)
  list(APPEND CSRCS arm_schedulesigaction.c)
endif()

if(CONFIG_ARCH_HAVE_DEBUG)
  list(APPEND CSRCS arm_hwdebug.c)
endif()

if(CONFIG_ARCH_HAVE_BOOT_ENTRY)
  list(APPEND CSRCS arm_boot_image.S)
endif()

if(CONFIG_LIB_SYSCALL)
  list(APPEND CSRCS arm_dispatch_syscall.S)
endif()

if(CONFIG_LEGACY_PAGING)
  list(APPEND CSRCS arm_checkmapping.c)
endif()

if(CONFIG_ARM_HAVE_PTM)
  list(APPEND CSRCS arm_timer.c)
endif()

if(CONFIG_ARM_HAVE_VIC)
  list(APPEND CSRCS arm_vic.c)
endif()

if(CONFIG_ARM_GIC_VERSION EQUAL 2)
  list(APPEND CSRCS arm_gicv2.c arm_gicv2_dump.c)
  if(CONFIG_ARM_GICv2M)
    list(APPEND CSRCS arm_gicv2m.c)
  endif()
endif()

if(CONFIG_ARM_GIC_VERSION EQUAL 3)
  list(APPEND CSRCS arm_gicv3.c)
endif()

if(CONFIG_ARCH_FPU)
  list(APPEND CSRCS arm_fpuconfig.S)
endif()

if(CONFIG_ARCH_HIPRI_INTERRUPT)
  list(APPEND CSRCS arm_dofiq.c)
endif()

if(NOT CONFIG_UP)
  list(APPEND CSRCS arm_scu.c arm_cpucall.c arm_cpustart.c arm_cpuhead.S)
endif()

if(CONFIG_ARM_L2CC_PL310)
  list(APPEND CSRCS arm_l2cc_pl310.c)
endif()

list(
  APPEND
  CSRCS
  arm_userfault.c
  arm_boot.c
  arm_doirq.c
  arm_dataabort.c
  arm_syscall.c
  arm_cpuidlestack.c
  arm_initialstate.c
  arm_undefinedinsn.c
  arm_allocpage.c
  arm_prefetchabort.c
  arm_cache.c
  arm_cpuinfo.c
  cp15_cacheops.c
  arm_perf.c)

if(CONFIG_ARM_MPU)
  list(APPEND CSRCS arm_mpu.c)
endif()

if(CONFIG_ARCH_ADDRENV AND CONFIG_ARM_MPU)
  list(APPEND CSRCS arm_addrenv_mpu.c)
endif()

if(CONFIG_ARCH_ADDRENV AND CONFIG_ARCH_USE_MMU)
  list(APPEND CSRCS arm_addrenv_mmu.c)
endif()

if(CONFIG_ARCH_TRUSTZONE_SECURE AND NOT CONFIG_ARM_HAVE_EL3_MONITOR)
  list(APPEND CSRCS arm_sm_runtime.c arm_sm_vector.S)
endif()

if(CONFIG_ARCH_TRUSTZONE_SECURE)
  list(APPEND CSRCS arm_panic_switch_nsec.c)
endif()

if(CONFIG_ARM_PSCI
   OR CONFIG_ARCH_TRUSTZONE_NONSECURE
   OR CONFIG_ARCH_TRUSTZONE_SECURE)
  list(APPEND CSRCS arm_smccc.S)
endif()

if(CONFIG_ARM_PSCI)
  list(APPEND CSRCS arm_cpu_psci.c)
endif()

if(CONFIG_ARCH_USE_MMU)
  list(APPEND CSRCS arm_mmu.c)
endif()

if(CONFIG_LEGACY_PAGING)
  list(APPEND CSRCS arm_pghead.S arm_pginitialize.c arm_va2pte.c)
endif()

if(CONFIG_ARCH_ADDRENV AND CONFIG_ARCH_USE_MMU)
  list(APPEND CSRCS arm_addrenv_utils.c arm_addrenv_perms.c arm_pgalloc.c
       arm_addrenv_pgmap.c)
  if(CONFIG_ARCH_STACK_DYNAMIC)
    list(APPEND CSRCS arm_addrenv_ustack.c)
  endif()
  if(CONFIG_ARCH_VMA_MAPPING)
    list(APPEND CSRCS arm_addrenv_shm.c)
  endif()
endif()

if(CONFIG_MM_PGALLOC)
  list(APPEND CSRCS arm_physpgaddr.c)
  if(CONFIG_ARCH_PGPOOL_MAPPING)
    list(APPEND CSRCS arm_virtpgaddr.c)
  endif()
endif()

target_sources(arch PRIVATE ${CSRCS})

if(NOT CONFIG_BUILD_FLAT AND CONFIG_ARCH_PERF_EVENTS_USER_ACCESS)
  target_sources(arch_interface PRIVATE arm_perf.c)
  target_include_directories(arch_interface PRIVATE ${NUTTX_CHIP_ABS_DIR})
endif()

if(CONFIG_ARM_PMUV2)
  target_sources(arch PRIVATE arm_pmuv2.c)
endif()
