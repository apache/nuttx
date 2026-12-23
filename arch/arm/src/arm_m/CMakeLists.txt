# ##############################################################################
# arch/arm/src/arm_m/CMakeLists.txt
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
    arm_exception.S
    arm_saveusercontext.S
    arm_busfault.c
    arm_hardfault.c
    arm_systemreset.c
    arm_svcall.c
    arm_initialstate.c
    arm_doirq.c
    arm_cpuinfo.c
    arm_trigger_irq.c)

if(NOT CONFIG_ARCH_ARMV6M)
  list(
    APPEND
    SRCS
    arm_usagefault.c
    arm_memfault.c
    arm_cache.c
    arm_dbgmonitor.c
    arm_itm.c
    arm_perf.c)
endif()

if(CONFIG_ARM_ITMSYSLOG)
  list(APPEND SRCS arm_itm_syslog.c)
endif()

if(CONFIG_ARCH_ARMV8M)
  list(APPEND SRCS arm_securefault.c arm_sau.c arm_secure_irq.c)
endif()

if(CONFIG_ARM_PACBTI)
  list(APPEND SRCS arm_pacbticonfig.c)
endif()

if(CONFIG_ARCH_FPU)
  list(APPEND SRCS arm_fpuconfig.c)
endif()

if(CONFIG_ARM_STACKCHECK)
  list(APPEND SRCS arm_stackcheck.c)
endif()

if(CONFIG_ARM_SYSTICK)
  list(APPEND SRCS arm_systick.c)
endif()

if(CONFIG_ENABLE_ALL_SIGNALS)
  list(APPEND SRCS arm_schedulesigaction.c)
endif()

if(CONFIG_LIB_SYSCALL)
  list(APPEND SRCS arm_dispatch_syscall.S)
endif()

if(NOT CONFIG_ARCH_HAVE_CUSTOM_VECTORS)
  list(APPEND SRCS arm_vectors.c)
endif()

if(CONFIG_ARCH_RAMVECTORS)
  list(APPEND SRCS arm_ramvec_initialize.c arm_ramvec_attach.c)
endif()

if(CONFIG_ARM_COREDUMP_REGION)
  list(APPEND SRCS arm_dumpnvic.c)
endif()

if(CONFIG_ARCH_TRUSTZONE_SECURE)
  list(APPEND SRCS arm_gen_nonsecfault.c)
endif()

if(CONFIG_ARM_MPU OR CONFIG_ARM_MPU_EARLY_RESET)
  list(APPEND SRCS arm_mpu.c)
endif()

if(CONFIG_ARCH_ADDRENV)
  list(APPEND SRCS arm_addrenv.c)
endif()

target_sources(arch PRIVATE ${SRCS})
