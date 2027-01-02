# ##############################################################################
# arch/arm/src/pp502x/CMakeLists.txt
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

# The start-up file has the vector table (its reset slot must be a relative
# branch), so it replaces the common head and vector table, and ends in the
# common entry point without MMU.

set_source_files_properties(
  ${CMAKE_CURRENT_LIST_DIR}/../arm_a_r/arm_head.S TARGET_DIRECTORY arch
  PROPERTIES HEADER_FILE_ONLY TRUE)

# arm_a_r registers the default table later. Do not compile it for this chip.
set_source_files_properties(
  ${CMAKE_CURRENT_LIST_DIR}/../arm_a_r/arm_vectortab.S TARGET_DIRECTORY nuttx
  PROPERTIES HEADER_FILE_ONLY TRUE)

# The core has no CP15: the cache operations are in pp502x_cache.c.
set_source_files_properties(
  ${CMAKE_CURRENT_LIST_DIR}/../arm_a_r/arm_cache.c
  ${CMAKE_CURRENT_LIST_DIR}/../arm_a_r/cp15_cacheops.c TARGET_DIRECTORY arch
  PROPERTIES HEADER_FILE_ONLY TRUE)

target_sources(nuttx PRIVATE pp502x_head.S)

set(SRCS
    pp502x_allocateheap.c
    pp502x_cache.c
    pp502x_decodeirq.c
    pp502x_gpio.c
    pp502x_irq.c
    pp502x_lowsetup.c
    pp502x_serial.c)

if(NOT CONFIG_SCHED_TICKLESS)
  list(APPEND SRCS pp502x_timerisr.c)
endif()

if(NOT CONFIG_ARCH_IDLE_CUSTOM)
  list(APPEND SRCS pp502x_idle.c)
endif()

if(CONFIG_PP502X_I2C)
  list(APPEND SRCS pp502x_i2c.c)
endif()

if(CONFIG_PP502X_PWM)
  list(APPEND SRCS pp502x_pwm.c)
endif()

if(CONFIG_PP502X_ONESHOT)
  list(APPEND SRCS pp502x_oneshot.c)
endif()

target_sources(arch PRIVATE ${SRCS} ../arm_a_r/arm_nommuhead.S)
