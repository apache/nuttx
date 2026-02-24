# ##############################################################################
# arch/sparc/src/s698pm/CMakeLists.txt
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

target_sources(nuttx PRIVATE s698pm_head.S)

set(SRCS s698pm_exceptions.S s698pm-lowconsole.c s698pm-lowinit.c
         s698pm-serial.c s698pm-irq.c s698pm_tim.c)

if(CONFIG_TIMER)
  list(APPEND SRCS s698pm_tim_lowerhalf.c)
endif()

if(CONFIG_S698PM_WDG)
  list(APPEND SRCS s698pm_wdg.c)
endif()

if(NOT CONFIG_SCHED_TICKLESS)
  list(APPEND SRCS s698pm-timerisr.c)
else()
  list(APPEND SRCS s698pm_tickless.c)
endif()

if(CONFIG_S698PM_ONESHOT)
  list(APPEND SRCS s698pm_oneshot.c s698pm_oneshot_lowerhalf.c)
endif()

if(CONFIG_S698PM_FREERUN)
  list(APPEND SRCS s698pm_freerun.c)
endif()

if(CONFIG_SMP)
  list(APPEND SRCS s698pm_cpustart.c s698pm_cpucall.c s698pm_cpuidlestack.c)
endif()

if(CONFIG_ARCH_HAVE_MULTICPU)
  list(APPEND SRCS s698pm_cpuindex.c)
endif()

target_sources(arch PRIVATE ${SRCS})
