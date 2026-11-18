# ##############################################################################
# arch/mips/src/mips32/CMakeLists.txt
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
    fork.S
    mips_syscall0.S
    mips_copystate.c
    mips_doirq.c
    mips_initialstate.c
    mips_irq.c
    mips_registerdump.c
    mips_saveusercontext.c
    mips_swint0.c
    mips_switchcontext.c
    mips_fork.c)

if(NOT CONFIG_DISABLE_SIGNALS)
  list(APPEND SRCS mips_schedulesigaction.c mips_sigdeliver.c)
endif()

if(CONFIG_MIPS32_CP0_TIMER)
  list(APPEND SRCS mips_cp0timer.c)
endif()

target_sources(arch PRIVATE ${SRCS})
