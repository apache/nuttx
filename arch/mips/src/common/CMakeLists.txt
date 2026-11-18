# ##############################################################################
# arch/mips/src/common/CMakeLists.txt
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
    mips_allocateheap.c
    mips_createstack.c
    mips_exit.c
    mips_getintstack.c
    mips_initialize.c
    mips_lowputs.c
    mips_modifyreg8.c
    mips_modifyreg16.c
    mips_modifyreg32.c
    mips_nputs.c
    mips_releasestack.c
    mips_stackframe.c
    mips_usestack.c)

if(NOT CONFIG_ARCH_IDLE_CUSTOM)
  list(APPEND SRCS mips_idle.c)
endif()

target_sources(arch PRIVATE ${SRCS})
