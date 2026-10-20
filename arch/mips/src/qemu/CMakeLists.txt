# ##############################################################################
# arch/mips/src/qemu/CMakeLists.txt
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

# The start-up "head" file.  Malta is a flat build, so it carries no crt0 /
# STARTUP_OBJS: head is linked into the arch archive and pulled in by the ld
# script's ENTRY(__start).

set(SRCS qemu_head.S)

list(
  APPEND
  SRCS
  qemu_start.c
  qemu_irq.c
  qemu_decodeirq.c
  qemu_exception.c
  qemu_serial.c
  qemu_i8259.c
  qemu_timer.c)

# Malta has no Ethernet driver to provide mips_netinitialize()

if(CONFIG_NET)
  list(APPEND SRCS ${CMAKE_CURRENT_LIST_DIR}/../common/mips_etherstub.c)
endif()

target_sources(arch PRIVATE ${SRCS})
