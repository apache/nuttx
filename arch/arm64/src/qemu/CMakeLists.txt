# ##############################################################################
# arch/arm64/src/qemu/CMakeLists.txt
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
set(SRCS qemu_boot.c qemu_serial.c)

if(CONFIG_ARCH_EARLY_PRINT)
  list(APPEND SRCS qemu_lowputc.S)
endif()
if(CONFIG_ARCH_USE_TEXT_HEAP)
  list(APPEND SRCS qemu_textheap.c)
endif()
if(CONFIG_PM)
  list(APPEND SRCS qemu_pminitialize.c)
endif()
if(CONFIG_ARCH_IDLE_CUSTOM)
  list(APPEND SRCS qemu_idle.c)
endif()
if(CONFIG_RTC_PL031)
  list(APPEND SRCS qemu_rtc.c)
endif()
target_sources(arch PRIVATE ${SRCS})
