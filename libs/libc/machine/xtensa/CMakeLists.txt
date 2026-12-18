# ##############################################################################
# libs/libc/machine/xtensa/CMakeLists.txt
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
if(CONFIG_LIBC_ARCH_ELF)
  list(APPEND CSRCS arch_elf.c)
endif()

if(CONFIG_XTENSA_DISABLE_HW_ATOMICS)
  list(APPEND CSRCS arch_atomic_lock.c)
endif()

if(CONFIG_XTENSA_MEMCPY)
  list(APPEND CSRCS arch_memcpy.S)
endif()

if(CONFIG_XTENSA_MEMMOVE)
  list(APPEND CSRCS arch_memmove.S)
endif()

if(CONFIG_XTENSA_MEMSET)
  list(APPEND CSRCS arch_memset.S)
endif()

if(CONFIG_ARCH_SETJMP_H)
  list(APPEND CSRCS arch_setjmp.S)
endif()

if(CONFIG_XTENSA_STRCPY)
  list(APPEND CSRCS arch_strcpy.S)
endif()

if(CONFIG_XTENSA_STRLEN)
  list(APPEND CSRCS arch_strlen.S)
endif()

if(CONFIG_XTENSA_STRNCPY)
  list(APPEND CSRCS arch_strncpy.S)
endif()

if(CONFIG_XTENSA_STRCMP)
  list(APPEND CSRCS arch_strcmp.S)
endif()

if(CONFIG_XTENSA_MEMCMP)
  list(APPEND CSRCS arch_memcmp.S)
endif()

if(CONFIG_XTENSA_MEMCHR)
  list(APPEND CSRCS arch_memchr.S)
endif()

if(CONFIG_XTENSA_STRCHR)
  list(APPEND CSRCS arch_strchr.S)
endif()

if(CONFIG_XTENSA_STRRCHR)
  list(APPEND CSRCS arch_strrchr.S)
endif()

if(CONFIG_XTENSA_STRNCMP)
  list(APPEND CSRCS arch_strncmp.S)
endif()

if(CONFIG_XTENSA_STRNLEN)
  list(APPEND CSRCS arch_strnlen.S)
endif()

if(CONFIG_XTENSA_STRCHRNUL)
  list(APPEND CSRCS arch_strchrnul.S)
endif()

if(CONFIG_XTENSA_STPCPY)
  list(APPEND CSRCS arch_stpcpy.S)
endif()

if(CONFIG_XTENSA_STPNCPY)
  list(APPEND CSRCS arch_stpncpy.S)
endif()

if(CONFIG_XTENSA_STRCAT)
  list(APPEND CSRCS arch_strcat.S)
endif()

if(NOT CONFIG_PROFILE_NONE)
  list(APPEND CSRCS arch_mcount.c)
endif()

target_sources(c PRIVATE ${CSRCS})
