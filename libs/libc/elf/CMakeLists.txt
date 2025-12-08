# ##############################################################################
# libs/libc/elf/CMakeLists.txt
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

if(CONFIG_LIBC_ELF)

  list(
    APPEND
    SRCS
    elf_addrenv.c
    elf_bind.c
    elf_depend.c
    elf_init.c
    elf_iobuffer.c
    elf_load.c
    elf_loadhdrs.c
    elf_verify.c
    elf_read.c
    elf_registry.c
    elf_sections.c
    elf_symbols.c
    elf_symtab.c
    elf_uninit.c
    elf_unload.c
    elf_gethandle.c
    elf_getsymbol.c
    elf_insert.c
    elf_remove.c)

  if(NOT CONFIG_TRICORE_TOOLCHAIN_TASKING)
    list(APPEND SRCS elf_globals.S)
    set(ELF_LD_SCRIPT_TMP "${NUTTX_BINARY_DIR}/gnu-elf.ld")

    nuttx_generate_preprocess_target(
      SOURCE_FILE ${NUTTX_DIR}/libs/libc/elf/gnu-elf.ld.in TARGET_FILE
      ${ELF_LD_SCRIPT_TMP})

    add_custom_target(elfldscript_tmp DEPENDS ${ELF_LD_SCRIPT_TMP})
    add_dependencies(nuttx elfldscript_tmp)
    add_dependencies(apps_post elfldscript_tmp)
  endif()

  target_sources(c PRIVATE ${SRCS})
endif()
