# ##############################################################################
# syscall/CMakeLists.txt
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
include(nuttx_syscall_utils)

# Get all the system call CSV files
set(SYSCALLFILES)
list(APPEND SYSCALLFILES ${NUTTX_DIR}/syscall/syscall.csv)
if(NOT CONFIG_LIB_SYSCALL_FILES STREQUAL "")
  foreach(file IN LISTS CONFIG_LIB_SYSCALL_FILES)
    list(APPEND SYSCALLFILES "${NUTTX_DIR}/${file}")
  endforeach()
endif()

# Parse CSV file to get expected output source files for each target
parse_syscall_csv(SYSCALLS ${SYSCALLFILES})

if(CONFIG_LIB_SYSCALL_WRAPPER OR CONFIG_LIB_SYSCALL)
  # generate the host tool
  nuttx_build_host_target(mksyscall ${NUTTX_DIR}/tools/mksyscall.c)

  # generate the syscall lookup table
  generate_syscall_files(
    OUTPUT_VAR
    GENERATED_LOOKUP
    MODE
    LOOKUP
    OUTPATH
    ${CMAKE_CURRENT_BINARY_DIR}
    CSV_FILES
    ${SYSCALLFILES})

  set(LOOKUPFILE "${CMAKE_BINARY_DIR}/include/syscall_lookup.h")
  add_custom_command(
    OUTPUT ${LOOKUPFILE}
    COMMAND cp ${CMAKE_CURRENT_BINARY_DIR}/syscall_lookup.h ${LOOKUPFILE}
    DEPENDS ${GENERATED_LOOKUP}
    COMMENT "Copying syscall_lookup.h to include"
    VERBATIM)

  add_custom_target(syscall_lookup_header DEPENDS ${LOOKUPFILE})
  add_dependencies(nuttx_context syscall_lookup_header)
endif()

if(CONFIG_LIB_SYSCALL)
  # The proxies trap into the kernel with sys_callN(), which a flat build does
  # not have: there, the kernel and the applications are linked into a single
  # image and call each other directly.

  if(NOT CONFIG_BUILD_FLAT)
    add_subdirectory(proxies)
  endif()

  add_subdirectory(stubs)

  target_sources(stubs PRIVATE syscall_stublookup.c)

  if(CONFIG_SCHED_INSTRUMENTATION_SYSCALL)
    if(NOT CONFIG_BUILD_FLAT)
      target_sources(proxies PRIVATE syscall_names.c)
    endif()
    target_sources(stubs PRIVATE syscall_names.c)
  endif()
endif()

if(CONFIG_LIB_SYSCALL_WRAPPER)
  add_subdirectory(wraps)
  target_sources(wraps PRIVATE syscall_names.c)
endif()
