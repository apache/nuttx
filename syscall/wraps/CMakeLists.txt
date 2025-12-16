# ##############################################################################
# syscall/wraps/CMakeLists.txt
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
nuttx_add_kernel_library(wraps)

list(TRANSFORM SYSCALLS PREPEND "${CMAKE_CURRENT_BINARY_DIR}/WRAP_")

# generate files
add_custom_command(
  OUTPUT ${SYSCALLS}
  COMMAND ${NUTTX_BINARY_DIR}/bin_host/mksyscall -w
          ${CMAKE_CURRENT_LIST_DIR}/../syscall.csv
  WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}
  DEPENDS mksyscall)

set(WRAP_LD_CMD "${CMAKE_BINARY_DIR}/syscall_wraps.ldcmd")

# On sim the final link also contains the host objects, which must keep calling
# the host libc, so only the partial link of nuttx.rel is wrapped.  On the other
# targets every object is renamed by the wrapsymbol host tool right after it is
# compiled (see the top-level CMakeLists.txt).

if(CONFIG_ARCH_SIM)
  get_target_property(NUTTX_INCLUDES nuttx NUTTX_INCLUDE_DIRECTORIES)
  list(TRANSFORM NUTTX_INCLUDES PREPEND -I)
  add_custom_command(
    OUTPUT ${WRAP_LD_CMD}
    COMMAND
      ${PREPROCESS} -I${CMAKE_BINARY_DIR}/include -I${NUTTX_DIR}/include
      -I${NUTTX_CHIP_ABS_DIR} ${NUTTX_INCLUDES}
      ${CMAKE_CURRENT_LIST_DIR}/../syscall_wraps.h > ${WRAP_LD_CMD}tmp
    COMMAND
      bash -c
      "sed -e '1,/WRAPOPTSTARTS/d' -e '/^#/d' -e 's/--wrap /-Wl,--wrap=/g' ${WRAP_LD_CMD}tmp > ${WRAP_LD_CMD}"
    DEPENDS ${CMAKE_CURRENT_LIST_DIR}/../syscall_wraps.h
    VERBATIM)

  add_custom_target(wrap_ld_cmd DEPENDS ${WRAP_LD_CMD})
  add_dependencies(wraps wrap_ld_cmd)
  set_property(GLOBAL APPEND PROPERTY NUTTX_SIM_REL_LINK_OPTIONS
                                      "@${WRAP_LD_CMD}")
else()
  set(SYSCALLWRAPS "${CMAKE_BINARY_DIR}/wrapsymbol.cmd")

  nuttx_build_host_target(wrapsymbol ${NUTTX_DIR}/tools/wrapsymbol.c)

  nuttx_generate_preprocess_target(
    SOURCE_FILE ${CMAKE_CURRENT_LIST_DIR}/../syscall_wraps.h TARGET_FILE
    ${SYSCALLWRAPS}tmp)

  add_custom_command(
    OUTPUT ${SYSCALLWRAPS}
    COMMAND
      bash -c
      "sed -e '1,/WRAPOPTSTARTS/d' -e '/^#/d' -e 's/--wrap /--wrap=/g' ${SYSCALLWRAPS}tmp > ${SYSCALLWRAPS}"
    DEPENDS ${SYSCALLWRAPS}tmp wrapsymbol
    VERBATIM)

  add_custom_target(syscallwraps DEPENDS ${SYSCALLWRAPS})
  add_dependencies(nuttx_context syscallwraps)
endif()

# add sources to target
target_sources(wraps PRIVATE ${SYSCALLS})
