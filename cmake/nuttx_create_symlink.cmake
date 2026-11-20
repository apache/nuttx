# ##############################################################################
# cmake/nuttx_create_symlink.cmake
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

# Check once per configuration whether the host can create symbolic links.
# Called before the build tree is generated so that a single message replaces
# the failure of every link created afterwards.

function(nuttx_check_symlink_support)
  get_property(probed GLOBAL PROPERTY NUTTX_SYMLINK_PROBED)
  if(probed)
    return()
  endif()
  set_property(GLOBAL PROPERTY NUTTX_SYMLINK_PROBED true)

  # Probe a directory link: a directory is what the build copies when it cannot
  # link, and a copy is the case that goes stale afterwards.  The probe stays
  # inside the build directory, so nothing outside can be touched while removing
  # it.
  set(probe_dir ${NUTTX_BINARY_DIR}/symlink_probe)
  file(REMOVE_RECURSE ${probe_dir})
  file(MAKE_DIRECTORY ${probe_dir}/target)
  file(
    CREATE_LINK ${probe_dir}/target ${probe_dir}/link
    RESULT probe_result
    SYMBOLIC)
  file(REMOVE_RECURSE ${probe_dir})

  if(NOT probe_result STREQUAL "0")
    if(CMAKE_HOST_WIN32)
      message(
        WARNING "nuttx: symbolic links cannot be created"
                " (${probe_result}), files will be copied instead."
                "  Please enable the Windows Developer Mode"
                "  For Windows 11 versions prior to 25H2:"
                "     Settings → Privacy & security → Developer options"
                "  For Windows 11 25H2 and later:"
                "     Settings → System → Advanced → For developers"
                " or"
                " run the configuration from an elevated prompt, then"
                " configure again.  Without symbolic links the build"
                " copies directories, and a copy is a snapshot taken"
                " at configuration time: editing a file such as"
                " board.h afterwards does not reach the build until"
                " you configure again.")
    else()
      message(
        WARNING "nuttx: symbolic links cannot be created"
                " (${probe_result}), files will be copied instead."
                "  A copy is a snapshot taken at configuration time,"
                " so editing the sources afterwards does not reach the"
                " build until you configure again.")
    endif()
  endif()
endfunction()

function(nuttx_create_symlink old new)
  # Remove an old link itself.  With CMP0205 NEW, CMake 4.3.0 and 4.3.1 remove
  # the content of the directory that the old link points to.
  if(IS_SYMLINK ${new})
    file(REMOVE ${new})
  endif()

  # Try a symbolic link on every host and copy only when it cannot be created: a
  # Windows symbolic link needs Developer Mode or elevation, and an MSYS
  # emulated link is invisible to native tools such as the cross compiler.
  get_filename_component(new_dir ${new} DIRECTORY)
  file(MAKE_DIRECTORY ${new_dir})

  # COPY_ON_ERROR is not used on purpose: with CMake 4.2 and older it leaves an
  # empty destination directory when the source is a directory, see
  # https://cmake.org/cmake/help/latest/policy/CMP0205.html
  file(
    CREATE_LINK ${old} ${new}
    RESULT symlink_result
    SYMBOLIC)

  if(NOT symlink_result STREQUAL "0")
    message(STATUS "nuttx_create_symlink: ${new} -> ${old} failed"
                   " (${symlink_result}), copying instead")

    if(IS_DIRECTORY ${old})
      execute_process(COMMAND ${CMAKE_COMMAND} -E copy_directory ${old} ${new})
    else()
      execute_process(COMMAND ${CMAKE_COMMAND} -E copy ${old} ${new})
    endif()
  endif()
endfunction()
