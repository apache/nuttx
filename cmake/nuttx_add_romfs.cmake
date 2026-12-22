# ##############################################################################
# cmake/nuttx_add_romfs.cmake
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

# Custom target to hold global ROMFS data
add_custom_target(romfs_holder)

function(add_board_rcsrcs)
  set_property(
    TARGET board
    APPEND
    PROPERTY BOARD_RCSRCS ${ARGN})
endfunction()

function(add_board_rcraws)
  set_property(
    TARGET board
    APPEND
    PROPERTY BOARD_RCRAWS ${ARGN})
endfunction()

# ~~~
# add_dynamic_rcsrcs & add_dynamic_rcraws
# provide a way to add dynamic ROMFS data
# which generate during the build process
# to the final romfs_holder target
# ~~~
function(add_dynamic_rcsrcs)
  cmake_parse_arguments(R "" "" "SRCS;DEPENDS" ${ARGN})
  set_property(
    TARGET romfs_holder
    APPEND
    PROPERTY DYN_RCSRCS ${R_SRCS})
  set_property(
    TARGET romfs_holder
    APPEND
    PROPERTY DYN_DEPS ${R_DEPENDS})
endfunction()

function(add_dynamic_rcraws)
  cmake_parse_arguments(R "" "" "RAWS;DEPENDS" ${ARGN})
  set_property(
    TARGET romfs_holder
    APPEND
    PROPERTY DYN_RCRAWS ${R_RAWS})
  set_property(
    TARGET romfs_holder
    APPEND
    PROPERTY DYN_DEPS ${R_DEPENDS})
endfunction()

# ~~~
# nuttx_add_romfs
#
# Description:
#   Generates a ROMFS image in a C array, which is built to an OBJECT library.
#
# Parameters:
#   NAME    : determines the romfs label and name of target (romfs_${NAME})
#   HEADER  : option to indicate that a .h file is to be generated instead of a .c
#   PREFIX  : optional prefix to add to image name (as romfs_${PREFIX}.img)
#   NONCONST: option to indicate the array should be non-const
#   DEPENDS : list of targets that should be depended on
# ~~~

function(nuttx_add_romfs)
  nuttx_parse_function_args(
    FUNC
    nuttx_add_romfs
    ONE_VALUE
    NAME
    MOUNTPOINT
    PATH
    PREFIX
    OPTIONS
    HEADER
    NONCONST
    MULTI_VALUE
    DEPENDS
    RCSRCS
    RCRAWS
    REQUIRED
    NAME
    ARGN
    ${ARGN})

  if(NOT PATH AND NOT FILES)
    message(FATAL_ERROR "Either PATH or FILES must be specified")
  endif()

  if(TARGET board)
    get_property(
      board_rcsrcs
      TARGET board
      PROPERTY BOARD_RCSRCS)
    get_property(
      board_rcraws
      TARGET board
      PROPERTY BOARD_RCRAWS)
    list(PREPEND RCSRCS ${board_rcsrcs})
    list(PREPEND RCRAWS ${board_rcraws})
  endif()

  foreach(rcsrc ${RCSRCS})
    if(IS_ABSOLUTE ${rcsrc})
      string(REGEX REPLACE "^(.*)/etc(/.*)?$" "\\1" SOURCE_ETC_PREFIX
                           "${rcsrc}")
      string(REGEX REPLACE "^.*/(etc(/.*)?)$" "\\1" REMAINING_PATH "${rcsrc}")
      string(REGEX REPLACE "^/" "" SOURCE_ETC_SUFFIX "${REMAINING_PATH}")
    else()
      set(SOURCE_ETC_PREFIX ${CMAKE_CURRENT_SOURCE_DIR})
      set(SOURCE_ETC_SUFFIX ${rcsrc})
    endif()

    get_filename_component(rcpath ${SOURCE_ETC_SUFFIX} DIRECTORY)
    if(NOT EXISTS ${CMAKE_CURRENT_BINARY_DIR}/${rcpath})
      file(MAKE_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/${rcpath})
    endif()
    nuttx_generate_preprocess_target(
      SOURCE_FILE
      ${SOURCE_ETC_PREFIX}/${SOURCE_ETC_SUFFIX}
      TARGET_FILE
      ${CMAKE_CURRENT_BINARY_DIR}/${SOURCE_ETC_SUFFIX}
      DEPENDS
      nuttx_context
      ${DEPENDS})
    list(APPEND DEPENDS ${CMAKE_CURRENT_BINARY_DIR}/${SOURCE_ETC_SUFFIX})
  endforeach()

  foreach(rcraw ${RCRAWS})

    if(IS_ABSOLUTE ${rcraw})
      string(REGEX REPLACE "^(.*)/etc(/.*)?$" "\\1" SOURCE_ETC_PREFIX
                           "${rcraw}")
      string(REGEX REPLACE "^.*/(etc(/.*)?)$" "\\1" REMAINING_PATH "${rcraw}")
      string(REGEX REPLACE "^/" "" SOURCE_ETC_SUFFIX "${REMAINING_PATH}")
    else()
      set(SOURCE_ETC_PREFIX ${CMAKE_CURRENT_SOURCE_DIR})
      set(SOURCE_ETC_SUFFIX ${rcraw})
    endif()

    if(IS_DIRECTORY ${SOURCE_ETC_PREFIX}/${SOURCE_ETC_SUFFIX})
      # Depend on the files inside (dir mtime ignores content edits); use a
      # stamp output because copy_directory may leave the dir mtime unchanged
      # and Ninja's restat would then skip the romfs rule.  The stamp lives
      # outside the etc staging root: the pack step copies that whole tree, so a
      # stamp inside it would ship in the image.
      file(
        GLOB_RECURSE rcraw_dir_files
        LIST_DIRECTORIES true
        CONFIGURE_DEPENDS ${SOURCE_ETC_PREFIX}/${SOURCE_ETC_SUFFIX}/*)
      string(REGEX REPLACE "/+$" "" rcraw_dir "${SOURCE_ETC_SUFFIX}")
      set(rcraw_stamp
          ${CMAKE_CURRENT_BINARY_DIR}/.romfs_stamps/${rcraw_dir}.stamp)
      file(MAKE_DIRECTORY
           ${CMAKE_CURRENT_BINARY_DIR}/.romfs_stamps/${rcraw_dir})
      add_custom_command(
        OUTPUT ${rcraw_stamp}
        COMMAND ${CMAKE_COMMAND} -E rm -rf
                ${CMAKE_CURRENT_BINARY_DIR}/${SOURCE_ETC_SUFFIX}
        COMMAND ${CMAKE_COMMAND} -E make_directory
                ${CMAKE_CURRENT_BINARY_DIR}/${SOURCE_ETC_SUFFIX}
        COMMAND
          ${CMAKE_COMMAND} -E copy_directory
          ${SOURCE_ETC_PREFIX}/${SOURCE_ETC_SUFFIX}
          ${CMAKE_CURRENT_BINARY_DIR}/${SOURCE_ETC_SUFFIX}
        COMMAND ${CMAKE_COMMAND} -E touch ${rcraw_stamp}
        DEPENDS ${SOURCE_ETC_PREFIX}/${SOURCE_ETC_SUFFIX} ${rcraw_dir_files})
      list(APPEND DEPENDS ${rcraw_stamp})
    else()
      list(APPEND DEPENDS ${SOURCE_ETC_PREFIX}/${SOURCE_ETC_SUFFIX})
      configure_file(${SOURCE_ETC_PREFIX}/${SOURCE_ETC_SUFFIX}
                     ${CMAKE_CURRENT_BINARY_DIR}/${SOURCE_ETC_SUFFIX} COPYONLY)
    endif()
  endforeach()

  if(HEADER)
    set(EXTENSION h)
  else()
    set(EXTENSION c)
  endif()

  if(PREFIX)
    set(IMGNAME ${PREFIX}.img)
  else()
    set(IMGNAME romfs.img)
  endif()

  # The array is const and aligned, unless the caller gives NONCONST

  if(NONCONST)
    set(CONST_COMMANDS)
  else()
    set(CONST_COMMANDS
        COMMAND sed -E -e
        "s/^unsigned char/const unsigned char aligned_data\\(4\\)/g"
        romfs_${NAME}.${EXTENSION} > romfs_${NAME}.tmp && mv romfs_${NAME}.tmp
        romfs_${NAME}.${EXTENSION} COMMAND bash -c
        'echo \"\#include <nuttx/compiler.h>\" | cat - romfs_${NAME}.${EXTENSION} > romfs_${NAME}.tmp && mv romfs_${NAME}.tmp romfs_${NAME}.${EXTENSION}'
    )
  endif()

  add_custom_command(
    OUTPUT romfs_${NAME}.${EXTENSION}
    COMMAND ${CMAKE_COMMAND} -E rm -rf romfs_${NAME}
    COMMAND ${CMAKE_COMMAND} -E make_directory romfs_${NAME}
    COMMAND if \[ \"${PATH}\" != \"\" \]; then ${CMAKE_COMMAND} -E
            copy_directory ${PATH} romfs_${NAME} \; fi
    COMMAND genromfs -f ${IMGNAME} -d romfs_${NAME} -V ${NAME}
    COMMAND xxd -i ${IMGNAME} romfs_${NAME}.${EXTENSION} ${CONST_COMMANDS}
    DEPENDS ${DEPENDS})

  if(NOT HEADER)
    add_custom_target(target-romfs DEPENDS ${DEPENDS})
    nuttx_add_aux_library(romfs_${NAME})
    target_sources(romfs_${NAME} PRIVATE romfs_${NAME}.${EXTENSION})
    add_dependencies(romfs_${NAME} target-romfs)
  endif()
endfunction()

# nuttx_add_cromfs Generates a CROMFS image in a C array, which is built to an
# OBJECT library.
#
# Parameters: - NAME: determines the name of target (cromfs_${NAME}) - PATH: the
# directory that will be used to create the CROMFS - FILES: paths to files to
# copy into CROMFS - DEPENDS: list of targets that should be depended on

function(nuttx_add_cromfs)
  nuttx_parse_function_args(
    FUNC
    nuttx_add_cromfs
    ONE_VALUE
    NAME
    MOUNTPOINT
    PATH
    MULTI_VALUE
    DEPENDS
    FILES
    OPTIONS
    REQUIRED
    NAME
    ARGN
    ${ARGN})

  if(NOT PATH AND NOT FILES)
    message(FATAL_ERROR "Either PATH or FILES must be specified")
  endif()

  add_custom_command(
    OUTPUT cromfs_${NAME}.c
    COMMAND ${CMAKE_COMMAND} -E make_directory cromfs_${NAME}
    COMMAND if \[ \"${PATH}\" != \"\" \]; then ${CMAKE_COMMAND} -E
            copy_directory ${PATH} cromfs_${NAME} \; fi
    COMMAND if \[ \"${FILES}\" != \"\" \]; then ${CMAKE_COMMAND} -E copy
            ${FILES} cromfs_${NAME} \; fi
    COMMAND ${NUTTX_BINARY_DIR}/bin_host/gencromfs cromfs_${NAME}
            cromfs_${NAME}.c
    DEPENDS ${DEPENDS})

  add_library(cromfs_${NAME} OBJECT cromfs_${NAME}.c)
  nuttx_add_library_internal(cromfs_${NAME})
endfunction()

# ~~~
# The files of romfs may be added in
# ANY PROCESS IN ANY DIRECTORY,
# so we process all the targets at the end.
# ~~~
function(process_all_directory_romfs)

  # have we enabled etc romfs?
  if(NOT CONFIG_ETC_ROMFS)
    return()
  endif()

  # have we generated romfs yet?
  if(TARGET target-romfs)
    return()
  endif()

  # Is there a etc folder?
  if(NOT EXISTS ${CMAKE_CURRENT_BINARY_DIR}/etc)
    return()
  endif()

  # collect all ROMFS files
  get_property(
    board_rcsrcs
    TARGET board
    PROPERTY BOARD_RCSRCS)
  get_property(
    board_rcraws
    TARGET board
    PROPERTY BOARD_RCRAWS)

  get_property(
    dyn_rcsrcs
    TARGET romfs_holder
    PROPERTY DYN_RCSRCS)
  get_property(
    dyn_rcraws
    TARGET romfs_holder
    PROPERTY DYN_RCRAWS)

  list(PREPEND RCSRCS ${board_rcsrcs} ${dyn_rcsrcs})
  list(PREPEND RCRAWS ${board_rcraws} ${dyn_rcraws})

  # Auto-generate /etc/passwd at build time if configured
  if(CONFIG_BOARD_ETC_ROMFS_PASSWD_ENABLE)
    # Host tools are POSIX shell scripts (same as Make/configure.sh).  Invoke
    # them via an explicit interpreter so CMake works on Linux, macOS, MSYS2,
    # and Cygwin — not only when the script path is marked executable.
    if(NOT NUTTX_POSIX_SHELL)
      find_program(NUTTX_POSIX_SHELL NAMES sh bash)
    endif()
    if(NOT NUTTX_POSIX_SHELL)
      message(
        FATAL_ERROR
          "ROMFS passwd generation requires a POSIX shell (sh or bash). "
          "On Windows, configure and build from the MSYS2 or Cygwin environment."
      )
    endif()

    execute_process(
      COMMAND ${NUTTX_POSIX_SHELL} "${NUTTX_DIR}/tools/update_romfs_password.sh"
              "${NUTTX_DIR}/.config" RESULT_VARIABLE _cred_rc)
    if(NOT _cred_rc EQUAL 0)
      message(FATAL_ERROR "update_romfs_password.sh failed (rc=${_cred_rc})")
    endif()

    file(
      STRINGS "${NUTTX_DIR}/.config" _passwd_line
      REGEX "^CONFIG_BOARD_ETC_ROMFS_PASSWD_PASSWORD="
      LIMIT_COUNT 1)
    if(_passwd_line MATCHES "^CONFIG_BOARD_ETC_ROMFS_PASSWD_PASSWORD=(.*)$")
      set(CONFIG_BOARD_ETC_ROMFS_PASSWD_PASSWORD "${CMAKE_MATCH_1}")
      string(STRIP "${CONFIG_BOARD_ETC_ROMFS_PASSWD_PASSWORD}"
                   CONFIG_BOARD_ETC_ROMFS_PASSWD_PASSWORD)
      string(REGEX
             REPLACE "^\"(.*)\"$" "\\1" CONFIG_BOARD_ETC_ROMFS_PASSWD_PASSWORD
                     "${CONFIG_BOARD_ETC_ROMFS_PASSWD_PASSWORD}")
    endif()

    if("${CONFIG_BOARD_ETC_ROMFS_PASSWD_PASSWORD}" STREQUAL "")
      message(
        FATAL_ERROR
          "\n"
          "  BUILD ERROR: Root password not set.\n"
          "\n"
          "  Run make menuconfig and set:\n"
          "    Board Selection -> Auto-generate /etc/passwd -> Root password\n"
          "\n"
          "  For TEA keys, either enable random generation in the same menu,\n"
          "  or set CONFIG_FSUTILS_PASSWD_KEY1..4 under Application Configuration\n"
          "  -> File System Utilities -> Password file support.\n"
          "\n"
          "  Password and keys are not saved in defconfig.\n")
    endif()

    if(CONFIG_FSUTILS_PASSWD_PBKDF2_ITERATIONS)
      set(MKPASSWD_ITERATIONS ${CONFIG_FSUTILS_PASSWD_PBKDF2_ITERATIONS})
    else()
      set(MKPASSWD_ITERATIONS 10000)
    endif()

    # Determine host executable suffix (.exe on Windows, empty elsewhere)
    if(CMAKE_HOST_WIN32)
      set(HOST_EXE_SUFFIX .exe)
    else()
      set(HOST_EXE_SUFFIX "")
    endif()

    # Locate a host C compiler to build the mkpasswd tool
    find_program(HOST_CC NAMES cc gcc clang REQUIRED)

    # Build mkpasswd.c as a host binary in the CMake build directory and keep
    # the source tree clean.
    set(MKPASSWD_SRC ${NUTTX_DIR}/tools/mkpasswd.c)
    set(MKPASSWD_BIN ${NUTTX_BINARY_DIR}/tools/mkpasswd${HOST_EXE_SUFFIX})

    if(NOT TARGET build_host_mkpasswd)
      add_custom_command(
        OUTPUT ${MKPASSWD_BIN}
        COMMAND ${CMAKE_COMMAND} -E make_directory ${NUTTX_BINARY_DIR}/tools
        COMMAND ${HOST_CC} -o ${MKPASSWD_BIN} ${MKPASSWD_SRC}
        DEPENDS ${MKPASSWD_SRC}
        COMMENT "Building host tool: mkpasswd")
      add_custom_target(build_host_mkpasswd DEPENDS ${MKPASSWD_BIN})
    endif()

    set(GENPASSWD_OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/etc/passwd)
    set(GENPASSWD_OUTPUTS ${GENPASSWD_OUTPUT})
    if(CONFIG_BOARD_ETC_ROMFS_PASSWD_EXTRA_ENABLE
       AND CONFIG_BOARD_ETC_ROMFS_PASSWD_EXTRA_SUDOERS)
      set(GENSUDOERS_OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/etc/sudoers)
      list(APPEND GENPASSWD_OUTPUTS ${GENSUDOERS_OUTPUT})
    endif()

    add_custom_command(
      OUTPUT ${GENPASSWD_OUTPUTS}
      COMMAND ${CMAKE_COMMAND} -E make_directory ${CMAKE_CURRENT_BINARY_DIR}/etc
      COMMAND
        ${NUTTX_POSIX_SHELL} ${NUTTX_DIR}/tools/board_romfs_mkpasswd.sh
        ${NUTTX_DIR} ${CMAKE_CURRENT_BINARY_DIR}/.romfs_passwd.txt
        ${MKPASSWD_BIN} ${GENPASSWD_OUTPUT} --user
        "${CONFIG_BOARD_ETC_ROMFS_PASSWD_USER}" --uid
        ${CONFIG_BOARD_ETC_ROMFS_PASSWD_UID} --gid
        ${CONFIG_BOARD_ETC_ROMFS_PASSWD_GID} --home
        "${CONFIG_BOARD_ETC_ROMFS_PASSWD_HOME}"
      DEPENDS ${MKPASSWD_BIN} ${NUTTX_DIR}/.config
              ${NUTTX_DIR}/tools/board_romfs_mkpasswd.sh
      COMMENT "Generating /etc/passwd with PBKDF2 hash")

    add_custom_target(generate_passwd DEPENDS ${GENPASSWD_OUTPUTS})
    add_dependencies(generate_passwd build_host_mkpasswd)
    list(APPEND RCRAWS ${GENPASSWD_OUTPUTS})
    list(APPEND dyn_deps generate_passwd)
  endif()

  # init dynamic dependencies

  get_property(
    dyn_deps
    TARGET romfs_holder
    PROPERTY DYN_DEPS)

  # precompile all rcsrcs
  foreach(rcsrc ${RCSRCS})
    if(IS_ABSOLUTE ${rcsrc})
      string(REGEX REPLACE "^(.*)/etc(/.*)?$" "\\1" SOURCE_ETC_PREFIX
                           "${rcsrc}")
      string(REGEX REPLACE "^.*/(etc(/.*)?)$" "\\1" REMAINING_PATH "${rcsrc}")
      string(REGEX REPLACE "^/" "" SOURCE_ETC_SUFFIX "${REMAINING_PATH}")
    else()
      set(SOURCE_ETC_PREFIX ${CMAKE_CURRENT_SOURCE_DIR})
      set(SOURCE_ETC_SUFFIX ${rcsrc})
    endif()

    get_filename_component(rcpath ${SOURCE_ETC_SUFFIX} DIRECTORY)
    if(NOT EXISTS ${CMAKE_CURRENT_BINARY_DIR}/${rcpath})
      file(MAKE_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/${rcpath})
    endif()
    nuttx_generate_preprocess_target(
      SOURCE_FILE
      ${SOURCE_ETC_PREFIX}/${SOURCE_ETC_SUFFIX}
      TARGET_FILE
      ${CMAKE_CURRENT_BINARY_DIR}/${SOURCE_ETC_SUFFIX}
      DEPENDS
      nuttx_context
      ${dyn_deps})
    list(APPEND DEPENDS ${CMAKE_CURRENT_BINARY_DIR}/${SOURCE_ETC_SUFFIX})
  endforeach()

  # process all rcraws
  foreach(rcraw ${RCRAWS})
    if(IS_ABSOLUTE ${rcraw})
      string(REGEX REPLACE "^(.*)/etc(/.*)?$" "\\1" SOURCE_ETC_PREFIX
                           "${rcraw}")
      string(REGEX REPLACE "^.*/(etc(/.*)?)$" "\\1" REMAINING_PATH "${rcraw}")
      string(REGEX REPLACE "^/" "" SOURCE_ETC_SUFFIX "${REMAINING_PATH}")
    else()
      set(SOURCE_ETC_PREFIX ${CMAKE_CURRENT_SOURCE_DIR})
      set(SOURCE_ETC_SUFFIX ${rcraw})
    endif()

    if(IS_DIRECTORY ${SOURCE_ETC_PREFIX}/${SOURCE_ETC_SUFFIX})
      # if it is a directory, copy it to the build directory. Files + stamp
      # rationale: see nuttx_add_romfs() above.
      file(
        GLOB_RECURSE rcraw_dir_files
        LIST_DIRECTORIES true
        CONFIGURE_DEPENDS ${SOURCE_ETC_PREFIX}/${SOURCE_ETC_SUFFIX}/*)
      string(REGEX REPLACE "/+$" "" rcraw_dir "${SOURCE_ETC_SUFFIX}")
      set(rcraw_stamp
          ${CMAKE_CURRENT_BINARY_DIR}/.romfs_stamps/${rcraw_dir}.stamp)
      file(MAKE_DIRECTORY
           ${CMAKE_CURRENT_BINARY_DIR}/.romfs_stamps/${rcraw_dir})
      add_custom_command(
        OUTPUT ${rcraw_stamp}
        COMMAND ${CMAKE_COMMAND} -E rm -rf
                ${CMAKE_CURRENT_BINARY_DIR}/${SOURCE_ETC_SUFFIX}
        COMMAND ${CMAKE_COMMAND} -E make_directory
                ${CMAKE_CURRENT_BINARY_DIR}/${SOURCE_ETC_SUFFIX}
        COMMAND
          ${CMAKE_COMMAND} -E copy_directory
          ${SOURCE_ETC_PREFIX}/${SOURCE_ETC_SUFFIX}
          ${CMAKE_CURRENT_BINARY_DIR}/${SOURCE_ETC_SUFFIX}
        COMMAND ${CMAKE_COMMAND} -E touch ${rcraw_stamp}
        DEPENDS ${dyn_deps} ${SOURCE_ETC_PREFIX}/${SOURCE_ETC_SUFFIX}
                ${rcraw_dir_files})
      list(APPEND DEPENDS ${rcraw_stamp})
    else()
      list(FIND DEPENDS ${CMAKE_CURRENT_BINARY_DIR}/${SOURCE_ETC_SUFFIX} index)
      if(index GREATER -1)
        set(APPEND_OPTION APPEND)
      else()
        set(APPEND_OPTION)
      endif()
      list(APPEND DEPENDS ${SOURCE_ETC_PREFIX}/${SOURCE_ETC_SUFFIX})
      add_custom_command(
        OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${SOURCE_ETC_SUFFIX}
        COMMAND
          ${CMAKE_COMMAND} -E copy ${SOURCE_ETC_PREFIX}/${SOURCE_ETC_SUFFIX}
          ${CMAKE_CURRENT_BINARY_DIR}/${SOURCE_ETC_SUFFIX} ${APPEND_OPTION}
        DEPENDS ${dyn_deps})
      list(APPEND DEPENDS ${CMAKE_CURRENT_BINARY_DIR}/${SOURCE_ETC_SUFFIX})
    endif()
  endforeach()

  add_custom_command(
    OUTPUT romfs_etc.c
    COMMAND ${CMAKE_COMMAND} -E rm -rf romfs_etc
    COMMAND ${CMAKE_COMMAND} -E make_directory romfs_etc
    COMMAND if \[ \"etc\" != \"\" \]; then ${CMAKE_COMMAND} -E copy_directory
            etc romfs_etc \; fi
    COMMAND genromfs -f romfs.img -d romfs_etc -V etc
    COMMAND xxd -i romfs.img romfs_etc.c
    COMMAND
      sed -E -e "s/^unsigned char/const unsigned char aligned_data\\(4\\)/g"
      romfs_etc.c > romfs_etc.tmp && mv romfs_etc.tmp romfs_etc.c
    COMMAND
      bash -c
      'echo \"\#include <nuttx/compiler.h>\" | cat - romfs_etc.c > romfs_etc.tmp && mv romfs_etc.tmp romfs_etc.c'
    DEPENDS ${DEPENDS})

  add_custom_target(target-romfs DEPENDS ${DEPENDS})
  nuttx_add_aux_library(romfs_etc)
  target_sources(romfs_etc PRIVATE romfs_etc.c)
  add_dependencies(romfs_etc target-romfs)

  target_link_libraries(board PRIVATE romfs_etc)
endfunction()
