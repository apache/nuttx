# ##############################################################################
# cmake/nuttx_extensions.cmake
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

# This is NuttX's enhancement of various native CMake operations.

include(nuttx_parse_function_args)

# "nuttx_apps_interface" is a source-less target that encapsulates all the apps
# compiler options and include path needed by all apps libraries.
add_custom_target(nuttx_apps_interface)

# "nuttx_target_interface" is a source-less target that hold target information
# for target debug and dump
add_custom_target(nuttx_target_interface)

# Macro: nuttx_library
#
# Creates a library target with the given name and mode. If MODE is "KERNEL", it
# calls nuttx_add_kernel_library instead.
#
# Usage: nuttx_library(mylib) nuttx_library(mylib MODE "KERNEL")
macro(nuttx_library name)
  cmake_parse_arguments(ARGS "" MODE "" ${ARGN})

  set(NX_CURRENT_LIBRARY ${name})

  if(NOT ARGS_MODE)
    nuttx_add_library(${name} STATIC)
  elseif("${ARGS_MODE}" STREQUAL "KERNEL")
    nuttx_add_kernel_library(${name})
  endif()
endmacro()

# Macro: nuttx_library_ifdef
#
# Conditionally creates a library target if the given condition is true.
#
# Usage: nuttx_library_ifdef(MY_CONDITION mylib)
macro(nuttx_library_ifdef cond name)
  if(${cond})
    nuttx_library(${name} ${ARGN})
  endif()
endmacro()

# Macro: nuttx_library_ifndef
#
# Conditionally creates a library target if the given condition is false.
#
# Usage: nuttx_library_ifndef(MY_CONDITION mylib)
macro(nuttx_library_ifndef cond name)
  if(NOT ${cond})
    nuttx_library(${name} ${ARGN})
  endif()
endmacro()

# Function: nuttx_sources
#
# Adds source files to the current library target.
#
# Usage: nuttx_sources(source1.cpp source2.cpp)
function(nuttx_sources)
  if(TARGET ${NX_CURRENT_LIBRARY})
    target_sources(${NX_CURRENT_LIBRARY} PRIVATE ${ARGN})
  endif()
endfunction()

# Function: nuttx_sources_ifdef
#
# Conditionally adds source files to the current library target if the given
# condition is true.
#
# Usage: nuttx_sources_ifdef(MY_CONDITION source1.cpp source2.cpp)
function(nuttx_sources_ifdef cond)
  if(${cond})
    nuttx_sources(${ARGN})
  endif()
endfunction()

# Function: nuttx_sources_ifndef
#
# Conditionally adds source files to the current library target if the given
# condition is false.
#
# Usage: nuttx_sources_ifndef(MY_CONDITION source1.cpp source2.cpp)
function(nuttx_sources_ifndef cond)
  if(NOT ${cond})
    nuttx_sources(${ARGN})
  endif()
endfunction()

# Function: nuttx_wildcard_sources
#
# Adds source files matching a wildcard pattern to the current library target,
# excluding those matching the exclude pattern.
#
# Usage: nuttx_wildcard_sources("*.c" EXCLUDE "exclude_me.c")
function(nuttx_wildcard_sources)
  cmake_parse_arguments(ARGS "" "" EXCLUDE ${ARGN})

  file(GLOB SRCS ${ARGN})
  if(ARGS_EXCLUDE)
    file(GLOB RM_SRCS ${ARGS_EXCLUDE})
    list(REMOVE_ITEM SRCS ${RM_SRCS})
  endif()
  nuttx_sources(${SRCS})
endfunction()

# Function: nuttx_include_directories
#
# Adds include directories to the current library target.
#
# Usage: nuttx_include_directories("include/path1" "include/path2")
function(nuttx_include_directories)
  if(TARGET ${NX_CURRENT_LIBRARY})
    target_include_directories(${NX_CURRENT_LIBRARY} PUBLIC ${ARGN})
  endif()
endfunction()

# Function: nuttx_include_directories_ifdef
#
# Conditionally adds include directories to the current library target if the
# given condition is true.
#
# Usage: nuttx_include_directories_ifdef(MY_CONDITION "include/path1"
# "include/path2")
function(nuttx_include_directories_ifdef cond)
  if(${cond})
    nuttx_include_directories(${ARGN})
  endif()
endfunction()

# Function: nuttx_include_directories_ifndef
#
# Conditionally adds include directories to the current library target if the
# given condition is false.
#
# Usage: nuttx_include_directories_ifndef(MY_CONDITION "include/path1"
# "include/path2")
function(nuttx_include_directories_ifndef cond)
  if(NOT ${cond})
    nuttx_include_directories(${ARGN})
  endif()
endfunction()

# Function: nuttx_compile_definitions
#
# Adds compile definitions to the current library target.
#
# Usage: nuttx_compile_definitions("DEF1" "DEF2")
function(nuttx_compile_definitions)
  if(TARGET ${NX_CURRENT_LIBRARY})
    target_compile_definitions(${NX_CURRENT_LIBRARY} PRIVATE ${ARGN})
  endif()
endfunction()

# Function: nuttx_compile_definitions_ifdef
#
# Conditionally adds compile definitions to the current library target if the
# given condition is true.
#
# Usage: nuttx_compile_definitions_ifdef(MY_CONDITION "DEF1" "DEF2")
function(nuttx_compile_definitions_ifdef cond)
  if(${cond})
    nuttx_compile_definitions(${ARGN})
  endif()
endfunction()

# Function: nuttx_compile_definitions_ifndef
#
# Conditionally adds compile definitions to the current library target if the
# given condition is false.
#
# Usage: nuttx_compile_definitions_ifndef(MY_CONDITION "DEF1" "DEF2")
function(nuttx_compile_definitions_ifndef cond)
  if(NOT ${cond})
    nuttx_compile_definitions(${ARGN})
  endif()
endfunction()

# Function: nuttx_compile_options
#
# Adds compile options to the current library target.
#
# Usage: nuttx_compile_options("-O2" "-Wall")
function(nuttx_compile_options)
  if(TARGET ${NX_CURRENT_LIBRARY})
    target_compile_options(${NX_CURRENT_LIBRARY} PRIVATE ${ARGN})
  endif()
endfunction()

# Function: nuttx_compile_options_ifdef
#
# Conditionally adds compile options to the current library target if the given
# condition is true.
#
# Usage: nuttx_compile_options_ifdef(MY_CONDITION "-O2" "-Wall")
function(nuttx_compile_options_ifdef cond)
  if(${cond})
    nuttx_compile_options(${ARGN})
  endif()
endfunction()

# Function: nuttx_compile_options_ifndef
#
# Conditionally adds compile options to the current library target if the given
# condition is false.
#
# Usage: nuttx_compile_options_ifndef(MY_CONDITION "-O2" "-Wall")
function(nuttx_compile_options_ifndef cond)
  if(NOT ${cond})
    nuttx_compile_options(${ARGN})
  endif()
endfunction()

# Function: nuttx_elf_compile_options
#
# Adds compile options to elf targets
#
# Usage: nuttx_elf_compile_options("-O2" "-Wall")
function(nuttx_elf_compile_options)
  set_property(
    TARGET nuttx_global
    APPEND
    PROPERTY NUTTX_ELF_APP_COMPILE_OPTIONS ${ARGN})
endfunction()

# Function: nuttx_elf_compile_options_ifdef
#
# Conditionally adds compile options to the elf target if the given condition is
# true.
#
# Usage: nuttx_elf_compile_options_ifdef(MY_CONDITION "-O2" "-Wall")
function(nuttx_elf_compile_options_ifdef cond)
  if(${cond})
    nuttx_elf_compile_options(${ARGN})
  endif()
endfunction()

# Function: nuttx_elf_compile_options_ifndef
#
# Conditionally adds compile options to the elf target if the given condition is
# false.
#
# Usage: nuttx_elf_compile_options_ifndef(MY_CONDITION "-O2" "-Wall")
function(nuttx_elf_compile_options_ifndef cond)
  if(NOT ${cond})
    nuttx_elf_compile_options(${ARGN})
  endif()
endfunction()

# Function: nuttx_elf_link_options
#
# Adds link options to elf targets
#
# Usage: nuttx_elf_link_options("-r")
function(nuttx_elf_link_options)
  set_property(
    TARGET nuttx_global
    APPEND
    PROPERTY NUTTX_ELF_APP_LINK_OPTIONS ${ARGN})
endfunction()

# Function: nuttx_elf_link_options_ifdef
#
# Conditionally adds link options to the elf target if the given condition is
# true.
#
# Usage: nuttx_elf_link_options_ifdef(MY_CONDITION "-r")
function(nuttx_elf_link_options_ifdef cond)
  if(${cond})
    nuttx_elf_link_options(${ARGN})
  endif()
endfunction()

# Function: nuttx_elf_link_options_ifndef
#
# Conditionally adds link options to the elf target if the given condition is
# false.
#
# Usage: nuttx_elf_link_options_ifndef(MY_CONDITION "-r")
function(nuttx_elf_link_options_ifndef cond)
  if(NOT ${cond})
    nuttx_elf_link_options(${ARGN})
  endif()
endfunction()

# Function: nuttx_mod_compile_options
#
# Adds compile options to mod targets
#
# Usage: nuttx_mod_compile_options("-O2" "-Wall")
function(nuttx_mod_compile_options)
  set_property(
    TARGET nuttx_global
    APPEND
    PROPERTY NUTTX_MOD_APP_COMPILE_OPTIONS ${ARGN})
endfunction()

# Function: nuttx_mod_compile_options_ifdef
#
# Conditionally adds compile options to the mod target if the given condition is
# true.
#
# Usage: nuttx_mod_compile_options_ifdef(MY_CONDITION "-O2" "-Wall")
function(nuttx_mod_compile_options_ifdef cond)
  if(${cond})
    nuttx_mod_compile_options(${ARGN})
  endif()
endfunction()

# Function: nuttx_mod_compile_options_ifndef
#
# Conditionally adds compile options to the mod target if the given condition is
# false.
#
# Usage: nuttx_mod_compile_options_ifndef(MY_CONDITION "-O2" "-Wall")
function(nuttx_mod_compile_options_ifndef cond)
  if(NOT ${cond})
    nuttx_mod_compile_options(${ARGN})
  endif()
endfunction()

# Function: nuttx_mod_link_options
#
# Adds link options to mod targets
#
# Usage: nuttx_mod_link_options("-r")
function(nuttx_mod_link_options)
  set_property(
    TARGET nuttx_global
    APPEND
    PROPERTY NUTTX_MOD_APP_LINK_OPTIONS ${ARGN})
endfunction()

# Function: nuttx_mod_link_options_ifdef
#
# Conditionally adds link options to the mod target if the given condition is
# true.
#
# Usage: nuttx_mod_link_options_ifdef(MY_CONDITION "-r")
function(nuttx_mod_link_options_ifdef cond)
  if(${cond})
    nuttx_mod_link_options(${ARGN})
  endif()
endfunction()

# Function: nuttx_mod_link_options_ifndef
#
# Conditionally adds link options to the mod target if the given condition is
# false.
#
# Usage: nuttx_mod_link_options_ifndef(MY_CONDITION "-r")
function(nuttx_mod_link_options_ifndef cond)
  if(NOT ${cond})
    nuttx_mod_link_options(${ARGN})
  endif()
endfunction()

# the visible scope is all the APPS include search path
function(nuttx_include_directories_for_all_apps)
  set_property(
    TARGET nuttx_apps_interface
    APPEND
    PROPERTY APPS_INCLUDE_DIRECTORIES ${ARGN})
endfunction()

# all apps compile_options
function(nuttx_compile_options_for_all_apps)
  set_property(
    TARGET nuttx_apps_interface
    APPEND
    PROPERTY APPS_COMPILE_OPTIONS ${ARGN})
endfunction()

# all apps compile_definitions
function(nuttx_compile_definitions_for_all_apps)
  set_property(
    TARGET nuttx_apps_interface
    APPEND
    PROPERTY APPS_COMPILE_DEFINITIONS ${ARGN})
endfunction()

# all elf link options
function(nuttx_add_elf_link_options)
  set_property(
    TARGET nuttx_global
    APPEND
    PROPERTY NUTTX_ELF_APP_LINK_OPTIONS ${ARGN})
endfunction()

# since we dont call `target_link_libraries` directly, we only inherit their
# compilation configuration
function(nuttx_link_libraries)
  set(TARGET ${ARGV0})
  if(TARGET ${TARGET})
    foreach(dep ${ARGN})
      if(NOT "${dep}" STREQUAL "${TARGET}")
        target_compile_options(
          ${TARGET}
          PUBLIC
            $<GENEX_EVAL:$<TARGET_PROPERTY:${dep},INTERFACE_COMPILE_OPTIONS>>)
        target_compile_definitions(
          ${TARGET}
          PUBLIC
            $<GENEX_EVAL:$<TARGET_PROPERTY:${dep},INTERFACE_COMPILE_DEFINITIONS>>
        )
        target_include_directories(
          ${TARGET}
          PUBLIC
            $<GENEX_EVAL:$<TARGET_PROPERTY:${dep},INTERFACE_INCLUDE_DIRECTORIES>>
        )
      endif()
    endforeach()
  endif()
endfunction()

# dump targets infomation
add_custom_target(
  dump_targets
  COMMAND ${CMAKE_COMMAND} -E remove target_dump
  COMMAND ${CMAKE_COMMAND} -E echo
          "'$<TARGET_PROPERTY:nuttx_target_interface,ALL_TARGETS>'"
  COMMAND
    ${CMAKE_COMMAND} -E echo
    "'$<TARGET_PROPERTY:nuttx_target_interface,ALL_TARGETS>'" >> target_dump
  WORKING_DIRECTORY ${CMAKE_BINARY_DIR})

# Function: nuttx_cpp_compile_options
#
# Adds compile options to preprocessor
#
# Usage: nuttx_cpp_compile_options(-DCPP_OPTIONS)
function(nuttx_cpp_compile_options)
  set_property(
    TARGET nuttx_global
    APPEND
    PROPERTY NUTTX_CPP_COMPILE_OPTIONS ${ARGN})
endfunction()

# Function: nuttx_cpp_compile_options_ifdef
#
# Conditionally adds preprocessor compile options if the given condition is
# true.
#
# Usage: nuttx_cpp_compile_options_ifdef(MY_CONDITION -DCPP_OPTIONS)
function(nuttx_cpp_compile_options_ifdef cond)
  if(${cond})
    nuttx_cpp_compile_options(${ARGN})
  endif()
endfunction()

# Function: nuttx_cpp_compile_options_ifndef
#
# Conditionally adds preprocessor compile options if the given condition is
# false.
#
# Usage: nuttx_cpp_compile_options_ifndef(MY_CONDITION -DCPP_OPTIONS)
function(nuttx_cpp_compile_options_ifndef cond)
  if(NOT ${cond})
    nuttx_cpp_compile_options(${ARGN})
  endif()
endfunction()

# Function: nuttx_target_compile_definitions_with_include
#
# According to the CMake documentation CMake does not allow macro definitions
# containing function declarations as they are considered unsafe.
#
# For example: -DFUNC(str)=WRAP_FUNC(COND, str) It is not allowed.
#
# Therefore, we encapsulate a macro to add function declarations as temporary
# header files resolving this through compiler include.
#
# Usage: set(FUNCTION_DEF "#define FUNC(str)=WRAP_FUNC(COND, str)")
# nuttx_target_compile_definitions_with_include(my_target FUNCTION_DEF)
#
macro(nuttx_target_compile_definitions_with_include target defvar)
  string(RANDOM LENGTH 8 RANDOM_STR)
  file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/${target}_defs_${RANDOM_STR}.h
       "${${defvar}}")
  if(CONFIG_ARCH_TOOLCHAIN_TASKING)
    target_compile_options(
      ${target}
      PRIVATE
        "SHELL:--include-file ${CMAKE_CURRENT_BINARY_DIR}/${target}_defs_${RANDOM_STR}.h"
    )
  else()
    target_compile_options(
      ${target}
      PRIVATE
        "SHELL:-include ${CMAKE_CURRENT_BINARY_DIR}/${target}_defs_${RANDOM_STR}.h"
    )
  endif()
endmacro()

# Genarate host tools CMake binary directory
execute_process(COMMAND ${CMAKE_COMMAND} -B ${CMAKE_BINARY_DIR}/bin_host -S
                        ${CMAKE_SOURCE_DIR}/tools)

# Function: nuttx_build_host_target
#
# genarate build common tools host target
#
# Usage: nuttx_build_host_target(mkdeps)
function(nuttx_build_host_target target)
  if(TARGET ${target})
    return()
  endif()
  add_custom_target(
    ${target}
    COMMAND cmake --build ${CMAKE_BINARY_DIR}/bin_host --target ${target}
    SOURCES ${ARGN})
endfunction()

# Macro: nuttx_check_cpp_version
#
# define macros to check the C++ version and prepend variables
#
# Usage: nuttx_check_cpp_version()
#
# message(STATUS "C++ Ver: ${CPP_STANDARD_VERSION}")
#
# message(STATUS "C++ 14+: ${CPP_STD_14_OR_ABOVE}")
#
# message(STATUS "C++ 17+: ${CPP_STD_17_OR_ABOVE}")
#
# message(STATUS "C++ 20+: ${CPP_STD_20_OR_ABOVE}")
#
macro(nuttx_check_cpp_version)
  if("${CONFIG_CXX_STANDARD}" MATCHES "[+]+([0-9]+|[0-9][a-z])")
    set(_ver "${CMAKE_MATCH_1}")
    if(_ver STREQUAL "2a") # C++20 draft
      set(CPP_STANDARD_VERSION 20)
    elseif(_ver STREQUAL "1z" OR _ver STREQUAL "1y") # C++17 draft
      set(CPP_STANDARD_VERSION 17)
    elseif(_ver STREQUAL "1x") # C++14 draft
      set(CPP_STANDARD_VERSION 14)
    else()
      set(CPP_STANDARD_VERSION ${_ver})
    endif()
  else()
    set(CPP_STANDARD_VERSION 0)
  endif()

  set(CPP_STD_14_OR_ABOVE FALSE)
  set(CPP_STD_17_OR_ABOVE FALSE)
  set(CPP_STD_20_OR_ABOVE FALSE)
  set(CPP_STD_23_OR_ABOVE FALSE)

  if(CPP_STANDARD_VERSION GREATER_EQUAL 14)
    set(CPP_STD_14_OR_ABOVE TRUE)
  endif()
  if(CPP_STANDARD_VERSION GREATER_EQUAL 17)
    set(CPP_STD_17_OR_ABOVE TRUE)
  endif()
  if(CPP_STANDARD_VERSION GREATER_EQUAL 20)
    set(CPP_STD_20_OR_ABOVE TRUE)
  endif()
  if(CPP_STANDARD_VERSION GREATER_EQUAL 23)
    set(CPP_STD_23_OR_ABOVE TRUE)
  endif()
endmacro()

# Function: nuttx_linker_include_dir_register
#
# Register a directory containing linker-script fragments.  Relative paths are
# resolved against the caller's source directory.
#
# Usage: nuttx_linker_include_dir_register(<directory>)
function(nuttx_linker_include_dir_register linker_include_dir)
  if(NOT ARGC EQUAL 1 OR "${linker_include_dir}" STREQUAL "")
    message(FATAL_ERROR "nuttx_linker_include_dir_register: "
                        "exactly one directory is required")
  endif()

  get_filename_component(linker_include_dir "${linker_include_dir}" ABSOLUTE
                         BASE_DIR "${CMAKE_CURRENT_SOURCE_DIR}")

  if(NOT IS_DIRECTORY "${linker_include_dir}")
    message(
      FATAL_ERROR
        "nuttx_linker_include_dir_register: directory does not exist: "
        "${linker_include_dir}")
  endif()

  get_filename_component(linker_include_dir "${linker_include_dir}" REALPATH)

  set_property(
    TARGET nuttx
    APPEND
    PROPERTY NUTTX_INCLUDE_DIRECTORIES "${linker_include_dir}")

  file(GLOB_RECURSE linker_include_files "${linker_include_dir}/*.ld"
       "${linker_include_dir}/*.lsl")
  if(linker_include_files)
    set_property(
      TARGET nuttx
      APPEND
      PROPERTY LINK_DEPENDS ${linker_include_files})
  endif()

  set_property(
    DIRECTORY
    APPEND
    PROPERTY CMAKE_CONFIGURE_DEPENDS "${linker_include_dir}")
endfunction()
