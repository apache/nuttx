# ##############################################################################
# libs/libbuiltin/libunwind/CMakeLists.txt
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

if(CONFIG_LIB_LIBUNWIND)

  if(NOT EXISTS ${CMAKE_CURRENT_LIST_DIR}/libunwind)

    set(LIBUNWIND_VERSION ${CONFIG_LIB_LIBUNWIND_VERSION})

    FetchContent_Declare(
      libunwind
      DOWNLOAD_NAME "libunwind-${LIBUNWIND_VERSION}.src.tar.xz"
      DOWNLOAD_DIR ${CMAKE_CURRENT_LIST_DIR}
      URL "https://github.com/llvm/llvm-project/releases/download/llvmorg-${LIBUNWIND_VERSION}/libunwind-${LIBUNWIND_VERSION}.src.tar.xz"
          SOURCE_DIR
          ${CMAKE_CURRENT_LIST_DIR}/libunwind
          BINARY_DIR
          ${CMAKE_BINARY_DIR}/libs/libbuiltin/libunwind
          CONFIGURE_COMMAND
          ""
          BUILD_COMMAND
          ""
          INSTALL_COMMAND
          ""
          TEST_COMMAND
          ""
      PATCH_COMMAND
        patch -p1 -d ${CMAKE_CURRENT_LIST_DIR}/libunwind <
        ${CMAKE_CURRENT_LIST_DIR}/0001-libunwind-fix-format-specifier-for-uint32_t-in-Dwarf.patch
        && patch -p1 -d ${CMAKE_CURRENT_LIST_DIR}/libunwind <
        ${CMAKE_CURRENT_LIST_DIR}/0002-Cortex-A-add-.arm-directive-to-fix-GCC-mthumb-assemb.patch
        && patch -p1 -d ${CMAKE_CURRENT_LIST_DIR}/libunwind <
        ${CMAKE_CURRENT_LIST_DIR}/0003-libunwind-support-unwind-section-discovery-via-dl_it.patch
      DOWNLOAD_NO_PROGRESS true
      TIMEOUT 30)

    FetchContent_GetProperties(libunwind)

    if(NOT libunwind_POPULATED)
      FetchContent_Populate(libunwind)
    endif()

  endif()

  set(UNWIND_SRCDIR ${CMAKE_CURRENT_LIST_DIR}/libunwind/src)
  set(UNWIND_INCDIR ${CMAKE_CURRENT_LIST_DIR}/libunwind/include)

  set(UNWIND_CXX_SOURCES ${UNWIND_SRCDIR}/libunwind.cpp)
  set(UNWIND_ASM_SOURCES ${UNWIND_SRCDIR}/UnwindRegistersSave.S
                         ${UNWIND_SRCDIR}/UnwindRegistersRestore.S)

  # ARM32 EHABI for both backtrace and exception unwinding
  if(CONFIG_ARCH_ARM)
    list(APPEND UNWIND_CXX_SOURCES ${UNWIND_SRCDIR}/Unwind-EHABI.cpp)
  endif()

  # DWARF UnwindLevel1: only for C++ exception unwinding on non-ARM32 arches
  if(CONFIG_CXX_EXCEPTION_UNWINDER_LIBUNWIND AND NOT CONFIG_ARCH_ARM)
    list(APPEND UNWIND_C_SOURCES ${UNWIND_SRCDIR}/UnwindLevel1-gcc-ext.c)
    list(APPEND UNWIND_C_SOURCES ${UNWIND_SRCDIR}/UnwindLevel1.c)
  endif()

  set(UNWIND_DEFS _LIBUNWIND_IS_NATIVE_ONLY NDEBUG)
  set(UNWIND_OPTS -Wno-undef -fno-sanitize=all)
  set(UNWIND_CXX_FLAGS "-fno-exceptions -fno-rtti")

  set_source_files_properties(${UNWIND_CXX_SOURCES}
                              PROPERTIES COMPILE_FLAGS ${UNWIND_CXX_FLAGS})

  # Link libunwind via --whole-archive in LINK_FLAGS (outside the library group)
  # to guarantee it overrides libgcc's unwind symbols on all boards.
  add_library(unwind)
  add_dependencies(unwind apps_context)
  add_dependencies(apps_post unwind)
  add_dependencies(nuttx unwind)
  nuttx_add_library_internal(unwind)
  target_link_options(nuttx PRIVATE -Wl,--whole-archive $<TARGET_FILE:unwind>
                      -Wl,--no-whole-archive)

  target_include_directories(unwind PRIVATE ${UNWIND_INCDIR} ${UNWIND_SRCDIR})
  target_compile_definitions(unwind PRIVATE ${UNWIND_DEFS})
  target_compile_options(unwind PRIVATE ${UNWIND_OPTS})
  target_sources(unwind PRIVATE ${UNWIND_CXX_SOURCES} ${UNWIND_C_SOURCES}
                                ${UNWIND_ASM_SOURCES})

  # Exclude profiling/coverage instrumentation from libunwind to prevent
  # infinite recursion (profiling hooks may trigger unwind internally).
  if(NOT CONFIG_COVERAGE_NONE)
    if("${CMAKE_C_COMPILER_ID}" MATCHES "Clang")
      target_compile_options(unwind PRIVATE -fno-profile-instr-generate
                                            -fno-coverage-mapping)
    else()
      target_compile_options(unwind PRIVATE -fno-profile-arcs
                                            -fno-test-coverage)
    endif()
  endif()

endif()
