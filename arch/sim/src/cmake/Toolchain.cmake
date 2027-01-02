# ##############################################################################
# arch/sim/src/cmake/Toolchain.cmake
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

if(CMAKE_HOST_SYSTEM_NAME STREQUAL "Linux")
  set(SIM_HOST_LINUX true)
elseif(CMAKE_HOST_SYSTEM_NAME STREQUAL "Darwin")
  set(SIM_HOST_MACOS true)
endif()

if(CMAKE_HOST_SYSTEM_PROCESSOR MATCHES "^(x86_64|amd64|AMD64)$")
  set(SIM_HOST_X86_64 true)
elseif(CMAKE_HOST_SYSTEM_PROCESSOR MATCHES "^(i[3-6]86|x86)$")
  set(SIM_HOST_X86_32 true)
elseif(CMAKE_HOST_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
  set(SIM_HOST_ARM64 true)
elseif(CMAKE_HOST_SYSTEM_PROCESSOR MATCHES "^(arm|armv[0-9].*)$")
  set(SIM_HOST_ARM true)
endif()

if(APPLE AND CONFIG_SIM_TOOLCHAIN_GCC)
  if(SIM_HOST_ARM64)
    find_program(CMAKE_C_ELF_COMPILER aarch64-elf-gcc)
    find_program(CMAKE_CXX_ELF_COMPILER aarch64-elf-g++)
  else()
    find_program(CMAKE_C_ELF_COMPILER x86_64-elf-gcc)
    find_program(CMAKE_CXX_ELF_COMPILER x86_64-elf-g++)
  endif()
endif()

if(CONFIG_ARCH_TOOLCHAIN_CLANG)
  set(CMAKE_C_COMPILER clang)
  set(CMAKE_CXX_COMPILER clang++)
  set(CMAKE_ASM_COMPILER clang)
endif()

# Ninja archives large object lists through response files. Use LLVM binutils
# because macOS /usr/bin/ar does not understand the @rsp syntax.
if(APPLE)
  find_program(CMAKE_AR NAMES llvm-ar REQUIRED)
  find_program(CMAKE_RANLIB NAMES llvm-ranlib REQUIRED)
endif()

if(WIN32)
  return()
endif()

if(SIM_HOST_LINUX)
  set(CMAKE_LD ld)
  set(CMAKE_PREPROCESSOR cc -E -P -x c)
  set(CMAKE_STRIP strip --strip-unneeded)
endif()

# LLVM style architecture flags
if(SIM_HOST_X86_64)
  if(CONFIG_SIM_M32)
    set(LLVM_ARCHTYPE "x86")
    set(LLVM_CPUTYPE "i686")
  else()
    set(LLVM_ARCHTYPE "x86_64")
    set(LLVM_CPUTYPE "skylake")
  endif()
elseif(SIM_HOST_X86_32)
  set(LLVM_ARCHTYPE "x86")
  set(LLVM_CPUTYPE "i686")
elseif(SIM_HOST_ARM64)
  set(LLVM_ARCHTYPE "aarch64")
  set(LLVM_CPUTYPE "cortex-a53")
elseif(SIM_HOST_ARM)
  set(LLVM_ARCHTYPE "arm")
  set(LLVM_CPUTYPE "cortex-a9")
endif()

if(SIM_HOST_LINUX OR SIM_HOST_MACOS)
  set(LLVM_ABITYPE "sysv")
elseif(WIN32)
  set(LLVM_ABITYPE "msvc")
endif()

# NuttX is sometimes built as a native target. In that case, the __NuttX__ macro
# is predefined by the compiler. https://github.com/NuttX/buildroot
#
# In other cases, __NuttX__ is an ordinary user-definded macro. It's especially
# the case for NuttX sim, which is a target to run the entire NuttX as a program
# on the host OS, which can be Linux, macOS, Windows, etc.
# https://cwiki.apache.org/confluence/display/NUTTX/NuttX+Simulation In that
# case, the host OS compiler is used to build NuttX. Thus, eg. NuttX sim on
# macOS is built with __APPLE__. We #undef predefined macros for those possible
# host OSes here because the OS APIs this library should use are of NuttX, not
# the host OS.

set(SIM_NO_HOST_OPTIONS
    -U_AIX
    -U_WIN32
    -U__APPLE__
    -U__FreeBSD__
    -U__NetBSD__
    -U__linux__
    -U__sun__
    -U__unix__
    -U__ENVIRONMENT_MAC_OS_X_VERSION_MIN_REQUIRED__)

add_compile_options(${SIM_NO_HOST_OPTIONS})

set(NO_LTO "-fno-lto")

if(CONFIG_DEBUG_SYMBOLS)
  add_compile_options(${CONFIG_DEBUG_SYMBOLS_LEVEL})
  # Generate .debug_macro section for GDB macro support (Clang only) Use DWARF
  # v4 for better readelf compatibility
  if(CONFIG_ARCH_TOOLCHAIN_CLANG)
    add_compile_options(-gdwarf-4 -fdebug-macro)
  endif()
endif()

if(CONFIG_DEBUG_CUSTOMOPT)
  add_compile_options(${CONFIG_DEBUG_OPTLEVEL})
elseif(CONFIG_DEBUG_FULLOPT)
  add_compile_options(-O2)
endif()

if(NOT CONFIG_DEBUG_NOOPT)
  add_compile_options(-fno-strict-aliasing)
endif()

if(CONFIG_FRAME_POINTER)
  add_compile_options(-fno-omit-frame-pointer -fno-optimize-sibling-calls)
else()
  add_compile_options(-fomit-frame-pointer)
endif()

if(CONFIG_STACK_CANARIES)
  add_compile_options(${CONFIG_STACK_CANARIES_LEVEL})
endif()

if(CONFIG_STACK_USAGE)
  add_compile_options(-fstack-usage)
endif()

if(CONFIG_STACK_USAGE_WARNING)
  add_compile_options(-Wstack-usage=${CONFIG_STACK_USAGE_WARNING})
endif()

if(CONFIG_COVERAGE_ALL)
  if(CONFIG_COVERAGE_SOURCE)
    if(CONFIG_ARCH_TOOLCHAIN_GCC)
      add_compile_options(-fprofile-arcs -ftest-coverage -fno-inline)
    elseif(CONFIG_ARCH_TOOLCHAIN_CLANG)
      add_compile_options(-fprofile-instr-generate -fcoverage-mapping)
      add_link_options(-fprofile-instr-generate)
    endif()
  elseif(CONFIG_COVERAGE_PGO)
    if(CONFIG_ARCH_TOOLCHAIN_CLANG)
      if(EXISTS "${CMAKE_BINARY_DIR}/default.profdata")
        add_compile_options(-fprofile-use)
      else()
        add_compile_options(-fprofile-generate -fprofile-update=atomic)
      endif()
    elseif(CONFIG_ARCH_TOOLCHAIN_GCC)
      file(GLOB_RECURSE GCDA_FILES "${CMAKE_BINARY_DIR}/*.gcda")
      if(GCDA_FILES)
        add_compile_options(-fprofile-use)
      else()
        add_compile_options(-fprofile-generate -fprofile-update=atomic)
      endif()
    endif()
  endif()
endif()

if(CONFIG_PROFILE_ALL OR CONFIG_SIM_PROFILE)
  add_compile_options(-pg)
endif()

if(CONFIG_SIM_ASAN OR CONFIG_MM_KASAN_SIM)
  # Note: Do NOT add -fsanitize-address-use-after-scope to C++ compilation. SIM
  # task stacks are heap-allocated (kumm_malloc) and SP is switched via
  # setjmp/longjmp. ASan's scope poison/unpoison assumes SP points to a real
  # thread stack, so it corrupts heap shadow memory on SIM. Only enable it for
  # C, not C++.
  add_compile_options(-fsanitize=address)
  add_link_options(-fsanitize=address)
  add_compile_options(-fsanitize=pointer-compare)
  add_compile_options(-fsanitize=pointer-subtract)
  add_compile_options(
    $<$<COMPILE_LANGUAGE:C>:-fsanitize-address-use-after-scope>)
elseif(CONFIG_MM_KASAN_INSTRUMENT_ALL)
  add_compile_options(-fsanitize=kernel-address)
endif()

if(CONFIG_MM_KASAN_GLOBAL)
  add_compile_options(--param=asan-globals=1)
endif()

if(CONFIG_SIM_UBSAN)
  add_link_options(-fsanitize=undefined)
  add_compile_options(-fsanitize=undefined)
else()
  if(CONFIG_MM_UBSAN_ALL)
    add_compile_options(${CONFIG_MM_UBSAN_OPTION})
  endif()

  if(CONFIG_MM_UBSAN_TRAP_ON_ERROR)
    add_compile_options(-fsanitize-undefined-trap-on-error)
  endif()
endif()

if(CONFIG_DEBUG_OPT_UNUSED_SECTIONS)
  if(APPLE)
    add_link_options(-Wl,-dead_strip)
  else()
    add_link_options(-Wl,--gc-sections)
  endif()
  add_compile_options(-ffunction-sections -fdata-sections)
endif()

if(CONFIG_ARCH_INSTRUMENT_ALL)
  add_compile_options(-finstrument-functions)
endif()

if(NOT WIN32)
  # Add -fvisibility=hidden Because we don't want export nuttx's symbols to
  # shared libraries Add -fno-common because macOS "ld -r" doesn't seem to pick
  # objects for common symbols.
  add_compile_options(
    -fno-common
    -fvisibility=hidden
    -ffunction-sections
    -fdata-sections
    -Wall
    -Wshadow
    -Wundef
    -Wno-attributes
    -Wno-unknown-pragmas
    $<$<COMPILE_LANGUAGE:C>:-Wstrict-prototypes>)
else()
  add_compile_options(/std:c11 /experimental:c11atomics)
endif()

if(APPLE)
  add_compile_options(-Wno-deprecated-declarations)
endif()

if(CONFIG_CXX_STANDARD)
  add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-std=${CONFIG_CXX_STANDARD}>)
endif()

if(NOT CONFIG_CXX_EXCEPTION)
  add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions>
                      $<$<COMPILE_LANGUAGE:CXX>:-fcheck-new>)
endif()

if(NOT CONFIG_CXX_RTTI)
  add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-fno-rtti>)
endif()

if(NOT CONFIG_LIBCXXTOOLCHAIN)
  add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-nostdinc++>)
endif()

if(CONFIG_SIM_M32)
  add_compile_options(-m32)
  add_link_options(-m32)
elseif(NOT APPLE AND NOT SIM_HOST_ARM64)
  # To compile 64-bit Sim, adding no-pie is necessary to prevent linking errors
  # but this may cause other issues on Ubuntu 20.
  #
  # NOTE: HOST_ARM64 is also excluded -- Ubuntu/Debian arm64 toolchains ship
  # only libgcc_s.so.1 (no libgcc_s.a), and -no-pie forces gcc to look for the
  # static archive; skipping it lets gcc use the default PIE link path which
  # works correctly on aarch64 hosts.
  if(NOT CONFIG_ARCH_TOOLCHAIN_CLANG)
    add_compile_options(-no-pie)
  endif()
  add_link_options(-no-pie)
endif()

if(CONFIG_LIBCXX)
  if(APPLE)
    add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-DLIBCXX_BUILDING_LIBCXXABI>)
  endif()
  add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-D__GLIBCXX__>)
  add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-D_LIBCPP_DISABLE_AVAILABILITY>)
endif()

if(CONFIG_LIBCXX_TEST)
  add_link_options(-Wl,-latomic)
endif()

if(APPLE)
  add_link_options(-Wl,-dead_strip)
else()
  add_link_options(-Wl,--gc-sections)
  add_link_options(-Wl,-Ttext-segment=0x40000000)
endif()

if(SIM_HOST_LINUX)
  add_link_options(-Wl,-z,noexecstack)
  # Resolve PLT entries at load time so early host calls made with simulated
  # interrupts masked do not fault inside the lazy binder.
  add_link_options(-Wl,-z,now)
endif()
