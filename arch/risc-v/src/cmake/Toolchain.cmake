# ##############################################################################
# arch/risc-v/src/cmake/Toolchain.cmake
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

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_VERSION 1)

if(CONFIG_RISCV_TOOLCHAIN_GNU_RV32
   OR CONFIG_RISCV_TOOLCHAIN_GNU_RV64
   OR CONFIG_RISCV_TOOLCHAIN_GNU_RV64ILP32
   OR CONFIG_RISCV_TOOLCHAIN_CLANG)
  if(NOT CONFIG_RISCV_TOOLCHAIN)
    set(CONFIG_RISCV_TOOLCHAIN GNU_RVG)
  endif()
endif()

# Default toolchain

if(CONFIG_ARCH_TOOLCHAIN_CLANG)
  set(CROSSDEV "")
  set(CMAKE_C_COMPILER_FORCED TRUE)
  set(CMAKE_CXX_COMPILER_FORCED TRUE)

  set(CMAKE_ASM_COMPILER ${CROSSDEV}clang)
  set(CMAKE_C_COMPILER ${CROSSDEV}clang)
  set(CMAKE_CXX_COMPILER ${CROSSDEV}clang++)
  set(CMAKE_PREPROCESSOR ${CROSSDEV}clang -E -P -x c)
  set(CMAKE_STRIP ${CROSSDEV}llvm-strip --strip-unneeded)
  set(CMAKE_OBJCOPY ${CROSSDEV}llvm-objcopy)
  set(CMAKE_OBJDUMP ${CROSSDEV}llvm-objdump)
  set(CMAKE_LINKER ${CROSSDEV}ld.lld)
  set(CMAKE_LD ${CROSSDEV}ld.lld)
  set(CMAKE_AR ${CROSSDEV}llvm-ar)
  set(CMAKE_NM ${CROSSDEV}llvm-nm)
  set(CMAKE_RANLIB ${CROSSDEV}llvm-ranlib)

  if(CONFIG_ARCH_RV32)
    add_compile_options(--target=riscv32-none-elf)
    add_compile_options(-Xclang -fforce-enable-int128)
    add_link_options(--target=riscv32-none-elf)
  else()
    add_compile_options(--target=riscv64-none-elf)
    add_link_options(--target=riscv64-none-elf)
  endif()

  # Since the no_builtin attribute is not fully supported on Clang disable the
  # built-in functions, refer:
  # https://github.com/apache/incubator-nuttx/pull/5971

  add_compile_options(-fno-builtin)

  # Use lld linker for clang
  add_link_options(-fuse-ld=lld)
  add_link_options(-Wl,-z,norelro)

else()
  find_program(RV_COMPILER riscv-none-elf-gcc)
  if(RV_COMPILER)
    set(CROSSDEV riscv-none-elf-)
  else()
    if(CONFIG_RISCV_TOOLCHAIN_GNU_RV32)
      set(CROSSDEV riscv32-unknown-elf-)
    else()
      set(CROSSDEV riscv64-unknown-elf-)
    endif()
  endif()

  string(REGEX REPLACE "-$" "" CROSSDEV_TARGET ${CROSSDEV})
  set(CMAKE_LIBRARY_ARCHITECTURE ${CROSSDEV_TARGET})
  set(CMAKE_C_COMPILER_TARGET ${CROSSDEV_TARGET})
  set(CMAKE_CXX_COMPILER_TARGET ${CROSSDEV_TARGET})
  set(CMAKE_ASM_COMPILER ${CROSSDEV}gcc)
  set(CMAKE_C_COMPILER ${CMAKE_ASM_COMPILER})
  set(CMAKE_CXX_COMPILER ${CROSSDEV}g++)
  set(CMAKE_STRIP ${CROSSDEV}strip --strip-unneeded)
  set(CMAKE_OBJCOPY ${CROSSDEV}objcopy)
  set(CMAKE_OBJDUMP ${CROSSDEV}objdump)

  if(CONFIG_LTO_FULL AND CONFIG_ARCH_TOOLCHAIN_GNU)
    set(CMAKE_LINKER ${CROSSDEV}gcc)
    set(CMAKE_LD ${CROSSDEV}gcc)
    set(CMAKE_AR ${CROSSDEV}gcc-ar)
    set(CMAKE_NM ${CROSSDEV}gcc-nm)
    set(CMAKE_RANLIB ${CROSSDEV}gcc-ranlib)
  else()
    set(CMAKE_LINKER ${CROSSDEV}ld)
    set(CMAKE_LD ${CROSSDEV}ld)
    set(CMAKE_AR ${CROSSDEV}ar)
    set(CMAKE_NM ${CROSSDEV}nm)
    set(CMAKE_RANLIB ${CROSSDEV}ranlib)
  endif()
endif()

# Link Time Optimization

if(CONFIG_LTO_THIN)
  add_compile_options(-flto=thin)
elseif(CONFIG_LTO_FULL)
  add_compile_options(-flto=auto)
  if(CONFIG_ARCH_TOOLCHAIN_GNU)
    add_compile_options(-fno-builtin)
  endif()
  if(CONFIG_ARCH_TOOLCHAIN_GCC)
    add_compile_options(-fuse-linker-plugin)
    add_link_options(-Wl,--print-memory-usage)
  endif()
endif()

set(NO_LTO "-fno-lto")

# override the responsible file flag

if(CMAKE_GENERATOR MATCHES "Ninja")
  set(CMAKE_C_RESPONSE_FILE_FLAG "$DEFINES $INCLUDES $FLAGS @")
  set(CMAKE_CXX_RESPONSE_FILE_FLAG "$DEFINES $INCLUDES $FLAGS @")
  set(CMAKE_ASM_RESPONSE_FILE_FLAG "$DEFINES $INCLUDES $FLAGS @")
endif()

# override the ARCHIVE command.  CMake keeps CMAKE_AR and CMAKE_RANLIB of the
# first configure, so put the tools selected above in the rules: they follow a
# later change of the LTO options.
set(CMAKE_ARCHIVE_COMMAND "${CMAKE_AR} rcs <TARGET> <LINK_FLAGS> <OBJECTS>")
set(CMAKE_RANLIB_COMMAND "${CMAKE_RANLIB} <TARGET>")
set(CMAKE_C_ARCHIVE_CREATE ${CMAKE_ARCHIVE_COMMAND})
set(CMAKE_CXX_ARCHIVE_CREATE ${CMAKE_ARCHIVE_COMMAND})
set(CMAKE_ASM_ARCHIVE_CREATE ${CMAKE_ARCHIVE_COMMAND})

set(CMAKE_C_ARCHIVE_APPEND ${CMAKE_ARCHIVE_COMMAND})
set(CMAKE_CXX_ARCHIVE_APPEND ${CMAKE_ARCHIVE_COMMAND})
set(CMAKE_ASM_ARCHIVE_APPEND ${CMAKE_ARCHIVE_COMMAND})

set(CMAKE_C_ARCHIVE_FINISH ${CMAKE_RANLIB_COMMAND})
set(CMAKE_CXX_ARCHIVE_FINISH ${CMAKE_RANLIB_COMMAND})
set(CMAKE_ASM_ARCHIVE_FINISH ${CMAKE_RANLIB_COMMAND})

if(CONFIG_DEBUG_CUSTOMOPT)
  add_compile_options(${CONFIG_DEBUG_OPTLEVEL})
elseif(CONFIG_DEBUG_FULLOPT)
  if(CONFIG_ARCH_TOOLCHAIN_CLANG)
    add_compile_options(-Oz)
    # Aggressive size reduction, use icf=safe if correctness is in question
    add_link_options(-Wl,--icf=all)
  else()
    add_compile_options(-Os)
  endif()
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

if(${CONFIG_STACK_USAGE_WARNING})
  if(NOT ${CONFIG_STACK_USAGE_WARNING} STREQUAL 0)
    add_compile_options(-Wstack-usage=${CONFIG_STACK_USAGE_WARNING})
  endif()
endif()

if(CONFIG_COVERAGE_ALL)
  if(CONFIG_ARCH_TOOLCHAIN_CLANG)
    if(CONFIG_COVERAGE_SOURCE)
      add_compile_options(-fprofile-instr-generate -fcoverage-mapping)
    elseif(CONFIG_COVERAGE_PGO)
      if(EXISTS "${CMAKE_BINARY_DIR}/default.profdata")
        add_compile_options(-fprofile-use)
      else()
        add_compile_options(-fprofile-generate -fprofile-update=atomic)
      endif()
    endif()
  elseif(CONFIG_ARCH_TOOLCHAIN_GCC)
    if(CONFIG_COVERAGE_SOURCE)
      add_compile_options(-fprofile-arcs -ftest-coverage -fno-inline)
    elseif(CONFIG_COVERAGE_PGO)
      file(GLOB_RECURSE GCDA_FILES "${CMAKE_BINARY_DIR}/*.gcda")
      if(GCDA_FILES)
        add_compile_options(-fprofile-use)
      else()
        add_compile_options(-fprofile-generate -fproile-update=atomic)
      endif()
    endif()
  endif()
endif()

add_compile_options(
  -fno-common
  -Wall
  -Wshadow
  -Wundef
  -Wno-attributes
  -Wno-unknown-pragmas
  $<$<COMPILE_LANGUAGE:C>:-Wstrict-prototypes>)

if(NOT CONFIG_LIBCXXTOOLCHAIN)
  add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-nostdinc++>)
endif()

if(NOT ${CONFIG_ARCH_TOOLCHAIN_CLANG})
  add_compile_options(-Wno-psabi)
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

if(CONFIG_ARCH_RV32)
  if(NOT CONFIG_ARCH_TOOLCHAIN_CLANG)
    add_link_options(-Wl,-melf32lriscv)
  endif()
elseif(CONFIG_ARCH_RV64)
  add_compile_options(-mcmodel=medany)
  if(NOT CONFIG_ARCH_TOOLCHAIN_CLANG)
    if(CONFIG_ARCH_RV64ILP32)
      add_link_options(-Wl,-melf32lriscv)
    else()
      add_link_options(-Wl,-melf64lriscv)
    endif()
  endif()
endif()

if(CONFIG_DEBUG_OPT_UNUSED_SECTIONS)
  add_link_options(-Wl,--gc-sections)
  add_compile_options(-ffunction-sections -fdata-sections)
endif()

# Debug --whole-archive

if(CONFIG_DEBUG_LINK_WHOLE_ARCHIVE)
  add_link_options(-Wl,--whole-archive)
endif()

add_link_options(-nostdlib)
add_link_options(-Wl,--entry=__start)

if(CONFIG_DEBUG_LINK_MAP)
  add_link_options(-Wl,--cref -Wl,-Map=nuttx.map)
endif()

if(CONFIG_DEBUG_SYMBOLS)
  add_compile_options(${CONFIG_DEBUG_SYMBOLS_LEVEL})
  # Generate .debug_macro section for GDB macro support (Clang only) Use DWARF
  # v4 for better readelf compatibility
  if(CONFIG_ARCH_TOOLCHAIN_CLANG)
    add_compile_options(-gdwarf-4 -fdebug-macro)
  endif()
endif()

# Generic GNU RVG toolchain
if(CONFIG_RISCV_TOOLCHAIN STREQUAL GNU_RVG)

  set(ARCHCPUEXTFLAGS i)

  if(CONFIG_ARCH_RV_ISA_M)
    set(ARCHCPUEXTFLAGS ${ARCHCPUEXTFLAGS}m)
  endif()

  if(CONFIG_ARCH_RV_ISA_A)
    set(ARCHCPUEXTFLAGS ${ARCHCPUEXTFLAGS}a)
  endif()

  if(CONFIG_ARCH_FPU)
    set(ARCHCPUEXTFLAGS ${ARCHCPUEXTFLAGS}f)
  endif()

  if(CONFIG_ARCH_DPFPU)
    set(ARCHCPUEXTFLAGS ${ARCHCPUEXTFLAGS}d)
  endif()

  if(CONFIG_ARCH_QPFPU)
    set(ARCHCPUEXTFLAGS ${ARCHCPUEXTFLAGS}q)
  endif()

  if(CONFIG_ARCH_RV_ISA_C)
    set(ARCHCPUEXTFLAGS ${ARCHCPUEXTFLAGS}c)
  endif()

  if(CONFIG_ARCH_RV_ISA_V_AUTOVEC)
    set(ARCHCPUEXTFLAGS ${ARCHCPUEXTFLAGS}v)
  endif()

  if(CONFIG_ARCH_TOOLCHAIN_CLANG)
    execute_process(COMMAND ${CMAKE_CXX_COMPILER} --version
                    OUTPUT_VARIABLE CLANG_VERSION_OUTPUT)
    string(REGEX MATCH "([0-9]+)\\.([0-9]+)\\.([0-9]+)" _
                 "${CLANG_VERSION_OUTPUT}")
    set(CLANGVER ${CMAKE_MATCH_1})
  else()
    execute_process(COMMAND ${CMAKE_CXX_COMPILER} --version
                    OUTPUT_VARIABLE GCC_VERSION_OUTPUT)
    string(REGEX MATCH "([0-9]+)\\.[0-9]+" GCC_VERSION_REGEX
                 "${GCC_VERSION_OUTPUT}")
    set(GCCVER ${CMAKE_MATCH_1})

    if(GCCVER GREATER_EQUAL 12)
      if(CONFIG_ARCH_RAMFUNCS OR NOT CONFIG_BOOT_RUNFROMFLASH)
        add_link_options(-Wl,--no-warn-rwx-segments)
      endif()
    endif()
  endif()

  if(CONFIG_ARCH_RV_ISA_ZICSR_ZIFENCEI)
    if(GCCVER GREATER_EQUAL 12 OR CLANGVER GREATER_EQUAL 17)
      set(ARCHCPUEXTFLAGS ${ARCHCPUEXTFLAGS}_zicsr_zifencei)
    endif()
  endif()

  if(CONFIG_RISCV_CACHE_ZICBOM)
    set(ARCHCPUEXTFLAGS ${ARCHCPUEXTFLAGS}_zicbom)
  endif()

  if(CONFIG_RISCV_CACHE_ZICBOZ)
    set(ARCHCPUEXTFLAGS ${ARCHCPUEXTFLAGS}_zicboz)
  endif()

  if(CONFIG_RISCV_CACHE_ZICBOP)
    set(ARCHCPUEXTFLAGS ${ARCHCPUEXTFLAGS}_zicbop)
  endif()

  if(CONFIG_ARCH_RV_ISA_ZBA)
    set(ARCHCPUEXTFLAGS ${ARCHCPUEXTFLAGS}_zba)
  endif()

  if(CONFIG_ARCH_RV_ISA_ZBB)
    set(ARCHCPUEXTFLAGS ${ARCHCPUEXTFLAGS}_zbb)
  endif()

  if(CONFIG_ARCH_RV_ISA_ZBS)
    set(ARCHCPUEXTFLAGS ${ARCHCPUEXTFLAGS}_zbs)
  endif()

  if(CONFIG_ARCH_RV_ISA_ZBC)
    set(ARCHCPUEXTFLAGS ${ARCHCPUEXTFLAGS}_zbc)
  endif()

  if(CONFIG_ARCH_RV_ISA_ZACAS)
    set(ARCHCPUEXTFLAGS ${ARCHCPUEXTFLAGS}_zacas)
  endif()

  if(CONFIG_ARCH_RV_ISA_ZIHINTPAUSE)
    set(ARCHCPUEXTFLAGS ${ARCHCPUEXTFLAGS}_zihintpause)
  endif()

  if(CONFIG_ARCH_RV_ISA_ZIHINTNTL)
    set(ARCHCPUEXTFLAGS ${ARCHCPUEXTFLAGS}_zihintntl)
  endif()

  if(CONFIG_ARCH_RV_EXPERIMENTAL_EXTENSIONS)
    set(ARCHCPUEXTFLAGS
        ${ARCHCPUEXTFLAGS}_${CONFIG_ARCH_RV_EXPERIMENTAL_EXTENSIONS})
    add_compile_options(-menable-experimental-extensions)
  endif()

  if(CONFIG_ARCH_RV_ISA_VENDOR_EXTENSIONS)
    set(ARCHCPUEXTFLAGS
        ${ARCHCPUEXTFLAGS}_${CONFIG_ARCH_RV_ISA_VENDOR_EXTENSIONS})
  endif()

  if(CONFIG_ARCH_RV_ISA_ZICFILP)
    set(ARCHCPUEXTFLAGS ${ARCHCPUEXTFLAGS}_zicfilp)
  endif()

  if(CONFIG_ARCH_RV_ISA_ZICFISS)
    set(ARCHCPUEXTFLAGS ${ARCHCPUEXTFLAGS}_zicfiss)
  endif()

  # Detect abi type

  if(CONFIG_ARCH_RV32)
    set(ARCHTYPE "rv32")
    set(ARCHABITYPE "ilp32")
    set(LLVM_ARCHTYPE "riscv32")
  elseif(CONFIG_ARCH_RV64)
    set(ARCHTYPE "rv64")
    if(CONFIG_ARCH_RV64ILP32)
      set(ARCHABITYPE "ilp32")
    else()
      set(ARCHABITYPE "lp64")
    endif()
    set(LLVM_ARCHTYPE "riscv64")
  endif()

  # Construct arch flags

  set(ARCHCPUFLAGS -march=${ARCHTYPE}${ARCHCPUEXTFLAGS})

  # Construct arch abi flags

  if(CONFIG_ARCH_DPFPU)
    list(APPEND ARCHCPUFLAGS -mabi=${ARCHABITYPE}d)
    set(LLVM_ABITYPE ${ARCHABITYPE}d)
  elseif(CONFIG_ARCH_FPU)
    list(APPEND ARCHCPUFLAGS -mabi=${ARCHABITYPE}f)
    set(LLVM_ABITYPE ${ARCHABITYPE}f)
  else()
    list(APPEND ARCHCPUFLAGS -mabi=${ARCHABITYPE})
    set(LLVM_ABITYPE ${ARCHABITYPE})
  endif()

  # RISCV has a modular instruction set. It's hard to define cpu-model to
  # support all toolchain. For Zig, cpu model is this formal:
  # generic_rv[32|64][i][m][a][f][d][c] For Rust, cpu model is this formal:
  # riscv[32|64][i][m][a][f][d][c] So, it's better to map the NuttX config to
  # LLVM builtin cpu model, these models supported by all LLVM based toolchain.
  # Refer to :
  # https://github.com/llvm/llvm-project/blob/release/15.x/llvm/lib/Target/RISCV/RISCV.td
  # These models can't cover all implementation of RISCV, but it's enough for
  # most cases.

  if(CONFIG_ARCH_RV32)
    if(${ARCHCPUEXTFLAGS} MATCHES "^imc")
      set(LLVM_CPUTYPE "sifive-e20")
    elseif(${ARCHCPUEXTFLAGS} MATCHES "^imac")
      set(LLVM_CPUTYPE "sifive-e31")
    elseif(${ARCHCPUEXTFLAGS} MATCHES "^imafc")
      set(LLVM_CPUTYPE "sifive-e76")
    endif()
  else()
    if(${ARCHCPUEXTFLAGS} MATCHES "^imac")
      set(LLVM_CPUTYPE "sifive-s51")
    elseif(${ARCHCPUEXTFLAGS} MATCHES "^imafdc")
      set(LLVM_CPUTYPE "sifive-u54")
    endif()
  endif()

  list(APPEND PLATFORM_FLAGS ${ARCHCPUFLAGS})

  add_compile_options(${PLATFORM_FLAGS})

endif()

if(CONFIG_MM_KASAN_INSTRUMENT_ALL)
  add_compile_options(-fsanitize=kernel-address)
  set(KASAN_PARAM "")
  list(APPEND KASAN_PARAM "asan-stack=0")
  list(APPEND KASAN_PARAM "asan-instrumentation-with-call-threshold=0")

  if(CONFIG_MM_KASAN_GLOBAL)
    list(APPEND KASAN_PARAM "asan-globals=1")
  else()
    list(APPEND KASAN_PARAM "asan-globals=0")
  endif()

  if(CONFIG_MM_KASAN_DISABLE_READS_CHECK)
    list(APPEND KASAN_PARAM "asan-instrument-reads=0")
  endif()

  if(CONFIG_MM_KASAN_DISABLE_WRITES_CHECK)
    list(APPEND KASAN_PARAM "asan-instrument-writes=0")
  endif()

  set(KASAN_PARAM_STR "")
  if(CONFIG_ARCH_TOOLCHAIN_CLANG)
    foreach(param IN LISTS KASAN_PARAM)
      string(APPEND KASAN_PARAM_STR "-mllvm -${param} ")
    endforeach()
  else()
    foreach(param IN LISTS KASAN_PARAM)
      string(APPEND KASAN_PARAM_STR "--param ${param} ")
    endforeach()
  endif()

  file(WRITE ${CMAKE_BINARY_DIR}/kasan_params.cmd "${KASAN_PARAM_STR}")
  add_compile_options("@${CMAKE_BINARY_DIR}/kasan_params.cmd")
endif()

if(CONFIG_MM_UBSAN_ALL)
  add_compile_options(${CONFIG_MM_UBSAN_OPTION})
endif()

if(CONFIG_MM_UBSAN_TRAP_ON_ERROR)
  add_compile_options(-fsanitize-undefined-trap-on-error)
endif()

# Shadow Stack Protection

if(CONFIG_ARCH_HW_SHADOW_STACK)
  add_compile_options(-fcf-protection=return)
endif()

# override nuttx_find_toolchain_lib

set(NUTTX_FIND_TOOLCHAIN_LIB_DEFINED true)

if(CONFIG_BUILTIN_TOOLCHAIN)
  function(nuttx_find_toolchain_lib)
    if(ARGN)
      execute_process(
        COMMAND ${CMAKE_C_COMPILER} ${CMAKE_C_FLAG_ARGS} ${NUTTX_EXTRA_FLAGS}
                --print-file-name=${ARGN}
        OUTPUT_STRIP_TRAILING_WHITESPACE
        OUTPUT_VARIABLE extra_lib_path)
      nuttx_add_extra_library(${extra_lib_path})
    else()
      if(CONFIG_ARCH_TOOLCHAIN_CLANG)
        set(RTLIB -rtlib=compiler-rt)
      endif()
      execute_process(
        COMMAND ${CMAKE_C_COMPILER} ${CMAKE_C_FLAG_ARGS} ${NUTTX_EXTRA_FLAGS}
                --print-libgcc-file-name ${RTLIB}
        OUTPUT_STRIP_TRAILING_WHITESPACE
        OUTPUT_VARIABLE libgcc_path)
      get_filename_component(libgcc_name ${libgcc_path} NAME)
      execute_process(
        COMMAND ${CMAKE_C_COMPILER} ${CMAKE_C_FLAG_ARGS} ${NUTTX_EXTRA_FLAGS}
                --print-file-name=${libgcc_name} ${RTLIB}
        OUTPUT_STRIP_TRAILING_WHITESPACE
        OUTPUT_VARIABLE libgcc)
      nuttx_add_extra_library(${libgcc})
    endif()
  endfunction()
else()
  function(nuttx_find_toolchain_lib)
    if(ARGN)
      execute_process(
        COMMAND ${CMAKE_C_COMPILER} ${CMAKE_C_FLAG_ARGS} ${NUTTX_EXTRA_FLAGS}
                --print-file-name=${ARGN}
        OUTPUT_STRIP_TRAILING_WHITESPACE
        OUTPUT_VARIABLE extra_lib_path)
    endif()
    nuttx_add_extra_library(${extra_lib_path})
  endfunction()
endif()

if(CONFIG_LIB_LIBUNWIND)
  add_compile_options(-funwind-tables -fasynchronous-unwind-tables)
  if(CONFIG_ARCH_TOOLCHAIN_CLANG)
    add_link_options(-Wl,--eh-frame-hdr)
  endif()
endif()
