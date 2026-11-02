# ##############################################################################
# libs/libm/newlib/CMakeLists.txt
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

if(CONFIG_LIBM_NEWLIB)

  # ############################################################################
  # Config and Fetch newlib
  # ############################################################################

  set(NEWLIB_VERSION 4.3.0.20230120)
  # ftp://sourceware.org/pub/newlib,newlib-4.3.0.20230120.tar.gz
  set(NEWLIB_URL
      ftp://sourceware.org/pub/newlib/newlib-${NEWLIB_VERSION}.tar.gz)

  set(NEWLIB_DIR ${CMAKE_CURRENT_LIST_DIR}/newlib)

  if(NOT EXISTS ${CMAKE_CURRENT_LIST_DIR}/newlib)
    FetchContent_Declare(
      newlib_fetch
      URL ${NEWLIB_URL} SOURCE_DIR ${CMAKE_CURRENT_LIST_DIR}/newlib BINARY_DIR
          ${CMAKE_BINARY_DIR}/libs/libm/newlib/newlib
      PATCH_COMMAND
        patch -p1 -d ${CMAKE_CURRENT_LIST_DIR} <
        ${CMAKE_CURRENT_LIST_DIR}/0001-newlib-libm-fix-__RCSID-build-error.patch
        && patch -p1 -d ${CMAKE_CURRENT_LIST_DIR} <
        ${CMAKE_CURRENT_LIST_DIR}/0002-newlib-libm-remove-include-reent.h.patch
        && patch -p1 -d ${CMAKE_CURRENT_LIST_DIR} <
        ${CMAKE_CURRENT_LIST_DIR}/0003-newlib-fix-compilation-for-x86.patch &&
        patch -p1 -d ${CMAKE_CURRENT_LIST_DIR} <
        ${CMAKE_CURRENT_LIST_DIR}/0004-newlib-disable-optmisation-for-sincos.patch
        && patch -p1 -d ${CMAKE_CURRENT_LIST_DIR} <
        ${CMAKE_CURRENT_LIST_DIR}/0005-newlib-fix-stdatomic-for-gcc.patch)

    FetchContent_GetProperties(newlib_fetch)

    if(NOT newlib_fetch_POPULATED)
      FetchContent_Populate(newlib_fetch)
    endif()
    set(NEWLIB_DIR ${newlib_fetch_SOURCE_DIR})

  endif()

  # ############################################################################
  # Flags
  # ############################################################################

  set(CFLAGS
      -Wno-undef
      -Wno-unused-but-set-variable
      # The 5 newlib fenv visibility/type macros are defined globally (see the
      # NUTTX_DEFINITIONS block below) so libm and all its callers share one
      # <fenv.h> ABI.  libm's own machine fenv source (shared_x86/fenv.c)
      # however does "#define __GNU_VISIBLE 1" itself (it needs FE_NOMASK_ENV),
      # which clashes with the global -D__GNU_VISIBLE=0 under -Werror.  Cancel
      # the command-line macro for libm only so that source keeps full control;
      # __GNU_VISIBLE is an internal implementation choice, not part of the
      # advertised ABI (which is governed by __BSD_VISIBLE / __MISC_VISIBLE).
      -U__GNU_VISIBLE
      -D__int32_t=int32_t
      -D__uint32_t=uint32_t
      -D__uint64_t=uint64_t
      -D_REENT=0
      -D_REENT_THREAD_LOCAL=1)

  # ############################################################################
  # Sources
  # ############################################################################

  if(CONFIG_ARCH_ARM)
    set(ARCH_DIR arm)
  elseif(CONFIG_ARCH_ARM64)
    set(ARCH_DIR aarch64)
  elseif(CONFIG_ARCH_RISCV)
    set(ARCH_DIR riscv)
  elseif(CONFIG_ARCH_X86)
    set(ARCH_DIR i386)
  elseif(CONFIG_ARCH_X86_64)
    set(ARCH_DIR x86_64)
  elseif(CONFIG_ARCH_SPARC)
    set(ARCH_DIR sparc)
  elseif(CONFIG_ARCH_MIPS)
    set(ARCH_DIR mips)
  else()
    set(ARCH_DIR ${CONFIG_ARCH})
  endif()

  file(GLOB_RECURSE ARCH_CSRCS
       ${NEWLIB_DIR}/newlib/libm/machine/${ARCH_DIR}/*.c)

  file(GLOB_RECURSE COMMON_CSRCS ${NEWLIB_DIR}/newlib/libm/common/*.c)
  file(GLOB_RECURSE COMPLEX_CSRCS ${NEWLIB_DIR}/newlib/libm/complex/*.c)

  # newlib's generic libm/fenv/ is non-functional stubs; each arch overrides
  # them from libm/machine/<arch>/.  sim has no machine/sim and runs on the
  # build host, so map it to the host arch (CONFIG_HOST_* / CONFIG_SIM_M32) and
  # reuse that arch's newlib machine fenv.  Only the fenv files are taken (not
  # the whole dir) to skip math helpers (e.g. x87 f_*.c, s_*.c) that need
  # libc-private headers.  The app-visible ABI comes straight from newlib's
  # machine <sys/fenv.h>, reached by applications and libm by adding that arch's
  # machine sys directory to the include search path (see below), so no
  # hand-written <fenv.h> is shipped.
  if(CONFIG_ARCH STREQUAL "sim")
    if(CONFIG_HOST_X86_64 AND NOT CONFIG_SIM_M32)
      set(SIM_FENV_ARCH x86_64)
      set(SIM_FENV_MACHINE shared_x86)
    elseif(CONFIG_HOST_X86 OR CONFIG_SIM_M32)
      set(SIM_FENV_ARCH i386)
      set(SIM_FENV_MACHINE shared_x86)
    elseif(CONFIG_HOST_ARM)
      set(SIM_FENV_ARCH arm)
      set(SIM_FENV_MACHINE arm)
    elseif(CONFIG_HOST_ARM64)
      set(SIM_FENV_ARCH aarch64)
      set(SIM_FENV_MACHINE aarch64)
    else()
      message(
        FATAL_ERROR "libm/newlib: unsupported sim host for newlib fenv; add a "
                    "mapping from this host to its newlib libm/machine/<arch>")
    endif()
    file(GLOB FENV_CSRCS
         ${NEWLIB_DIR}/newlib/libm/machine/${SIM_FENV_ARCH}/fe*.c)
    # The x86 machine fenv has no fe_dfl_env.c of its own; its <sys/fenv.h>
    # defines the FE_DFL_ENV macro as _fe_dfl_env, whose definition (and the
    # backing __fe_dfl_env object) lives only in the generic fe_dfl_env.c, so
    # add it to satisfy the link.  arm/aarch64 ship their own machine
    # fe_dfl_env.c (picked up by the glob above).
    if(SIM_FENV_ARCH STREQUAL "x86_64" OR SIM_FENV_ARCH STREQUAL "i386")
      list(APPEND FENV_CSRCS ${NEWLIB_DIR}/newlib/libm/fenv/fe_dfl_env.c)
    endif()
  else()
    file(GLOB_RECURSE FENV_CSRCS ${NEWLIB_DIR}/newlib/libm/fenv/*.c)
  endif()

  set(CSRCS ${COMMON_CSRCS} ${COMPLEX_CSRCS} ${FENV_CSRCS})

  # aggresive optimisation can replace occurrences of sinl() and cosl() with
  # sincosl(), but sincosl() is missing in newlib which causes error. So let's
  # use custom implementation here.

  list(APPEND CSRCS ${CMAKE_CURRENT_LIST_DIR}/sincosl.c)

  if(CONFIG_LIBM_NEWLIB_HW_FP)
    file(GLOB_RECURSE MATHFP_CSRCS ${NEWLIB_DIR}/newlib/libm/mathfp/*.c)
    list(APPEND CSRCS ${MATHFP_CSRCS})
    list(
      APPEND
      CFLAGS
      -Wno-dangling-else
      -Wno-endif-labels
      -Wno-implicit-function-declaration
      -Wno-missing-braces
      -Wno-shadow
      -Wno-strict-prototypes
      -Wno-unused-const-variable)
  else()
    file(GLOB_RECURSE MATH_CSRCS ${NEWLIB_DIR}/newlib/libm/math/*.c)
    list(APPEND CSRCS ${MATH_CSRCS})
  endif()

  set(ARCH_FILENAMES "")
  foreach(arch_file ${ARCH_CSRCS})
    get_filename_component(arch_filename ${arch_file} NAME)
    list(APPEND ARCH_FILENAMES ${arch_filename})
  endforeach()

  set(FILTERED_CSRCS "")
  foreach(file ${CSRCS})
    get_filename_component(filename ${file} NAME)
    list(FIND ARCH_FILENAMES ${filename} index)
    if(index EQUAL -1)
      list(APPEND FILTERED_CSRCS ${file})
    endif()
  endforeach()

  set(CSRCS ${FILTERED_CSRCS} ${ARCH_CSRCS})

  # ############################################################################
  # Include Directory
  # ############################################################################

  set(INCDIR ${CMAKE_CURRENT_LIST_DIR}/include ${NEWLIB_DIR}/newlib/libm/common)

  # Extra include directory that must also be visible to applications so the
  # public <fenv.h> ABI resolves the same way for libm and its callers.
  set(FENV_APP_INCDIR "")

  if(CONFIG_ARCH_X86_64 OR CONFIG_ARCH_X86)
    list(APPEND INCDIR ${NEWLIB_DIR}/newlib/libc/machine/shared_x86/sys)
  elseif(CONFIG_ARCH_RISCV)
    list(APPEND INCDIR ${NEWLIB_DIR}/newlib/libc/machine/riscv/sys)
  elseif(CONFIG_ARCH STREQUAL "sim")
    # sim has no newlib machine/sim; it runs on the build host and reuses the
    # host arch's newlib machine fenv.  Rather than shipping a hand-written
    # <fenv.h>, reuse newlib's own existing fenv headers for both libm and
    # applications via two include roots:
    #
    # * libc/machine/<arch> provides <sys/fenv.h>, i.e. the functional machine
    #   header sys/fenv.h (fenv_t / fexcept_t / FE_*).  NOTE: the root is the
    #   machine dir itself, NOT its sys/ subdir, so that the "#include
    #   <sys/fenv.h>" done by libc/include/fenv.h resolves here.
    # * libc/include provides <fenv.h>, the generic header that declares the
    #   fe*() prototypes and pulls in <sys/fenv.h>.
    #
    # The machine root MUST come BEFORE libc/include so that <sys/fenv.h>
    # resolves to the functional machine header rather than the degenerate
    # placeholder libc/include/sys/fenv.h.
    #
    # libc/include also ships ctype.h / stdio.h / sys/_types.h / ... that must
    # NOT shadow NuttX's own headers.  That is handled purely by include search
    # priority: the application side records these dirs in a global property
    # (NUTTX_FENV_SYSTEM_INCDIRS) that nuttx_add_library_internal injects with
    # -isystem AFTER NuttX's own -isystem include, so NuttX's standard headers
    # always win (GCC searches -isystem dirs left-to-right) and only
    # libc/include/fenv.h (no NuttX counterpart) stays reachable.  The machine
    # root holds nothing but sys/fenv.h, so it cannot shadow anything.
    set(FENV_MACHINE_DIR ${NEWLIB_DIR}/newlib/libc/machine/${SIM_FENV_MACHINE})
    set(FENV_LIBC_INCLUDE_DIR ${NEWLIB_DIR}/newlib/libc/include)
    # NOTE: do NOT add these roots to INCDIR.  target_include_directories(m
    # PRIVATE ${INCDIR}) emits a plain -I, which GCC searches BEFORE every
    # -isystem; the whole libc/include would then jump ahead of NuttX's own
    # -isystem include and shadow NuttX's ctype.h / stdio.h / sys/_types.h / ...
    # while compiling libm (and diverge from the Make build, which keeps
    # libc/include off libm's search path).  nuttx_add_library_internal already
    # injects FENV_APP_INCDIR as -isystem AFTER NuttX's include (see the
    # NUTTX_FENV_SYSTEM_INCDIRS property below), which is all libm needs too.
    set(FENV_APP_INCDIR ${FENV_MACHINE_DIR} ${FENV_LIBC_INCLUDE_DIR})

    # newlib's machine <sys/fenv.h> types fexcept_t via __uint32_t (and the
    # arm/aarch64 headers reach __uint64_t through <sys/_types.h>); these are
    # normally supplied by newlib's heavy <sys/_types.h>.  libc/include is on
    # the -isystem path now, but its sys/_types.h is shadowed by NuttX's own
    # header, so it never provides these.  The header also gates a few
    # declarations on newlib's visibility macros.  Define all of them on the
    # global nuttx NUTTX_DEFINITIONS property (keep the BSD extensions such as
    # FE_DFL_ENV, hide the MISC/GNU-only ones) so EVERY consumer that can reach
    # the injected fenv headers -- libm itself, kernel/system libraries and
    # applications alike -- sees the exact same <fenv.h>/<sys/fenv.h> ABI,
    # backed by NuttX's <stdint.h>.  This matches the Make build, which puts the
    # same defines in ARCHDEFINES (global to all compilation units), and avoids
    # the earlier app-only scope that left libm and kernel/system libraries
    # without the macros while still exposing the headers to them.
    set_property(
      TARGET nuttx
      APPEND
      PROPERTY NUTTX_DEFINITIONS __uint32_t=uint32_t __uint64_t=uint64_t
               __BSD_VISIBLE=1 __MISC_VISIBLE=0 __GNU_VISIBLE=0)
  endif()

  # ############################################################################
  # Library Configuration
  # ############################################################################

  nuttx_add_kernel_library(m)

  target_sources(m PRIVATE ${CSRCS})
  target_include_directories(m PRIVATE ${INCDIR})
  target_compile_options(m PRIVATE ${CFLAGS})

  set_property(
    TARGET nuttx
    APPEND
    PROPERTY NUTTX_INCLUDE_DIRECTORIES ${CMAKE_CURRENT_LIST_DIR}/include)

  # Expose the newlib fenv headers to every consumer so that <fenv.h> resolves
  # to newlib's own headers (generic <fenv.h> for the fe*() prototypes, machine
  # <sys/fenv.h> for fenv_t / fexcept_t / FE_*) -- the same headers libm is
  # built against -- instead of a hand-written one.
  #
  # The whole libc/include directory is put on the search path, including its
  # copies of ctype.h / stdio.h / sys/_types.h / ...  Shadowing of NuttX's own
  # headers is prevented purely by include search PRIORITY: these directories
  # are recorded here and injected (by nuttx_add_library_internal) with -isystem
  # AFTER NuttX's own -isystem include.  GCC searches -isystem dirs
  # left-to-right, so NuttX's ctype.h / stdio.h / sys/*.h are always found first
  # and libc/include's copies can never take effect; only libc/include/fenv.h,
  # which has no NuttX counterpart, stays reachable.  The machine sys dir is
  # listed BEFORE libc/include so that the <sys/fenv.h> pulled in by
  # libc/include/fenv.h resolves to the functional machine header rather than
  # the degenerate placeholder in libc/include/sys/fenv.h.
  #
  # These MUST be -isystem (not the plain -I used by NUTTX_INCLUDE_DIRECTORIES /
  # APPS_INCLUDE_DIRECTORIES): a plain -I is searched by GCC BEFORE every
  # -isystem, so it would jump ahead of NuttX's own include and shadow it.
  if(FENV_APP_INCDIR)
    set_property(
      TARGET nuttx
      APPEND
      PROPERTY NUTTX_FENV_SYSTEM_INCDIRS ${FENV_APP_INCDIR})
  endif()

endif()
