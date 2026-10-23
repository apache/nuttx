# ##############################################################################
# arch/tricore/src/cmake/platform.cmake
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

nuttx_collect_extra_flags(EXCLUDE "-nostdlib")

separate_arguments(CMAKE_C_FLAG_ARGS NATIVE_COMMAND ${CMAKE_C_FLAGS})

if(CONFIG_TRICORE_TOOLCHAIN_GNU)
  execute_process(
    COMMAND ${CMAKE_C_COMPILER} ${CMAKE_C_FLAG_ARGS} ${NUTTX_EXTRA_FLAGS}
            --print-libgcc-file-name
    OUTPUT_STRIP_TRAILING_WHITESPACE
    OUTPUT_VARIABLE extra_library)
  list(APPEND EXTRA_LIB ${extra_library})
  if(CONFIG_LIBM_TOOLCHAIN)
    execute_process(
      COMMAND ${CMAKE_C_COMPILER} ${CMAKE_C_FLAG_ARGS} ${NUTTX_EXTRA_FLAGS}
              --print-file-name=libm.a
      OUTPUT_STRIP_TRAILING_WHITESPACE
      OUTPUT_VARIABLE extra_library)
    list(APPEND EXTRA_LIB ${extra_library})
  endif()
  if(CONFIG_LIBSUPCXX_TOOLCHAIN)
    execute_process(
      COMMAND ${CMAKE_C_COMPILER} ${CMAKE_C_FLAG_ARGS} ${NUTTX_EXTRA_FLAGS}
              --print-file-name=libsupc++.a
      OUTPUT_STRIP_TRAILING_WHITESPACE
      OUTPUT_VARIABLE extra_library)
    list(APPEND EXTRA_LIB ${extra_library})
  endif()
  if(CONFIG_COVERAGE_TOOLCHAIN)
    execute_process(
      COMMAND ${CMAKE_C_COMPILER} ${CMAKE_C_FLAG_ARGS} ${NUTTX_EXTRA_FLAGS}
              --print-file-name=libgcov.a
      OUTPUT_STRIP_TRAILING_WHITESPACE
      OUTPUT_VARIABLE extra_library)
    list(APPEND EXTRA_LIB ${extra_library})
  endif()
  if(CONFIG_LIBCXXTOOLCHAIN)
    execute_process(
      COMMAND ${CMAKE_C_COMPILER} ${CMAKE_C_FLAG_ARGS} ${NUTTX_EXTRA_FLAGS}
              --print-file-name=libstdc++.a
      OUTPUT_STRIP_TRAILING_WHITESPACE
      OUTPUT_VARIABLE extra_library)
    list(APPEND EXTRA_LIB ${extra_library})
  endif()

  nuttx_add_extra_library(${EXTRA_LIB})

  # The platform flags name the instruction set, which the headers read, so the
  # preprocessor has to be told about it as well as the compiler.

  set(PREPROCESS
      ${CMAKE_C_COMPILER}
      ${CMAKE_C_FLAG_ARGS}
      ${PLATFORM_FLAGS}
      -E
      -P
      -x
      c)
elseif(CONFIG_TRICORE_TOOLCHAIN_TASKING)
  set(PREPROCESS ${CMAKE_C_COMPILER} ${CMAKE_C_FLAG_ARGS} -E
                 --preprocess=+noline)
  if(CONFIG_LIBM_TOOLCHAIN)
    nuttx_find_toolchain_lib(libm.a)
  endif()
endif()
