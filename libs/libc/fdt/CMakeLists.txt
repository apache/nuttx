# ##############################################################################
# libs/libc/fdt/CMakeLists.txt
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
if(CONFIG_LIBC_FDT)

  FetchContent_Declare(
    dtc
    URL https://github.com/dgibson/dtc/archive/v${CONFIG_LIBC_FDT_DTC_VERSION}.zip
        SOURCE_SUBDIR
        nuttx-source-only)
  FetchContent_MakeAvailable(dtc)

  set(SRCS
      fdt.c
      fdt_ro.c
      fdt_wip.c
      fdt_sw.c
      fdt_rw.c
      fdt_strerror.c
      fdt_empty_tree.c
      fdt_addresses.c
      fdt_overlay.c
      fdt_check.c)
  list(TRANSFORM SRCS PREPEND ${dtc_SOURCE_DIR}/libfdt/)

  target_sources(c PRIVATE ${SRCS})

  target_include_directories(c PRIVATE ${dtc_SOURCE_DIR}/libfdt)
endif()
