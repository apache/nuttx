# ##############################################################################
# libs/libc/nanopb/CMakeLists.txt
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
if(CONFIG_LIBC_NANOPB)

  set(NANOPB_DIR ${CMAKE_CURRENT_LIST_DIR}/nanopb)

  if(NOT EXISTS ${NANOPB_DIR})
    set(VERSION ${CONFIG_LIBC_NANOPB_VERSION})

    FetchContent_Declare(
      nanopb
      URL https://github.com/nanopb/nanopb/releases/download/nanopb-${VERSION}/nanopb-${VERSION}.tar.gz
          SOURCE_DIR
          ${NANOPB_DIR}
          BINARY_DIR
          ${NUTTX_BINARY_DIR}/libs/libc/nanopb/nanopb
      DOWNLOAD_NO_PROGRESS true
      TIMEOUT 60)
    FetchContent_GetProperties(nanopb)
    if(NOT nanopb_POPULATED)
      FetchContent_Populate(nanopb)
    endif()
  endif()

  target_sources(c PRIVATE lib_nanopb.c)

  target_include_directories(c PRIVATE ${NANOPB_DIR})

endif()
