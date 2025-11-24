# ##############################################################################
# libs/libbuiltin/libgcc/CMakeLists.txt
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

if(CONFIG_PROFILE_MINI)
  nuttx_add_system_library(libprofile)
  target_sources(libprofile PRIVATE profile.c)
endif()

if(CONFIG_COVERAGE_MINI AND CONFIG_ARCH_TOOLCHAIN_GCC)
  nuttx_add_kernel_library(libcoverage SPLIT)
  target_compile_options(
    libcoverage
    PRIVATE -fno-profile-arcs -fno-test-coverage -fno-stack-protector
            -fno-profile-generate -fno-profile-use)

  list(REMOVE_ITEM NUTTX_EXTRA_FLAGS "-fprofile-arcs" "-ftest-coverage"
       "-fno-inline")
  set_property(GLOBAL PROPERTY NUTTX_EXTRA_FLAGS ${NUTTX_EXTRA_FLAGS})

  target_sources(libcoverage PRIVATE gcov.c gcov_write.c)

  if(CONFIG_COVERAGE_PGO)
    target_sources(libcoverage PRIVATE profile_value.c profile_write.c)
  endif()
endif()
