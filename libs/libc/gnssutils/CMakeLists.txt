# ##############################################################################
# libs/libc/gnssutils/CMakeLists.txt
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
if(CONFIG_GNSSUTILS_MINMEA_LIB)

  set(MINMEA_VERSION db46128e73cee26d6a6eb0482dcba544ee1ea9f5)
  FetchContent_Declare(
    minmea
    URL https://github.com/kosma/minmea/archive/${MINMEA_VERSION}.zip
        SOURCE_SUBDIR nuttx-source-only
    DOWNLOAD_NO_PROGRESS true
    TIMEOUT 30)
  FetchContent_MakeAvailable(minmea)

  configure_file(${minmea_SOURCE_DIR}/minmea.h
                 ${NUTTX_BINARY_DIR}/include/minmea/minmea.h COPYONLY)

  target_sources(c PRIVATE ${minmea_SOURCE_DIR}/minmea.c)
endif()
