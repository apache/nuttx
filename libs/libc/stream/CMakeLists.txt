# ##############################################################################
# libs/libc/stream/CMakeLists.txt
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
list(
  APPEND
  SRCS
  lib_meminstream.c
  lib_memoutstream.c
  lib_memsistream.c
  lib_memsostream.c
  lib_lowoutstream.c
  lib_rawinstream.c
  lib_rawoutstream.c
  lib_rawsistream.c
  lib_rawsostream.c
  lib_wrapsistream.c
  lib_wrapsostream.c
  lib_zeroinstream.c
  lib_nullinstream.c
  lib_nulloutstream.c
  lib_libnoflush.c
  lib_libsnoflush.c
  lib_syslogstream.c
  lib_hexdumpstream.c
  lib_base64outstream.c
  lib_fileinstream.c
  lib_fileoutstream.c
  lib_filesistream.c
  lib_libbsprintf.c
  lib_libosprintf.c
  lib_libvscanf.c
  lib_libvsprintf.c
  lib_ultoa_invert.c)

if(NOT CONFIG_STREAM_OUT_BUFFER_SIZE EQUAL 0)
  list(APPEND SRCS lib_bufferedoutstream.c)
endif()

if(CONFIG_NET_NETPOLL)
  list(APPEND SRCS lib_netpolloutstream.c)
endif()

if(CONFIG_SYSLOG)
  list(APPEND SRCS lib_syslograwstream.c)
endif()

if(CONFIG_LIBC_FLOATINGPOINT)
  list(APPEND SRCS lib_dtoa_bits.c)
endif()

if(CONFIG_LIBC_PRINTF_EXACT)
  list(APPEND SRCS lib_dtoa_big.c)
endif()

if(CONFIG_LIBC_PRINTF_HEXFLOAT)
  list(APPEND SRCS lib_hexfloat.c)
endif()

if(CONFIG_FILE_STREAM)
  list(APPEND SRCS lib_stdinstream.c lib_stdoutstream.c lib_stdsistream.c
       lib_stdsostream.c)
endif()

if(CONFIG_LIBC_LZF)
  list(APPEND SRCS lib_lzfcompress.c lib_lzfdecompress.c)
endif()

if(CONFIG_FS_BLOCK_DRIVER)
  list(APPEND SRCS lib_blkoutstream.c lib_blksistream.c)
endif()

if(CONFIG_MTD)
  list(APPEND SRCS lib_mtdoutstream.c lib_mtdsostream.c lib_mtdsistream.c)
endif()

target_sources(c PRIVATE ${SRCS})
