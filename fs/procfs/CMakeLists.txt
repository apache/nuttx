# ##############################################################################
# fs/procfs/CMakeLists.txt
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
if(NOT CONFIG_DISABLE_MOUNTPOINT)
  if(CONFIG_FS_PROCFS)

    set(SRCS
        fs_procfs.c
        fs_procfscpuinfo.c
        fs_procfscpuload.c
        fs_procfsfdt.c
        fs_procfsmeminfo.c
        fs_procfsproc.c
        fs_procfstcbinfo.c
        fs_procfsuptime.c
        fs_procfsutil.c
        fs_procfsversion.c)

    if(CONFIG_SCHED_CRITMONITOR_PROCFS)
      list(APPEND SRCS fs_procfscritmon.c)
    endif()

    if(CONFIG_DEBUG_IOB)
      list(APPEND SRCS fs_procfsiobinfo.c)
    endif()

    if(CONFIG_FS_PROCFS_INCLUDE_PRESSURE)
      list(APPEND SRCS fs_procfspressure.c)
    endif()

    if(CONFIG_FS_PROCFS_PROFILER)
      list(APPEND SRCS fs_procfsprofile.c)
    endif()

    if(CONFIG_LIBC_BACKTRACE_DEPTH GREATER 0)
      list(APPEND SRCS fs_procfsbacktrace.c)
    endif()

    if(CONFIG_FS_PROCFS_REGISTER)
      list(APPEND SRCS fs_procfssimple.c)
    endif()

    target_sources(fs PRIVATE ${SRCS})

  endif()
endif()
