/****************************************************************************
 * libs/libc/misc/lib_posix_typed_mem.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed to the Apache Software Foundation (ASF) under one or more
 * contributor license agreements.  See the NOTICE file distributed with
 * this work for additional information regarding copyright ownership.  The
 * ASF licenses this file to you under the Apache License, Version 2.0 (the
 * "License"); you may not use this file except in compliance with the
 * License.  You may obtain a copy of the License at
 *
 *   http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
 * License for the specific language governing permissions and limitations
 * under the License.
 *
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <sys/mman.h>
#include <errno.h>

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: posix_mem_offset
 *
 * Description:
 *   NuttX does not support typed memory objects
 *   (sysconf(_SC_TYPED_MEMORY_OBJECTS) returns -1), so this always fails.
 *
 * Returned Value:
 *   ENOSYS (always).
 *
 ****************************************************************************/

int posix_mem_offset(FAR const void *addr, size_t len, FAR off_t *off,
                     FAR size_t *contig_len, FAR int *fildes)
{
  return ENOSYS;
}

/****************************************************************************
 * Name: posix_typed_mem_get_info
 *
 * Description:
 *   NuttX does not support typed memory objects, so this always fails.
 *
 * Returned Value:
 *   ENOSYS (always).
 *
 ****************************************************************************/

int posix_typed_mem_get_info(int fildes,
                             FAR struct posix_typed_mem_info *info)
{
  return ENOSYS;
}

/****************************************************************************
 * Name: posix_typed_mem_open
 *
 * Description:
 *   NuttX does not support typed memory objects, so this always fails.
 *
 * Returned Value:
 *   -1 (always), with errno set to ENOSYS.
 *
 ****************************************************************************/

int posix_typed_mem_open(FAR const char *name, int oflag, int tflag)
{
  set_errno(ENOSYS);
  return -1;
}
