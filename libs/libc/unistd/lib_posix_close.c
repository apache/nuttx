/****************************************************************************
 * libs/libc/unistd/lib_posix_close.c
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

#include <nuttx/config.h>

#include <errno.h>
#include <unistd.h>

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: posix_close
 *
 * Description:
 *   Close a file descriptor with explicit POSIX.1-2024 interruption
 *   semantics.  In NuttX, close() always releases the file descriptor, so if
 *   close() fails with EINTR while flag is 0, errno is mapped to
 *   EINPROGRESS to indicate the descriptor was closed.
 *
 * Input Parameters:
 *   fd   - Open file descriptor to close.
 *   flag - 0 or POSIX_CLOSE_RESTART.
 *
 * Returned Value:
 *   0 on success; -1 on failure with errno set appropriately.
 *
 ****************************************************************************/

int posix_close(int fd, int flag)
{
  int ret;

  if (flag != 0 && flag != POSIX_CLOSE_RESTART)
    {
      set_errno(EINVAL);
      return ERROR;
    }

  ret = close(fd);
  if (ret < 0 && flag == 0 && get_errno() == EINTR)
    {
      set_errno(EINPROGRESS);
    }

  return ret;
}
