/****************************************************************************
 * libs/libc/termios/lib_tcsetwinsize.c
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

#include <sys/ioctl.h>

#include <errno.h>
#include <termios.h>

#include <nuttx/serial/tioctl.h>

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: tcsetwinsize
 *
 * Description:
 *   Set the terminal window size associated with 'fd' from the winsize
 *   structure referenced by 'winsize_p'.
 *
 * Input Parameters:
 *   fd        - Open file descriptor associated with a terminal.
 *   winsize_p - Pointer to the struct winsize containing the new size.
 *
 * Returned Value:
 *   0 on success; -1 on failure with errno set appropriately.
 *
 ****************************************************************************/

int tcsetwinsize(int fd, FAR const struct winsize *winsize_p)
{
  if (winsize_p == NULL)
    {
      set_errno(EINVAL);
      return ERROR;
    }

  return ioctl(fd, TIOCSWINSZ, (unsigned long)(uintptr_t)winsize_p);
}
