/****************************************************************************
 * drivers/misc/dev_zero.c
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

#include <sys/types.h>
#include <stdbool.h>
#include <string.h>
#include <poll.h>
#include <errno.h>

#include <nuttx/semaphore.h>
#include <nuttx/fs/fs.h>
#include <nuttx/fs/uio.h>
#include <nuttx/drivers/drivers.h>
#include <nuttx/mm/map.h>
#include <nuttx/sched.h>

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static ssize_t devzero_read(FAR struct file *filep, FAR char *buffer,
                            size_t buflen);
static ssize_t devzero_write(FAR struct file *filep, FAR const char *buffer,
                             size_t buflen);
static int     devzero_poll(FAR struct file *filep, FAR struct pollfd_s *fds,
                            bool setup);
#ifdef CONFIG_DEV_ZERO_MMAP
static int     devzero_mmap(FAR struct file *filep,
                            FAR struct mm_map_entry_s *map);
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct file_operations g_devzero_fops =
{
  NULL,          /* open */
  NULL,          /* close */
  devzero_read,  /* read */
  devzero_write, /* write */
  NULL,          /* seek */
  NULL,          /* ioctl */
  NULL,          /* truncate */
  devzero_poll,  /* poll */
  NULL,          /* readv */
  NULL           /* writev */
#ifdef CONFIG_DEV_ZERO_MMAP
  , devzero_mmap /* mmap */
#endif
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: devzero_read
 ****************************************************************************/

static ssize_t devzero_read(FAR struct file *filep, FAR char *buffer,
                            size_t len)
{
  UNUSED(filep);

  memset(buffer, 0, len);
  return len;
}

/****************************************************************************
 * Name: devzero_write
 ****************************************************************************/

static ssize_t devzero_write(FAR struct file *filep, FAR const char *buffer,
                             size_t len)
{
  UNUSED(filep);
  UNUSED(buffer);

  return len;
}

/****************************************************************************
 * Name: devzero_poll
 ****************************************************************************/

static int devzero_poll(FAR struct file *filep, FAR struct pollfd_s *fds,
                        bool setup)
{
  UNUSED(filep);

  if (setup)
    {
      poll_notify(&fds, 1, POLLIN | POLLOUT);
    }

  return OK;
}

/****************************************************************************
 * Name: devzero_mmap
 *
 * Description:
 *   A mapping of /dev/zero is anonymous memory, as a MAP_ANONYMOUS
 *   mapping.  The file offset does not matter.
 *
 ****************************************************************************/

#ifdef CONFIG_DEV_ZERO_MMAP
static int devzero_mmap(FAR struct file *filep,
                        FAR struct mm_map_entry_s *map)
{
  FAR struct tcb_s *tcb = nxsched_self();

  UNUSED(filep);

  map->offset = 0;
  return map_anonymous(map, (tcb->flags & TCB_FLAG_TTYPE_MASK) ==
                            TCB_FLAG_TTYPE_KERNEL);
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: devzero_register
 *
 * Description:
 *   Register /dev/zero
 *
 ****************************************************************************/

void devzero_register(void)
{
  register_driver("/dev/zero", &g_devzero_fops, 0666, NULL);
}
