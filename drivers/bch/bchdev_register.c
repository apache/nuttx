/****************************************************************************
 * drivers/bch/bchdev_register.c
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

#include <stdint.h>
#include <stdbool.h>
#include <errno.h>
#include <assert.h>
#include <nuttx/debug.h>

#include <nuttx/fs/fs.h>
#include <nuttx/drivers/drivers.h>

#include "bch.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef CONFIG_FS_LARGEFILE
#  define BCH_STAT_SIZE_MAX ((size_t)INT64_MAX)
#else
#  define BCH_STAT_SIZE_MAX ((size_t)INT32_MAX)
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: bchdev_register
 *
 * Description:
 *   Setup so that it exports the block driver referenced by 'blkdev' as a
 *   character device 'chardev'
 *
 ****************************************************************************/

int bchdev_register(FAR const char *blkdev, FAR const char *chardev,
                    int oflags)
{
  FAR struct bchlib_s *bch;
  FAR void *handle;
  size_t size = 0;
  int ret;

  finfo("blkdev=\"%s\" chardev=\"%s\" oflags=0x%x\n",
        blkdev, chardev, oflags);

  /* Setup the BCH lib functions */

  ret = bchlib_setup(blkdev, oflags, &handle);
  if (ret < 0)
    {
      ferr("ERROR: bchlib_setup failed: %d\n", -ret);
      return ret;
    }

  /* Report the BCH byte length when it fits in st_size. */

  bch = handle;
  if (bch->sectsize > 0 &&
      bch->nsectors <= BCH_STAT_SIZE_MAX / bch->sectsize)
    {
      size = bch->nsectors * bch->sectsize;
    }

  ret = register_driver_with_size(chardev, &g_bch_fops, 0600, bch, size);
  if (ret < 0)
    {
      ferr("ERROR: register_driver failed: %d\n", -ret);
      bchlib_teardown(handle);
      handle = NULL;
    }

  return ret;
}
