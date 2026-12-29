/****************************************************************************
 * boards/arm/um324xf/fc-um3241f-vct6/src/um324xf_bringup.c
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

#include <stdbool.h>
#include <stdio.h>
#include <debug.h>
#include <errno.h>

#include <nuttx/fs/fs.h>
#include <nuttx/leds/userled.h>

#include "um324xf.h"
#include "fc_um3241f.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: um324xf_bringup
 *
 * Description:
 *   Initialize board-level filesystems and user LEDs.
 *
 ****************************************************************************/

int um324xf_bringup(void)
{
  int ret = OK;

#ifdef CONFIG_FS_PROCFS
  ret = nx_mount(NULL, FC_PROCFS_MOUNTPOINT, "procfs", 0, NULL);
  if (ret < 0)
    {
      serr("ERROR: Failed to mount procfs at %s: %d\n",
           FC_PROCFS_MOUNTPOINT, ret);
    }
#endif

#if defined(CONFIG_USERLED_LOWER) && !defined(CONFIG_ARCH_LEDS)
  ret = userled_lower_initialize("/dev/userleds");
  if (ret < 0)
    {
      serr("ERROR: userled_lower_initialize failed: %d\n", ret);
    }
#endif

  UNUSED(ret);
  return OK;
}
