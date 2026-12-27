/****************************************************************************
 * fs/unionfs/unionfs.h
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

#ifndef __FS_UNIONFS_UNIONFS_H
#define __FS_UNIONFS_UNIONFS_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/fs/fs.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef CONFIG_FS_UNIONFS_WRITABLE
#  define UNIONFS_SHARED
#else
#  define UNIONFS_SHARED static
#endif

/****************************************************************************
 * Public Types
 ****************************************************************************/

struct unionfs_mountpt_s
{
  FAR struct inode *um_node;         /* Filesystem inode */
  FAR char *um_prefix;               /* Path prefix to filesystem */
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef CONFIG_FS_UNIONFS_WRITABLE
int unionfs_tryopen(FAR struct file *filep, FAR const char *relpath,
                    FAR const char *prefix, int oflags, mode_t mode);
FAR char *unionfs_relpath(FAR const char *path, FAR const char *name);
int unionfs_unbind_child(FAR struct unionfs_mountpt_s *um);
#endif

#endif /* __FS_UNIONFS_UNIONFS_H */
