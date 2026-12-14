/****************************************************************************
 * fs/procfs/fs_procfs.h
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

#ifndef __FS_PROCFS_FS_PROCFS_H
#define __FS_PROCFS_FS_PROCFS_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef CONFIG_FS_PROCFS_REGISTER

/****************************************************************************
 * Name: procfs_rlock / procfs_runlock / procfs_wlock / procfs_wunlock
 *
 * Description:
 *   Take or release the lock of the dynamically registered entries for
 *   reading or for writing.  Both may be taken again while the write lock
 *   is held, but the write lock must not be taken while holding the read
 *   lock.
 *
 ****************************************************************************/

void procfs_rlock(void);
void procfs_runlock(void);
void procfs_wlock(void);
void procfs_wunlock(void);

#endif

#endif /* __FS_PROCFS_FS_PROCFS_H */
