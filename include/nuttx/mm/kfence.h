/****************************************************************************
 * include/nuttx/mm/kfence.h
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

#ifndef __INCLUDE_NUTTX_MM_KFENCE_H
#define __INCLUDE_NUTTX_MM_KFENCE_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/compiler.h>

#ifdef CONFIG_MM_KFENCE

#include <stddef.h>

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/* Print a counter snapshot or a bounded list of tracked objects. */

void mm_kfence_stats(void);
void mm_kfence_objects(void);

/* Read the current report counts.  Output arguments may be NULL.
 * The return value is one when the detector is enabled.
 */

int mm_kfence_counters(FAR unsigned int *tracked_total,
                       FAR unsigned int *overflow, FAR unsigned int *uaf,
                       FAR unsigned int *doublefree);

/* Read the cumulative number of blocks drained on allocation failure
 * and the current quarantined payload in bytes. Either output may be NULL.
 */

int mm_kfence_oom_stats(FAR unsigned int *oom_drained, FAR size_t *qbytes);

/* Return one if the address currently names a live tracked object. */

int mm_kfence_is_tracked(FAR void *mem);

#ifdef CONFIG_MM_KFENCE_LEAK
/* Task context only.  A negative PID includes all allocating tasks.
 * Starting observation replaces any previous baseline.  Stop does not
 * release application memory.
 */

void mm_kfence_leak_start(int pid_filter);
void mm_kfence_leak_scan(void);
void mm_kfence_leak_stop(void);
#endif

#ifdef __cplusplus
}
#endif

#endif /* CONFIG_MM_KFENCE */
#endif /* __INCLUDE_NUTTX_MM_KFENCE_H */
