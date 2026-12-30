/****************************************************************************
 * sched/misc/coredump.h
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

#ifndef __SCHED_MISC_COREDUMP_H
#define __SCHED_MISC_COREDUMP_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/coredump.h>
#include <nuttx/irq.h>
#include <nuttx/percpu.h>

/****************************************************************************
 * Public Types
 ****************************************************************************/

typedef uintptr_t last_regs_t[XCPTCONTEXT_REGS];

/****************************************************************************
 * Public Data
 ****************************************************************************/

DECLARE_PER_CPU(last_regs_t, g_last_regs);

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: coredump_initialize
 *
 * Description:
 *   Initialize the coredump facility.  Called once and only from
 *   nx_start_application.
 *
 ****************************************************************************/

int coredump_initialize(void);

/****************************************************************************
 * Name: coredump_dump
 *
 * Description:
 *   Do coredump of the task specified by pid.
 *
 * Input Parameters:
 *   tcb - The crashing task.  All tasks are dumped unless the level is
 *         CURRENT and tcb is not NULL, in which case only tcb is dumped.
 *
 ****************************************************************************/

void coredump_dump(FAR struct tcb_s *tcb);

#endif /* __SCHED_MISC_COREDUMP_H */
