/****************************************************************************
 * include/nuttx/init.h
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

#ifndef __INCLUDE_NUTTX_INIT_H
#define __INCLUDE_NUTTX_INIT_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/compiler.h>
#include <nuttx/sched.h>

#include <stdint.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Macros for testing which OS services are available at this phase of
 * initialization.
 */

#define OSINIT_TASK_READY()      (g_nx_initstate >= OSINIT_TASKLISTS)
#define OSINIT_MM_READY()        (g_nx_initstate >= OSINIT_MEMORY)
#define OSINIT_HW_READY()        (g_nx_initstate >= OSINIT_HARDWARE)
#define OSINIT_OS_READY()        (g_nx_initstate >= OSINIT_OSREADY)
#define OSINIT_IDLELOOP()        (g_nx_initstate >= OSINIT_IDLELOOP)
#define OSINIT_IS_PANIC()        (g_nx_initstate >= OSINIT_PANIC)
#define OSINIT_IS_FATAL()        (g_nx_initstate >= OSINIT_FATAL)
#define OSINIT_OS_INITIALIZING() (g_nx_initstate  < OSINIT_OSREADY)

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* Initialization state.  OS bring-up occurs in several phases: */

enum nx_initstate_e
{
  OSINIT_POWERUP   = 0,  /* Power-up.  No initialization yet performed.
                          * Depends on .bss initialization logic for this
                          * value. */
  OSINIT_BOOT      = 1,  /* Basic boot up initialization is complete.  OS
                          * services and hardware resources are not yet
                          * available. */
  OSINIT_TASKLISTS = 2,  /* Head of ready-to-run/assigned task lists valid */
  OSINIT_MEMORY    = 3,  /* The memory manager has been initialized */
  OSINIT_HARDWARE  = 4,  /* MCU-specific hardware is initialized.  Hardware
                          * resources such as timers and device drivers are
                          * now available.  Low-level OS services sufficient
                          * to support the hardware are also available but
                          * the OS has not yet completed its full
                          * initialization. */
  OSINIT_OSREADY   = 5,  /* The OS is fully initialized and multi-tasking is
                          * active. */
  OSINIT_IDLELOOP  = 6,  /* The OS enter idle loop. */
  OSINIT_RESET     = 7,  /* The OS is in resetting process. */
  OSINIT_PANIC     = 8,  /* Fatal error happened.  panic_notifier
                          * runs on the Level-1 _assert() path only. */
  OSINIT_FATAL     = 9   /* Recursive _assert() detected.  Only
                          * up_puts() and reset_board() are allowed;
                          * panic_notifier and any subsystem that
                          * could fault are off-limits. */
};

/****************************************************************************
 * Public Data
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/* This is the current initialization state.  The level of initialization
 * is only important early in the start-up sequence when certain OS or
 * hardware resources may not yet be available to the OS-internal logic.
 */

/* See enum nx_initstate_e */

DECLARE_PER_CPU_BMP(volatile enum nx_initstate_e, g_nx_initstate);
#define g_nx_initstate this_cpu_var_bmp(g_nx_initstate)

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/* Functions contained in nx_task.c *****************************************/

/* OS entry point called by boot logic */

void nx_start(void);

#ifdef __cplusplus
}
#endif

#endif /* __INCLUDE_NUTTX_INIT_H */
