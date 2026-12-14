/****************************************************************************
 * include/syscall.h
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

#ifndef __INCLUDE_SYSCALL_H
#define __INCLUDE_SYSCALL_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

/* This is just a wrapper around sys/syscall.h and arch/syscall.h */

#include <sys/syscall.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The syscall wrappers of sched/sched_note.c are built and linked with
 * --wrap whenever CONFIG_SCHED_INSTRUMENTATION_SYSCALL is enabled, for
 * any build mode: they record the syscall notes of the calls of the
 * kernel itself, and, with CONFIG_LIB_SYSCALL, of user-space calls that
 * go through the stubs.  Align the UP_WRAPSYM()/UP_REALSYM() spellings
 * with that condition, so that code which includes this header calls
 * the real symbol where the wrapper is in effect.  de78522658 ("drivers
 * note: REALSYM perf_xxx") tied them to CONFIG_LIB_SYSCALL as well;
 * without it, a flat build with syscall notes resolved the identity
 * macros into the wrapped symbols and the note timestamp recursion
 * stayed.
 */

#ifdef CONFIG_SCHED_INSTRUMENTATION_SYSCALL
#  ifndef UP_WRAPSYM
#    define UP_WRAPSYM(s) __wrap_##s
#  endif
#  ifndef UP_REALSYM
#    define UP_REALSYM(s) __real_##s
#  endif
#else
#  define UP_WRAPSYM(s) s
#  define UP_REALSYM(s) s
#endif

/****************************************************************************
 * Public Type Definitions
 ****************************************************************************/

/****************************************************************************
 * Public Functions Definitions
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

#ifdef __cplusplus
}
#endif

#endif /* __INCLUDE_SYSCALL_H */
