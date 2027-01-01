/****************************************************************************
 * include/execinfo.h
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

#ifndef __INCLUDE_EXECINFO_H
#define __INCLUDE_EXECINFO_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <assert.h>
#include <errno.h>
#include <sched.h>
#include <stdint.h>
#include <stdio.h>
#include <sys/types.h>
#include <unistd.h>

/* The OS calls the backtrace functions of the scheduler for its own thread
 * directly.  A program gets backtrace() and dump_stack() as functions of
 * the C library, and no kernel header.
 */

#ifdef __KERNEL__
#  include <nuttx/sched.h>
#endif

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* 3: ' 0x' prefix */

#define BACKTRACE_PTR_FMT_WIDTH  ((int)sizeof(uintptr_t) * 2 + 3)

/* Buffer size needed to hold formatted `depth` backtraces */

#define BACKTRACE_BUFFER_SIZE(d) (BACKTRACE_PTR_FMT_WIDTH * (d) + 1)

#ifdef __KERNEL__
#  define backtrace(b, s) sched_backtrace(gettid(), b, s, 0)
#  define dump_stack()    sched_dumpstack(gettid())
#endif

#ifndef CONFIG_LIBC_BACKTRACE_DEPTH
#  define CONFIG_LIBC_BACKTRACE_DEPTH 0
#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#if defined(__cplusplus)
extern "C"
{
#endif

#ifndef __KERNEL__
int backtrace(FAR void **buffer, int size);
void dump_stack(void);
#endif

FAR char **backtrace_symbols(FAR void *const *buffer, int size);
void backtrace_symbols_fd(FAR void *const *buffer, int size, int fd);
int backtrace_format(FAR char *buffer, int size,
                     FAR void *backtrace[], int depth);

#if CONFIG_LIBC_BACKTRACE_DEPTH > 0
FAR void *backtrace_record(int skip);
void backtrace_remove(FAR void *index);
FAR void **backtrace_get(FAR void *index, FAR int *size);
void backtrace_dump(void);
#else
#  define backtrace_record(skip) (NULL)
#  define backtrace_remove(index)
#  define backtrace_get(index, size) (*(size) = 0, NULL)
#  define backtrace_dump()
#endif

#if defined(__cplusplus)
}
#endif

#endif /* __INCLUDE_EXECINFO_H */
