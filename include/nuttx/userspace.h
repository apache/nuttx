/****************************************************************************
 * include/nuttx/userspace.h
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

#ifndef __INCLUDE_NUTTX_USERSPACE_H
#define __INCLUDE_NUTTX_USERSPACE_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/types.h>
#include <stdint.h>
#include <signal.h>

#include <nuttx/percpu.h>
#include <nuttx/lib/builtin.h>

#ifdef CONFIG_BUILD_PROTECTED

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Configuration ************************************************************/

/* If CONFIG_BUILD_PROTECTED, then CONFIG_NUTTX_USERSPACE must be defined to
 * provide the address where the user-space header can be found in memory.
 */

#ifndef CONFIG_NUTTX_USERSPACE
#  error "CONFIG_NUTTX_USERSPACE is not defined"
#endif

/* Let's insist on 4-byte alignment.  This alignment may not be required
 * technically for all platforms.  However, neither is it an unreasonable
 * requirement for any platform.
 */

#if (CONFIG_NUTTX_USERSPACE & 3) != 0
#  warning "CONFIG_NUTTX_USERSPACE is not aligned to a 4-byte boundary"
#endif

/* Helper Macros ************************************************************/

/* This macro is used to access the struct userpace_s header that can be
 * found at the beginning of the user-space blob.
 */

#define USERSPACE                    ((FAR struct userspace_s *)CONFIG_NUTTX_USERSPACE)

/* These macros help kernelspace to access userspace percpu values */

#ifdef CONFIG_PERCPU_ARRAY
#  define per_cpu_var_user_smp(v, c) v[c]
#  define this_cpu_var_user(v)       v[this_cpu()]
#elif defined(__KERNEL__)
#  define per_cpu_var_user_smp(v, c) (*(FAR typeof(v) *)((uintptr_t)&(v) + USERSPACE->us_offset_percpu * (c)))
#  ifndef up_this_cpu_var_user
#    define this_cpu_var_user(v)       (*(FAR typeof(v) *)((uintptr_t)&(v) + USERSPACE->us_offset_percpu * this_cpu()))
#  else
#    define this_cpu_var_user(v)       up_this_cpu_var_user(v)
#  endif
#else
#  define per_cpu_var_user_smp(v, c) (*(FAR typeof(v) *)((uintptr_t)&(v) + PERCPU_OFFSET * (c)))
#  ifndef up_this_cpu_var_user
#    define this_cpu_var_user(v)       (*(FAR typeof(v) *)((uintptr_t)&(v) + PERCPU_OFFSET * this_cpu()))
#  else
#    define this_cpu_var_user(v)       up_this_cpu_var_user(v)
#  endif
#endif

#ifdef CONFIG_SMP
#  define this_cpu_var_user_smp(v)   this_cpu_var_user(v)
#else
#  define this_cpu_var_user_smp(v)   v[0]
#endif

#ifdef CONFIG_BMP
#  define this_cpu_var_user_bmp(v)   this_cpu_var_user(v)
#else
#  define this_cpu_var_user_bmp(v)   v
#endif

/* Unify all USERSPCE_HEAP usage */

#define USERSPACE_HEAP               (this_cpu_var_user_bmp(*USERSPACE->us_data->us_heap))

/* In user space, these functions are directly callable.  In kernel space,
 * they can be called through the userspace structure.
 */

/****************************************************************************
 * Public Type Definitions
 ****************************************************************************/

struct mm_heap_s; /* Forward reference */

struct userspace_data_s
{
  FAR struct mm_heap_s **us_heap;
};

/* Argument type for umm_initialize() */

struct userspace_init_s
{
  FAR void *us_heapaddr;
  size_t us_heapsize;
};

/* Every user-space blob starts with a header that provides information about
 * the blob.  The form of that header is provided by struct userspace_s. An
 * instance of this is expected to reside at CONFIG_NUTTX_USERSPACE.
 */

struct userspace_s
{
  /* General memory map */

  main_t    us_entrypoint;
  uintptr_t us_textstart;
  uintptr_t us_textend;
#ifdef CONFIG_PERCPU_SECTION
  uintptr_t us_datasource_percpu;
  uintptr_t us_datastart_percpu;
  uintptr_t us_dataend_percpu;
  uintptr_t us_bssstart_percpu;
  uintptr_t us_bssend_percpu;
  uintptr_t us_offset_percpu;
#endif
  uintptr_t us_datasource;
  uintptr_t us_datastart;
  uintptr_t us_dataend;
  uintptr_t us_bssstart;
  uintptr_t us_bssend;
  uintptr_t us_heapend;

#ifdef CONFIG_SCHED_BACKTRACE
  uintptr_t us_unwindstart;
  uintptr_t us_unwindend;
#endif

  /* User data memory structure */

  FAR struct userspace_data_s *us_data;

  /* Task startup routine */

  CODE void (*task_startup)(main_t entrypt, int argc, FAR char *argv[]);

  /* Signal handler trampoline */

#ifdef CONFIG_ENABLE_ALL_SIGNALS
  CODE void (*signal_handler)(_sa_sigaction_t sighand, int signo,
    FAR siginfo_t *info, FAR void *ucontext);
#endif

  /* User-space work queue support */

#ifdef CONFIG_LIBC_USRWORK
  CODE int (*work_usrstart)(void);
#endif

  /* User-space heap initialization before up_initialize() */

  CODE void (*umm_initialize)(FAR const struct userspace_init_s *arg);

  /* Builtin support */

#ifdef CONFIG_BUILTIN
  FAR const int *builtin_count;
  FAR const struct builtin_s *builtins;
#endif
};

/****************************************************************************
 * Public Data
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/* This entry point must be supplied by the application */

#ifdef CONFIG_INIT_ENTRYPOINT
int CONFIG_INIT_ENTRYPOINT(int argc, FAR char *argv[]);
#endif

/****************************************************************************
 * Name: nxuser_init
 *
 * Description:
 *   User-space application entry point.
 *
 ****************************************************************************/

int nxuser_init(int argc, char *argv[]);

void nxuser_umm_init(FAR const struct userspace_init_s *a);

#ifdef __cplusplus
}
#endif

#endif /* CONFIG_BUILD_PROTECTED */
#endif /* __INCLUDE_NUTTX_USERSPACE_H */
