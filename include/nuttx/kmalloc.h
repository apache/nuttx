/****************************************************************************
 * include/nuttx/kmalloc.h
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

#ifndef __INCLUDE_NUTTX_KMALLOC_H
#define __INCLUDE_NUTTX_KMALLOC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/types.h>
#include <stdbool.h>
#include <stdlib.h>

#include <nuttx/mm/mm.h>

#ifdef CONFIG_MM_KERNEL_HEAP
#include <nuttx/sched.h>
#endif

/****************************************************************************
 * Public Types
 ****************************************************************************/

/****************************************************************************
 * Public Data
 ****************************************************************************/

#undef KMALLOC_EXTERN
#if defined(__cplusplus)
#  define KMALLOC_EXTERN extern "C"
extern "C"
{
#else
#  define KMALLOC_EXTERN extern
#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/* For a monolithic, kernel-mode NuttX build.  Special allocators must be
 * used.  Otherwise, the standard allocators prototyped in stdlib.h may
 * be used for both the kernel- and user-mode objects.
 */

/* This family of allocators is used to manage user-accessible memory
 * from the kernel.  In the flat build, the following are declared in
 * stdlib.h and are directly callable.  In the kernel-phase of the kernel
 * build, the following are defined in userspace.h as macros that call
 * into user-space via a header at the beginning of the user-space blob.
 */

#define kumm_initialize(h,s)     umm_initialize(h,s)
#define kumm_addregion(h,s)      umm_addregion(h,s)

#define kumm_calloc(n,s)         calloc(n,s)
#define kumm_malloc(s)           malloc(s)
#define kumm_malloc_size(p)      malloc_size(p)
#define kumm_zalloc(s)           zalloc(s)
#define kumm_realloc(p,s)        realloc(p,s)
#define kumm_memalign(a,s)       memalign(a,s)
#define kumm_free(p)             free(p)
#define kumm_delayfree(p)        umm_delayfree(p)
#define kumm_delayfreecb(p,cb)   umm_delayfreecb(p,cb)
#define kumm_mallinfo()          mallinfo()
#define kumm_memdump(p)          umm_memdump(p)
#define kumm_heapmember(p)       umm_heapmember(p)

/* This family of allocators is used to manage kernel protected memory */

#if !defined(CONFIG_MM_KERNEL_HEAP) && defined(CONFIG_MM_TASK_HEAP) && \
    defined(CONFIG_BUILD_FLAT)
/* There is no kernel heap, and malloc() uses the heap of the calling task.
 * That heap is freed when the task ends, but the memory that the kernel
 * allocates for a task can live longer (a file or a socket that another
 * task uses too, for example).  So it comes from the system heap.
 */

#  define kmm_initialize(h,s)    /* Initialization done by kumm_initialize */
#  define kmm_addregion(h,s)     mm_addregion(KNR_HEAP,h,s)

#  define kmm_calloc(n,s)        mm_calloc(KNR_HEAP,n,s)
#  define kmm_malloc(s)          mm_malloc(KNR_HEAP,s)
#  define kmm_malloc_size(p)     mm_malloc_size(KNR_HEAP,p)
#  define kmm_zalloc(s)          mm_zalloc(KNR_HEAP,s)
#  define kmm_realloc(p,s)       mm_realloc(KNR_HEAP,p,s)
#  define kmm_memalign(a,s)      mm_memalign(KNR_HEAP,a,s)
#  define kmm_free(p)            mm_free(KNR_HEAP,p)
#  define kmm_delayfree(p)       mm_delayfree(KNR_HEAP,p)
#  define kmm_delayfreecb(p,cb)  mm_delayfreecb(KNR_HEAP,p,cb)
#  define kmm_mallinfo()         mm_mallinfo(KNR_HEAP)
#  define kmm_heapmember(p)      mm_heapmember(KNR_HEAP,p)
#  define kmm_memdump(p)         mm_memdump(KNR_HEAP,p)

#elif !defined(CONFIG_MM_KERNEL_HEAP)
/* If this the kernel phase of a kernel build, and there are only user-space
 * allocators, then the following are defined in userspace.h as macros that
 * call into user-space via a header at the beginning of the user-space blob.
 */

#  define kmm_initialize(h,s)    /* Initialization done by kumm_initialize */
#  define kmm_addregion(h,s)     kumm_addregion(h,s)

#  define kmm_calloc(n,s)        kumm_calloc(n,s)
#  define kmm_malloc(s)          kumm_malloc(s)
#  define kmm_malloc_size(p)     kumm_malloc_size(p)
#  define kmm_zalloc(s)          kumm_zalloc(s)
#  define kmm_realloc(p,s)       kumm_realloc(p,s)
#  define kmm_memalign(a,s)      kumm_memalign(a,s)
#  define kmm_free(p)            kumm_free(p)
#  define kmm_delayfree(p)       kumm_delayfree(p)
#  define kmm_delayfreecb(p,cb)  kumm_delayfreecb(p,cb)
#  define kmm_mallinfo()         kumm_mallinfo()
#  define kmm_heapmember(p)      kumm_heapmember(p)
#  define kmm_memdump(p)         kumm_memdump(p)

#else
/* Otherwise, the kernel-space allocators are declared in
 * include/nuttx/mm/mm.h and we can call them directly.
 */

#endif

#if defined(CONFIG_MM_KERNEL_HEAP) || defined(CONFIG_MM_TASK_HEAP)
/****************************************************************************
 * Group memory management
 *
 *   Manage memory allocations appropriately for the group type.  If the
 *   memory is part of a privileged group, then it should be allocated so
 *   that it is only accessible by privileged code;  Otherwise, it is a
 *   user mode group and must be allocated so that it accessible by
 *   unprivileged code.
 *
 ****************************************************************************/

struct task_group_s;

/* Functions defined in group/group_malloc.c ********************************/

FAR void *group_malloc(FAR struct task_group_s *group, size_t nbytes);

/* Functions defined in group/group_realloc.c *******************************/

FAR void *group_realloc(FAR struct task_group_s *group, FAR void *oldmem,
                        size_t newsize);

/* Functions defined in group/group_zalloc.c ********************************/

FAR void *group_zalloc(FAR struct task_group_s *group, size_t nbytes);

/* Functions defined in group/group_free.c **********************************/

void group_free(FAR struct task_group_s *group, FAR void *mem);
void group_delayfree(FAR struct task_group_s *group, FAR void *mem);

/* Functions defined in group/group_memalign.c ******************************/

FAR void *group_memalign(FAR struct task_group_s *group, size_t alignment,
                         size_t nbytes);
#else
  /* In the flat build, there is only one memory allocator and no distinction
   * in privileges.
   */

#  define group_malloc(g,n)      kumm_malloc(n)
#  define group_realloc(g,p,s)   kumm_realloc((p),(s))
#  define group_zalloc(g,n)      kumm_zalloc(n)
#  define group_free(g,m)        kumm_free(m)
#  define group_delayfree(g,m)    kumm_delayfree(m)
#  define group_memalign(g,a,n)  kumm_memalign(a,n)
#endif

#undef KMALLOC_EXTERN
#if defined(__cplusplus)
}
#endif

#endif /* __INCLUDE_NUTTX_KMALLOC_H */
