/****************************************************************************
 * sched/semaphore/semaphore.h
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

#ifndef __SCHED_SEMAPHORE_SEMAPHORE_H
#define __SCHED_SEMAPHORE_SEMAPHORE_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/compiler.h>
#include <nuttx/semaphore.h>
#include <nuttx/sched.h>

#include <stdint.h>
#include <stdbool.h>

#if defined(CONFIG_ARCH_ADDRENV) && defined(CONFIG_BUILD_KERNEL)
#  include <nuttx/arch.h>
#elif defined(CONFIG_BUILD_PROTECTED) && defined(CONFIG_MM_KERNEL_HEAP)
#  include <nuttx/mm/mm.h>
#  include <nuttx/userspace.h>
#endif

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* A semaphore in the memory of user code.  User code can write its words
 * at any time.  Without an address environment or a kernel heap, it cannot
 * be told from a semaphore of the kernel.
 */

#if defined(CONFIG_ARCH_ADDRENV) && defined(CONFIG_BUILD_KERNEL)
#  define NXSEM_USER(s) up_addrenv_user_vaddr((uintptr_t)(s))
#elif defined(CONFIG_BUILD_PROTECTED) && defined(CONFIG_MM_KERNEL_HEAP)
#  define NXSEM_USER(s) \
     (((uintptr_t)(s) >= USERSPACE->us_datastart && \
       (uintptr_t)(s) < USERSPACE->us_dataend) || \
      ((uintptr_t)(s) >= USERSPACE->us_bssstart && \
       (uintptr_t)(s) < USERSPACE->us_bssend) || \
      umm_heapmember(s))
#else
#  define NXSEM_USER(s) false
#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/* Common semaphore logic */

#ifdef CONFIG_PRIORITY_INHERITANCE
void nxsem_initialize(void);
#else
#  define nxsem_initialize()
#endif

/* Wake up a thread that is waiting on semaphore */

void nxsem_wait_irq(FAR struct tcb_s *wtcb, int errcode);

/* Access the semaphore of a waiter that can be in another address
 * environment.
 */

struct addrenv_s;

#ifdef CONFIG_BUILD_KERNEL
bool nxsem_waiter_select(FAR struct tcb_s *wtcb,
                         FAR struct addrenv_s **oldenv);
void nxsem_waiter_restore(FAR struct tcb_s *rtcb,
                          FAR struct addrenv_s *oldenv);
#else
static inline bool nxsem_waiter_select(FAR struct tcb_s *wtcb,
                                       FAR struct addrenv_s **oldenv)
{
  return false;
}

static inline void nxsem_waiter_restore(FAR struct tcb_s *rtcb,
                                        FAR struct addrenv_s *oldenv)
{
}
#endif

/* Tell if a user mutex is in a shared mapping, or check a user mutex
 * holder before changing it.
 */

#if defined(CONFIG_BUILD_KERNEL) && defined(CONFIG_ARCH_VMA_MAPPING)
bool nxsem_shared(FAR sem_t *sem);
#else
static inline bool nxsem_shared(FAR sem_t *sem)
{
  UNUSED(sem);
  return false;
}
#endif

#ifdef CONFIG_PRIORITY_PROTECT
bool nxsem_holder_allowed(FAR struct tcb_s *rtcb, FAR struct tcb_s *htcb,
                          FAR sem_t *sem, bool shared);
#endif

/* Handle semaphore timer expiration */

uint64_t nxsem_timeout(FAR const hrtimer_t *timer, uint64_t expired);

/* Recover semaphore resources with a task or thread is destroyed */

void nxsem_recover(FAR struct tcb_s *tcb, tstate_t exit_state);

/* Wake the threads that wait for a mutex of a thread that ended */

void nxsem_recover_mholder(FAR struct tcb_s *tcb);

/* Empty the wait list of a semaphore that fork() copied */

#ifdef CONFIG_ARCH_HAVE_FORK
bool nxsem_drop_copied_waiters(FAR sem_t *sem);
#endif

/* Special logic needed only by priority inheritance to manage collections of
 * holders of semaphores.
 */

#ifdef CONFIG_PRIORITY_INHERITANCE
void nxsem_initialize_holders(void);
void nxsem_destroyholder(FAR sem_t *sem);
void nxsem_add_holder(FAR sem_t *sem);
void nxsem_add_holder_tcb(FAR struct tcb_s *htcb, FAR sem_t *sem);
void nxsem_boost_priority(FAR sem_t *sem);
void nxsem_release_holder(FAR sem_t *sem);
int nxsem_holder_priority(FAR struct tcb_s *tcb);
void nxsem_restore_baseprio(FAR struct tcb_s *stcb, FAR sem_t *sem);
void nxsem_canceled(FAR struct tcb_s *stcb, FAR sem_t *sem);
void nxsem_release_all(FAR struct tcb_s *stcb);
#else
#  define nxsem_initialize_holders()
#  define nxsem_destroyholder(sem)
#  define nxsem_add_holder(sem)
#  define nxsem_add_holder_tcb(htcb,sem)
#  define nxsem_boost_priority(sem)
#  define nxsem_release_holder(sem)
#  define nxsem_restore_baseprio(stcb,sem)
#  define nxsem_canceled(stcb,sem)
#  define nxsem_release_all(stcb)
#endif

/* Special logic needed only by priority protect */

#ifdef CONFIG_PRIORITY_PROTECT
int nxsem_protect_check(FAR sem_t *sem);
void nxsem_protect_acquire(FAR struct tcb_s *tcb, FAR sem_t *sem);
void nxsem_protect_release(FAR struct tcb_s *tcb, FAR sem_t *sem);
void nxsem_protect_release_all(FAR struct tcb_s *tcb);
int nxsem_protect_maxceiling(FAR struct tcb_s *tcb);
int nxsem_protect_wait(FAR sem_t *sem);
void nxsem_protect_post(FAR sem_t *sem);
#else
#  define nxsem_protect_release_all(tcb)
#  define nxsem_protect_maxceiling(tcb) (0)
#endif

#ifdef __cplusplus
}
#endif

#endif /* __SCHED_SEMAPHORE_SEMAPHORE_H */
