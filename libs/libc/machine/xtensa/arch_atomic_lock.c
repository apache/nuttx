/****************************************************************************
 * libs/libc/machine/xtensa/arch_atomic_lock.c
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

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stdint.h>

#include <nuttx/irq.h>
#include <arch/xtensa/xtensa_atomic.h>

#if !defined(CONFIG_BUILD_FLAT) && !defined(__KERNEL__)
#  include <sched.h>
#endif

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* User space of protected and kernel builds cannot disable interrupts, so
 * it locks the scheduler.  That excludes other user threads only without
 * SMP.  This libc copy's lock word would not exclude the kernel either.
 */

#if !defined(CONFIG_BUILD_FLAT) && !defined(__KERNEL__)
#  ifdef CONFIG_SMP
#    error "User-space atomics with CONFIG_XTENSA_DISABLE_HW_ATOMICS need !CONFIG_SMP"
#  endif
#  define XTENSA_ATOMIC_USER 1
#endif

#define XTENSA_ATOMIC_MEMW() __asm__ __volatile__("memw" : : : "memory")

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* With SMP, the lock word, in .bss in internal RAM, where S32C1I works.
 * Each libc copy (kernel, user space) has its own.
 */

#if defined(CONFIG_SMP) && !defined(XTENSA_ATOMIC_USER)
static volatile uint32_t g_xtensa_atomic_lock;
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/* Interrupts must be off in the kernel: without SMP they are the whole
 * lock, and with SMP an interrupt handler that runs a locked operation on
 * this CPU would spin forever on the lock held by the code it interrupted.
 */

static inline irqstate_t xtensa_atomic_lock(void)
{
#ifdef XTENSA_ATOMIC_USER
  sched_lock();
  XTENSA_ATOMIC_MEMW();
  return 0;
#else
  irqstate_t flags = irq_save();

#  ifdef CONFIG_SMP
  while (xtensa_atomic_cas(&g_xtensa_atomic_lock, 0, 1) != 0)
    {
    }
#  endif

  XTENSA_ATOMIC_MEMW();
  return flags;
#endif
}

static inline void xtensa_atomic_unlock(irqstate_t flags)
{
  XTENSA_ATOMIC_MEMW();

#ifdef XTENSA_ATOMIC_USER
  UNUSED(flags);
  sched_unlock();
#else
#  ifdef CONFIG_SMP
  g_xtensa_atomic_lock = 0;
#  endif

  irq_restore(flags);
#endif
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

uint32_t xtensa_atomic_locked_load(const volatile void *ptr)
{
  irqstate_t flags = xtensa_atomic_lock();
  uint32_t ret = *(const volatile uint32_t *)ptr;

  xtensa_atomic_unlock(flags);
  return ret;
}

void xtensa_atomic_locked_store(volatile void *ptr, uint32_t value)
{
  irqstate_t flags = xtensa_atomic_lock();

  *(volatile uint32_t *)ptr = value;
  xtensa_atomic_unlock(flags);
}

/* Skip the store when the value is unchanged, so that a thread spinning
 * on an exchange of 1 cannot overwrite a concurrent plain store of 0,
 * which the compiler emits for an aligned 4-byte __atomic_store_n()
 * without calling a library function.
 */

uint32_t xtensa_atomic_locked_rmw(volatile void *ptr, int op,
                                  uint32_t value)
{
  volatile uint32_t *p = (volatile uint32_t *)ptr;
  irqstate_t flags = xtensa_atomic_lock();
  uint32_t old = *p;
  uint32_t new = xtensa_atomic_apply(op, old, value);

  if (new != old)
    {
      *p = new;
    }

  xtensa_atomic_unlock(flags);
  return old;
}

bool xtensa_atomic_locked_cmpxchg(volatile void *ptr,
                                  uint32_t *expect, uint32_t desired)
{
  volatile uint32_t *p = (volatile uint32_t *)ptr;
  irqstate_t flags = xtensa_atomic_lock();
  uint32_t old = *p;

  if (old == *expect)
    {
      *p = desired;
    }

  xtensa_atomic_unlock(flags);

  if (old == *expect)
    {
      return true;
    }

  *expect = old;
  return false;
}
