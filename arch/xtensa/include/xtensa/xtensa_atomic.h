/****************************************************************************
 * arch/xtensa/include/xtensa/xtensa_atomic.h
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

#ifndef __ARCH_XTENSA_INCLUDE_XTENSA_XTENSA_ATOMIC_H
#define __ARCH_XTENSA_INCLUDE_XTENSA_XTENSA_ATOMIC_H

/* Helpers for the <arch/chip/atomic.h> of chips that select
 * CONFIG_XTENSA_DISABLE_HW_ATOMICS: the code is built with
 * -mdisable-hardware-atomics because S32C1I is not atomic on some of the
 * chip's data memory.  The chip header uses S32C1I where it is atomic and
 * the locked operations below elsewhere.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/compiler.h>

#include <stdbool.h>
#include <stdint.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Read-modify-write operations of xtensa_atomic_locked_rmw() */

#define XTENSA_ATOMIC_ADD   0
#define XTENSA_ATOMIC_SUB   1
#define XTENSA_ATOMIC_AND   2
#define XTENSA_ATOMIC_OR    3
#define XTENSA_ATOMIC_XOR   4
#define XTENSA_ATOMIC_NAND  5
#define XTENSA_ATOMIC_XCHG  6

#ifndef __ASSEMBLY__

/****************************************************************************
 * Inline Functions
 ****************************************************************************/

/* S32C1I: store "desired" if *ptr == "expected"; return the old *ptr. */

static __nx_always_inline_function
uint32_t xtensa_atomic_cas(volatile uint32_t *ptr, uint32_t expected,
                           uint32_t desired)
{
  __asm__ __volatile__
    (
      "wsr %2, scompare1\n"
      "rsync\n"
      "s32c1i %0, %1, 0\n"
      : "+r"(desired)
      : "r"(ptr), "r"(expected)
      : "memory"
    );

  return desired;
}

/* The value of "old" after the operation "op" with "value" */

static __nx_always_inline_function
uint32_t xtensa_atomic_apply(int op, uint32_t old, uint32_t value)
{
  switch (op)
    {
      case XTENSA_ATOMIC_ADD:
        return old + value;

      case XTENSA_ATOMIC_SUB:
        return old - value;

      case XTENSA_ATOMIC_AND:
        return old & value;

      case XTENSA_ATOMIC_OR:
        return old | value;

      case XTENSA_ATOMIC_XOR:
        return old ^ value;

      case XTENSA_ATOMIC_NAND:
        return ~(old & value);

      default:
        return value;
    }
}

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/* 4-byte operations as plain loads and stores under one lock, in
 * libs/libc/machine/xtensa/arch_atomic_lock.c, for memory where S32C1I is
 * not atomic.  The kernel, and flat builds, disable interrupts and, with
 * SMP, also take a lock word in internal RAM with S32C1I.  User space of
 * protected and kernel builds cannot disable interrupts, so it locks the
 * scheduler, which is a lock only without SMP.  Every operation is a full
 * barrier.
 */

uint32_t xtensa_atomic_locked_load(const volatile void *ptr);
void xtensa_atomic_locked_store(volatile void *ptr, uint32_t value);
uint32_t xtensa_atomic_locked_rmw(volatile void *ptr, int op,
                                  uint32_t value);
bool xtensa_atomic_locked_cmpxchg(volatile void *ptr,
                                  uint32_t *expect, uint32_t desired);

#ifdef __cplusplus
}
#endif

#endif /* __ASSEMBLY__ */

#endif /* __ARCH_XTENSA_INCLUDE_XTENSA_XTENSA_ATOMIC_H */
