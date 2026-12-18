/****************************************************************************
 * arch/xtensa/include/esp32s3/atomic.h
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

#ifndef __ARCH_XTENSA_INCLUDE_ESP32S3_ATOMIC_H
#define __ARCH_XTENSA_INCLUDE_ESP32S3_ATOMIC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/compiler.h>

#include <stdbool.h>
#include <stdint.h>

#include <arch/xtensa/xtensa_atomic.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* With CONFIG_ESP32S3_SPIRAM the code is built with
 * -mdisable-hardware-atomics, because S32C1I is atomic on internal RAM but
 * not on external PSRAM, which the data bus maps at
 * SOC_EXTRAM_DATA_LOW..SOC_EXTRAM_DATA_HIGH.  The 4-byte operations below
 * use S32C1I inline on internal RAM, and call the locked operations of
 * <arch/xtensa/xtensa_atomic.h> on PSRAM.  The memory order is ignored:
 * every operation is a full barrier.
 */

#define ESP32S3_ATOMIC_EXTRAM_LOW   0x3c000000 /* SOC_EXTRAM_DATA_LOW */
#define ESP32S3_ATOMIC_EXTRAM_HIGH  0x3e000000 /* SOC_EXTRAM_DATA_HIGH */

#define ESP32S3_ATOMIC_IS_EXTRAM(ptr)                                    \
  ((uintptr_t)(ptr) >= ESP32S3_ATOMIC_EXTRAM_LOW &&                      \
   (uintptr_t)(ptr) < ESP32S3_ATOMIC_EXTRAM_HIGH)

#define ESP32S3_ATOMIC_MEMW() __asm__ __volatile__("memw" : : : "memory")

#ifndef ARCH_ATOMIC_SPECIFIER
#  define ARCH_ATOMIC_SPECIFIER static __nx_always_inline_function
#endif

#define ARCH_ATOMIC_STORE(func, t)                                       \
  ARCH_ATOMIC_SPECIFIER                                                  \
  void func(volatile void *ptr, t value, int memorder)                   \
  {                                                                      \
    esp32s3_atomic_store(ptr, (uint32_t)value);                          \
  }

#define ARCH_ATOMIC_LOAD(func, t)                                        \
  ARCH_ATOMIC_SPECIFIER                                                  \
  t func(const volatile void *ptr, int memorder)                         \
  {                                                                      \
    return (t)esp32s3_atomic_load(ptr);                                  \
  }

#define ARCH_ATOMIC_EXCHANGE(func, t)                                    \
  ARCH_ATOMIC_SPECIFIER                                                  \
  t func(volatile void *ptr, t value, int memorder)                      \
  {                                                                      \
    return (t)esp32s3_atomic_rmw(ptr, XTENSA_ATOMIC_XCHG,                \
                                 (uint32_t)value);                       \
  }

#define ARCH_ATOMIC_COMPARE_EXCHANGE(func, t)                            \
  ARCH_ATOMIC_SPECIFIER                                                  \
  bool func(volatile void *ptr, volatile void *expect,                   \
            t desired, bool weak, int success, int failure)              \
  {                                                                      \
    return esp32s3_atomic_cmpxchg(ptr, (uint32_t *)expect,               \
                                  (uint32_t)desired);                    \
  }

#define ARCH_ATOMIC_FLAGS_TEST_AND_SET(func, t)                          \
  ARCH_ATOMIC_SPECIFIER                                                  \
  t func(volatile void *ptr, int memorder)                               \
  {                                                                      \
    return (t)esp32s3_atomic_rmw(ptr, XTENSA_ATOMIC_XCHG, 1);            \
  }

#define ARCH_ATOMIC_FETCH_OP(func, t, op)                                \
  ARCH_ATOMIC_SPECIFIER                                                  \
  t func(volatile void *ptr, t value, int memorder)                      \
  {                                                                      \
    return (t)esp32s3_atomic_rmw(ptr, op, (uint32_t)value);              \
  }

#define ARCH_ATOMIC_DEFINE(prefix, t, n)                                 \
  ARCH_ATOMIC_STORE(prefix ## _store_ ## n, t)                           \
  ARCH_ATOMIC_LOAD(prefix ## _load_ ## n, t)                             \
  ARCH_ATOMIC_EXCHANGE(prefix ## _exchange_ ## n, t)                     \
  ARCH_ATOMIC_COMPARE_EXCHANGE(prefix ## _compare_exchange_ ## n, t)     \
  ARCH_ATOMIC_FLAGS_TEST_AND_SET(prefix ## _flags_test_and_set_ ## n, t) \
  ARCH_ATOMIC_FETCH_OP(prefix ## _fetch_add_ ## n, t, XTENSA_ATOMIC_ADD) \
  ARCH_ATOMIC_FETCH_OP(prefix ## _fetch_sub_ ## n, t, XTENSA_ATOMIC_SUB) \
  ARCH_ATOMIC_FETCH_OP(prefix ## _fetch_and_ ## n, t, XTENSA_ATOMIC_AND) \
  ARCH_ATOMIC_FETCH_OP(prefix ## _fetch_or_ ## n, t, XTENSA_ATOMIC_OR)   \
  ARCH_ATOMIC_FETCH_OP(prefix ## _fetch_xor_ ## n, t, XTENSA_ATOMIC_XOR)

/* __sync_<op>_and_fetch() */

#define ARCH_SYNC_OP_FETCH(func, t, op)                                  \
  ARCH_ATOMIC_SPECIFIER                                                  \
  t func(volatile void *ptr, t value)                                    \
  {                                                                      \
    uint32_t old = esp32s3_atomic_rmw(ptr, op, (uint32_t)value);         \
                                                                         \
    return (t)xtensa_atomic_apply(op, old, (uint32_t)value);             \
  }

/* __sync_fetch_and_<op>() and __sync_lock_test_and_set() */

#define ARCH_SYNC_FETCH_OP(func, t, op)                                  \
  ARCH_ATOMIC_SPECIFIER                                                  \
  t func(volatile void *ptr, t value)                                    \
  {                                                                      \
    return (t)esp32s3_atomic_rmw(ptr, op, (uint32_t)value);              \
  }

#define ARCH_SYNC_BOOL_CMP_SWAP(func, t)                                 \
  ARCH_ATOMIC_SPECIFIER                                                  \
  bool func(volatile void *ptr, t oldvalue, t newvalue)                  \
  {                                                                      \
    uint32_t exp = (uint32_t)oldvalue;                                   \
                                                                         \
    return esp32s3_atomic_cmpxchg(ptr, &exp, (uint32_t)newvalue);        \
  }

#define ARCH_SYNC_VAL_CMP_SWAP(func, t)                                  \
  ARCH_ATOMIC_SPECIFIER                                                  \
  t func(volatile void *ptr, t oldvalue, t newvalue)                     \
  {                                                                      \
    uint32_t exp = (uint32_t)oldvalue;                                   \
                                                                         \
    esp32s3_atomic_cmpxchg(ptr, &exp, (uint32_t)newvalue);               \
    return (t)exp;                                                       \
  }

#define ARCH_SYNC_LOCK_RELEASE(func, t)                                  \
  ARCH_ATOMIC_SPECIFIER                                                  \
  void func(volatile void *ptr)                                          \
  {                                                                      \
    esp32s3_atomic_store(ptr, 0);                                        \
  }

/* The generic set, plus __sync_fetch_and_<op>(), __sync_lock_test_and_set()
 * and __sync_lock_release(), which the compiler also turns into library
 * calls with -mdisable-hardware-atomics.
 */

#define ARCH_SYNC_DEFINE(prefix, t, n)                                   \
  ARCH_SYNC_OP_FETCH(prefix ## _add_and_fetch_ ## n, t,                  \
                     XTENSA_ATOMIC_ADD)                                  \
  ARCH_SYNC_OP_FETCH(prefix ## _sub_and_fetch_ ## n, t,                  \
                     XTENSA_ATOMIC_SUB)                                  \
  ARCH_SYNC_OP_FETCH(prefix ## _or_and_fetch_ ## n, t,                   \
                     XTENSA_ATOMIC_OR)                                   \
  ARCH_SYNC_OP_FETCH(prefix ## _and_and_fetch_ ## n, t,                  \
                     XTENSA_ATOMIC_AND)                                  \
  ARCH_SYNC_OP_FETCH(prefix ## _xor_and_fetch_ ## n, t,                  \
                     XTENSA_ATOMIC_XOR)                                  \
  ARCH_SYNC_OP_FETCH(prefix ## _nand_and_fetch_ ## n, t,                 \
                     XTENSA_ATOMIC_NAND)                                 \
  ARCH_SYNC_BOOL_CMP_SWAP(prefix ## _bool_compare_and_swap_ ## n, t)     \
  ARCH_SYNC_VAL_CMP_SWAP(prefix ## _val_compare_and_swap_ ## n, t)       \
  ARCH_SYNC_FETCH_OP(prefix ## _fetch_and_add_ ## n, t,                  \
                     XTENSA_ATOMIC_ADD)                                  \
  ARCH_SYNC_FETCH_OP(prefix ## _fetch_and_sub_ ## n, t,                  \
                     XTENSA_ATOMIC_SUB)                                  \
  ARCH_SYNC_FETCH_OP(prefix ## _fetch_and_or_ ## n, t,                   \
                     XTENSA_ATOMIC_OR)                                   \
  ARCH_SYNC_FETCH_OP(prefix ## _fetch_and_and_ ## n, t,                  \
                     XTENSA_ATOMIC_AND)                                  \
  ARCH_SYNC_FETCH_OP(prefix ## _fetch_and_xor_ ## n, t,                  \
                     XTENSA_ATOMIC_XOR)                                  \
  ARCH_SYNC_FETCH_OP(prefix ## _fetch_and_nand_ ## n, t,                 \
                     XTENSA_ATOMIC_NAND)                                 \
  ARCH_SYNC_FETCH_OP(prefix ## _lock_test_and_set_ ## n, t,              \
                     XTENSA_ATOMIC_XCHG)                                 \
  ARCH_SYNC_LOCK_RELEASE(prefix ## _lock_release_ ## n, t)

#define ARCH_HAVE_ATOMIC_4

/****************************************************************************
 * Inline Functions
 ****************************************************************************/

static __nx_always_inline_function
uint32_t esp32s3_atomic_load(const volatile void *ptr)
{
  uint32_t ret;

  if (ESP32S3_ATOMIC_IS_EXTRAM(ptr))
    {
      return xtensa_atomic_locked_load(ptr);
    }

  ESP32S3_ATOMIC_MEMW();
  ret = *(const volatile uint32_t *)ptr;
  ESP32S3_ATOMIC_MEMW();
  return ret;
}

static __nx_always_inline_function
void esp32s3_atomic_store(volatile void *ptr, uint32_t value)
{
  if (ESP32S3_ATOMIC_IS_EXTRAM(ptr))
    {
      xtensa_atomic_locked_store(ptr, value);
      return;
    }

  ESP32S3_ATOMIC_MEMW();
  *(volatile uint32_t *)ptr = value;
  ESP32S3_ATOMIC_MEMW();
}

/* Apply "op" with "value" and return the old value.  The S32C1I loop
 * retries until no other CPU changed the word in between.
 */

static __nx_always_inline_function
uint32_t esp32s3_atomic_rmw(volatile void *ptr, int op, uint32_t value)
{
  volatile uint32_t *p = (volatile uint32_t *)ptr;
  uint32_t old;

  if (ESP32S3_ATOMIC_IS_EXTRAM(p))
    {
      return xtensa_atomic_locked_rmw(p, op, value);
    }

  ESP32S3_ATOMIC_MEMW();
  do
    {
      old = *p;
    }
  while (xtensa_atomic_cas(p, old, xtensa_atomic_apply(op, old, value))
         != old);

  ESP32S3_ATOMIC_MEMW();
  return old;
}

/* Store "desired" if *ptr == *expect and return true; otherwise copy *ptr
 * to *expect and return false.
 */

static __nx_always_inline_function
bool esp32s3_atomic_cmpxchg(volatile void *ptr, uint32_t *expect,
                            uint32_t desired)
{
  volatile uint32_t *p = (volatile uint32_t *)ptr;
  uint32_t old;

  if (ESP32S3_ATOMIC_IS_EXTRAM(p))
    {
      return xtensa_atomic_locked_cmpxchg(p, expect, desired);
    }

  ESP32S3_ATOMIC_MEMW();
  old = xtensa_atomic_cas(p, *expect, desired);
  ESP32S3_ATOMIC_MEMW();

  if (old == *expect)
    {
      return true;
    }

  *expect = old;
  return false;
}

ARCH_ATOMIC_DEFINE(atomic, int32_t, 4)

#endif /* __ARCH_XTENSA_INCLUDE_ESP32S3_ATOMIC_H */
