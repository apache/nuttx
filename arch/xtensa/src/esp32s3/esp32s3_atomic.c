/****************************************************************************
 * arch/xtensa/src/esp32s3/esp32s3_atomic.c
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

#include "xtensa_attr.h"
#include "hardware/esp32s3_soc.h"

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* Spinlock residing in internal DRAM (.bss), where hardware s32c1i is
 * supported.  Used to serialize atomic operations targeting external
 * PSRAM (SOC_EXTRAM_DATA_LOW..SOC_EXTRAM_DATA_HIGH), where the ESP32-S3
 * bus/cache does not support s32c1i atomicity.
 */

#ifdef CONFIG_SMP
static volatile uint32_t g_spiram_atomic_lock;
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static inline bool IRAM_ATTR esp32s3_atomic_is_extram(const void *ptr)
{
  uintptr_t addr = (uintptr_t)ptr;

  return (addr >= SOC_EXTRAM_DATA_LOW && addr < SOC_EXTRAM_DATA_HIGH);
}

static inline uint32_t IRAM_ATTR esp32s3_cas32(volatile uint32_t *ptr,
                                               uint32_t expected,
                                               uint32_t desired)
{
  uint32_t result = desired;

  __asm__ __volatile__
    (
      "wsr %2, scompare1\n"
      "rsync\n"
      "s32c1i %0, %1, 0\n"
      : "+r"(result)
      : "r"(ptr), "r"(expected)
      : "memory"
    );

  return result;
}

/* The operations below are plain loads and stores on PSRAM, made atomic
 * by this lock, not by s32c1i on the target word.  Interrupts must be
 * off: without SMP they are the whole lock, and with SMP an interrupt
 * handler that runs an atomic operation on PSRAM on this CPU would spin
 * forever on g_spiram_atomic_lock held by the code it interrupted.
 */

static inline irqstate_t IRAM_ATTR esp32s3_atomic_lock(void)
{
  irqstate_t flags = up_irq_save();

#ifdef CONFIG_SMP
  while (esp32s3_cas32(&g_spiram_atomic_lock, 0, 1) != 0)
    {
    }

  __asm__ __volatile__("memw" : : : "memory");
#endif

  return flags;
}

static inline void IRAM_ATTR esp32s3_atomic_unlock(irqstate_t flags)
{
#ifdef CONFIG_SMP
  __asm__ __volatile__("memw" : : : "memory");
  g_spiram_atomic_lock = 0;
#endif

  up_irq_restore(flags);
}

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define DEFINE_LOCKED_LOAD(n, type)                                          \
  IRAM_ATTR type __atomic_load_##n(const volatile void *ptr, int memorder)   \
  {                                                                          \
    irqstate_t flags;                                                        \
    type ret;                                                                \
                                                                             \
    (void)memorder;                                                          \
    flags = esp32s3_atomic_lock();                                           \
    ret = *(const volatile type *)ptr;                                       \
    esp32s3_atomic_unlock(flags);                                            \
    return ret;                                                              \
  }

#define DEFINE_LOCKED_STORE(n, type)                                         \
  IRAM_ATTR void __atomic_store_##n(volatile void *ptr, type val,            \
                                    int memorder)                            \
  {                                                                          \
    irqstate_t flags;                                                        \
                                                                             \
    (void)memorder;                                                          \
    flags = esp32s3_atomic_lock();                                           \
    *(volatile type *)ptr = val;                                             \
    esp32s3_atomic_unlock(flags);                                            \
  }

#define DEFINE_LOCKED_EXCHANGE(n, type)                                      \
  IRAM_ATTR type __atomic_exchange_##n(volatile void *ptr, type val,         \
                                       int memorder)                         \
  {                                                                          \
    irqstate_t flags;                                                        \
    type ret;                                                                \
                                                                             \
    (void)memorder;                                                          \
    flags = esp32s3_atomic_lock();                                           \
    ret = *(volatile type *)ptr;                                             \
    if (ret != val)                                                          \
      {                                                                      \
        *(volatile type *)ptr = val;                                         \
      }                                                                      \
                                                                             \
    esp32s3_atomic_unlock(flags);                                            \
    return ret;                                                              \
  }

#define DEFINE_LOCKED_CMPXCHG(n, type)                                       \
  IRAM_ATTR bool __atomic_compare_exchange_##n(volatile void *ptr,           \
                                               void *expected,               \
                                               type desired, bool weak,      \
                                               int success, int failure)     \
  {                                                                          \
    irqstate_t flags;                                                        \
    type cur;                                                                \
    type exp;                                                                \
    bool ok = false;                                                         \
                                                                             \
    (void)weak;                                                              \
    (void)success;                                                           \
    (void)failure;                                                           \
    exp = *(type *)expected;                                                 \
    flags = esp32s3_atomic_lock();                                           \
    cur = *(volatile type *)ptr;                                             \
    if (cur == exp)                                                          \
      {                                                                      \
        *(volatile type *)ptr = desired;                                     \
        ok = true;                                                           \
      }                                                                      \
    else                                                                     \
      {                                                                      \
        *(type *)expected = cur;                                             \
      }                                                                      \
                                                                             \
    esp32s3_atomic_unlock(flags);                                            \
    return ok;                                                               \
  }

#define ESP32S3_OP_ADD(a, b) ((a) + (b))
#define ESP32S3_OP_SUB(a, b) ((a) - (b))
#define ESP32S3_OP_AND(a, b) ((a) & (b))
#define ESP32S3_OP_OR(a, b)  ((a) | (b))
#define ESP32S3_OP_XOR(a, b) ((a) ^ (b))

#define DEFINE_LOCKED_FETCH_OP(n, type, name, op)                            \
  IRAM_ATTR type __atomic_fetch_##name##_##n(volatile void *ptr, type val,   \
                                             int memorder)                   \
  {                                                                          \
    irqstate_t flags;                                                        \
    type ret;                                                                \
                                                                             \
    (void)memorder;                                                          \
    flags = esp32s3_atomic_lock();                                           \
    ret = *(volatile type *)ptr;                                             \
    *(volatile type *)ptr = (type)op(ret, val);                              \
    esp32s3_atomic_unlock(flags);                                            \
    return ret;                                                              \
  }                                                                          \
                                                                             \
  IRAM_ATTR type __sync_fetch_and_##name##_##n(volatile void *ptr,           \
                                               type val)                     \
  {                                                                          \
    return __atomic_fetch_##name##_##n(ptr, val, __ATOMIC_SEQ_CST);          \
  }                                                                          \
                                                                             \
  IRAM_ATTR type __sync_##name##_and_fetch_##n(volatile void *ptr,           \
                                               type val)                     \
  {                                                                          \
    type old = __atomic_fetch_##name##_##n(ptr, val, __ATOMIC_SEQ_CST);      \
    return (type)op(old, val);                                               \
  }

#define DEFINE_LOCKED_FETCH_NAND(n, type)                                    \
  IRAM_ATTR type __atomic_fetch_nand_##n(volatile void *ptr, type val,       \
                                         int memorder)                       \
  {                                                                          \
    irqstate_t flags;                                                        \
    type ret;                                                                \
                                                                             \
    (void)memorder;                                                          \
    flags = esp32s3_atomic_lock();                                           \
    ret = *(volatile type *)ptr;                                             \
    *(volatile type *)ptr = (type)(~(ret & val));                            \
    esp32s3_atomic_unlock(flags);                                            \
    return ret;                                                              \
  }                                                                          \
                                                                             \
  IRAM_ATTR type __sync_fetch_and_nand_##n(volatile void *ptr, type val)     \
  {                                                                          \
    return __atomic_fetch_nand_##n(ptr, val, __ATOMIC_SEQ_CST);              \
  }                                                                          \
                                                                             \
  IRAM_ATTR type __sync_nand_and_fetch_##n(volatile void *ptr, type val)     \
  {                                                                          \
    type old = __atomic_fetch_nand_##n(ptr, val, __ATOMIC_SEQ_CST);          \
                                                                             \
    return (type)(~(old & val));                                             \
  }

#define DEFINE_SYNC_CAS(n, type)                                             \
  IRAM_ATTR bool __sync_bool_compare_and_swap_##n(volatile void *ptr,        \
                                                  type expected, type desired) \
  {                                                                          \
    type exp = expected;                                                     \
                                                                             \
    return __atomic_compare_exchange_##n(ptr, &exp, desired, false,          \
                                         __ATOMIC_SEQ_CST,                   \
                                         __ATOMIC_SEQ_CST);                  \
  }                                                                          \
                                                                             \
  IRAM_ATTR type __sync_val_compare_and_swap_##n(volatile void *ptr,         \
                                                 type expected, type desired) \
  {                                                                          \
    type exp = expected;                                                     \
                                                                             \
    __atomic_compare_exchange_##n(ptr, &exp, desired, false,                 \
                                  __ATOMIC_SEQ_CST,                          \
                                  __ATOMIC_SEQ_CST);                         \
    return exp;                                                              \
  }                                                                          \
                                                                             \
  IRAM_ATTR type __sync_lock_test_and_set_##n(volatile void *ptr, type val)  \
  {                                                                          \
    return __atomic_exchange_##n(ptr, val, __ATOMIC_ACQUIRE);                \
  }                                                                          \
                                                                             \
  IRAM_ATTR void __sync_lock_release_##n(volatile void *ptr)                 \
  {                                                                          \
    __atomic_store_##n(ptr, 0, __ATOMIC_RELEASE);                            \
  }

#define DEFINE_FAST_FETCH_OP4(name, op)                                      \
  IRAM_ATTR uint32_t __atomic_fetch_##name##_4(volatile void *ptr,           \
                                               uint32_t val, int memorder)   \
  {                                                                          \
    (void)memorder;                                                          \
    if (!esp32s3_atomic_is_extram((const void *)ptr))                        \
      {                                                                      \
        volatile uint32_t *p = (volatile uint32_t *)ptr;                     \
        uint32_t cur;                                                        \
        uint32_t old;                                                        \
                                                                             \
        __asm__ __volatile__("memw" : : : "memory");                         \
        do                                                                   \
          {                                                                  \
            cur = *p;                                                        \
            old = esp32s3_cas32(p, cur, op(cur, val));                       \
          }                                                                  \
        while (old != cur);                                                  \
                                                                             \
        __asm__ __volatile__("memw" : : : "memory");                         \
        return old;                                                          \
      }                                                                      \
    else                                                                     \
      {                                                                      \
        irqstate_t flags = esp32s3_atomic_lock();                            \
        uint32_t ret = *(volatile uint32_t *)ptr;                            \
                                                                             \
        *(volatile uint32_t *)ptr = op(ret, val);                            \
        esp32s3_atomic_unlock(flags);                                        \
        return ret;                                                          \
      }                                                                      \
  }                                                                          \
                                                                             \
  IRAM_ATTR uint32_t __sync_fetch_and_##name##_4(volatile void *ptr,         \
                                                 uint32_t val)               \
  {                                                                          \
    return __atomic_fetch_##name##_4(ptr, val, __ATOMIC_SEQ_CST);            \
  }                                                                          \
                                                                             \
  IRAM_ATTR uint32_t __sync_##name##_and_fetch_4(volatile void *ptr,         \
                                                 uint32_t val)               \
  {                                                                          \
    uint32_t old = __atomic_fetch_##name##_4(ptr, val,                       \
                                             __ATOMIC_SEQ_CST);              \
    return op(old, val);                                                     \
  }

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/* 1-byte and 2-byte atomics */

DEFINE_LOCKED_LOAD(1, uint8_t)
DEFINE_LOCKED_STORE(1, uint8_t)
DEFINE_LOCKED_EXCHANGE(1, uint8_t)
DEFINE_LOCKED_CMPXCHG(1, uint8_t)
DEFINE_LOCKED_FETCH_OP(1, uint8_t, add, ESP32S3_OP_ADD)
DEFINE_LOCKED_FETCH_OP(1, uint8_t, sub, ESP32S3_OP_SUB)
DEFINE_LOCKED_FETCH_OP(1, uint8_t, and, ESP32S3_OP_AND)
DEFINE_LOCKED_FETCH_OP(1, uint8_t, or, ESP32S3_OP_OR)
DEFINE_LOCKED_FETCH_OP(1, uint8_t, xor, ESP32S3_OP_XOR)
DEFINE_LOCKED_FETCH_NAND(1, uint8_t)
DEFINE_SYNC_CAS(1, uint8_t)

DEFINE_LOCKED_LOAD(2, uint16_t)
DEFINE_LOCKED_STORE(2, uint16_t)
DEFINE_LOCKED_EXCHANGE(2, uint16_t)
DEFINE_LOCKED_CMPXCHG(2, uint16_t)
DEFINE_LOCKED_FETCH_OP(2, uint16_t, add, ESP32S3_OP_ADD)
DEFINE_LOCKED_FETCH_OP(2, uint16_t, sub, ESP32S3_OP_SUB)
DEFINE_LOCKED_FETCH_OP(2, uint16_t, and, ESP32S3_OP_AND)
DEFINE_LOCKED_FETCH_OP(2, uint16_t, or, ESP32S3_OP_OR)
DEFINE_LOCKED_FETCH_OP(2, uint16_t, xor, ESP32S3_OP_XOR)
DEFINE_LOCKED_FETCH_NAND(2, uint16_t)
DEFINE_SYNC_CAS(2, uint16_t)

/* 4-byte atomics: native s32c1i fast path for internal RAM,
 * internal-DRAM spinlock path for external PSRAM.
 */

IRAM_ATTR uint32_t __atomic_load_4(const volatile void *ptr,
                                   int memorder)
{
  (void)memorder;
  if (!esp32s3_atomic_is_extram((const void *)ptr))
    {
      uint32_t ret;

      __asm__ __volatile__("memw" : : : "memory");
      ret = *(const volatile uint32_t *)ptr;
      __asm__ __volatile__("memw" : : : "memory");
      return ret;
    }
  else
    {
      irqstate_t flags = esp32s3_atomic_lock();
      uint32_t ret = *(const volatile uint32_t *)ptr;

      esp32s3_atomic_unlock(flags);
      return ret;
    }
}

IRAM_ATTR void __atomic_store_4(volatile void *ptr, uint32_t val,
                                int memorder)
{
  (void)memorder;
  if (!esp32s3_atomic_is_extram((const void *)ptr))
    {
      __asm__ __volatile__("memw" : : : "memory");
      *(volatile uint32_t *)ptr = val;
      __asm__ __volatile__("memw" : : : "memory");
    }
  else
    {
      irqstate_t flags = esp32s3_atomic_lock();

      *(volatile uint32_t *)ptr = val;
      esp32s3_atomic_unlock(flags);
    }
}

IRAM_ATTR uint32_t __atomic_exchange_4(volatile void *ptr, uint32_t val,
                                       int memorder)
{
  (void)memorder;
  if (!esp32s3_atomic_is_extram((const void *)ptr))
    {
      volatile uint32_t *p = (volatile uint32_t *)ptr;
      uint32_t cur;
      uint32_t old;

      __asm__ __volatile__("memw" : : : "memory");
      do
        {
          cur = *p;
          old = esp32s3_cas32(p, cur, val);
        }
      while (old != cur);

      __asm__ __volatile__("memw" : : : "memory");
      return old;
    }
  else
    {
      irqstate_t flags = esp32s3_atomic_lock();
      uint32_t ret = *(volatile uint32_t *)ptr;

      /* Skip redundant store when ret == val so a spinning atomic_xchg(1)
       * cannot clobber a concurrent plain atomic_store(0) emitted by GCC.
       */

      if (ret != val)
        {
          *(volatile uint32_t *)ptr = val;
        }

      esp32s3_atomic_unlock(flags);
      return ret;
    }
}

IRAM_ATTR bool __atomic_compare_exchange_4(volatile void *ptr,
                                           void *expected,
                                 uint32_t desired, bool weak,
                                 int success, int failure)
{
  uint32_t exp = *(uint32_t *)expected;

  (void)weak;
  (void)success;
  (void)failure;

  if (!esp32s3_atomic_is_extram((const void *)ptr))
    {
      uint32_t old;

      __asm__ __volatile__("memw" : : : "memory");
      old = esp32s3_cas32((volatile uint32_t *)ptr, exp, desired);
      __asm__ __volatile__("memw" : : : "memory");
      if (old == exp)
        {
          return true;
        }

      *(uint32_t *)expected = old;
      return false;
    }
  else
    {
      irqstate_t flags = esp32s3_atomic_lock();
      uint32_t cur = *(volatile uint32_t *)ptr;
      bool ok = false;

      if (cur == exp)
        {
          *(volatile uint32_t *)ptr = desired;
          ok = true;
        }
      else
        {
          *(uint32_t *)expected = cur;
        }

      esp32s3_atomic_unlock(flags);
      return ok;
    }
}

DEFINE_FAST_FETCH_OP4(add, ESP32S3_OP_ADD)
DEFINE_FAST_FETCH_OP4(sub, ESP32S3_OP_SUB)
DEFINE_FAST_FETCH_OP4(and, ESP32S3_OP_AND)
DEFINE_FAST_FETCH_OP4(or, ESP32S3_OP_OR)
DEFINE_FAST_FETCH_OP4(xor, ESP32S3_OP_XOR)

IRAM_ATTR uint32_t __atomic_fetch_nand_4(volatile void *ptr, uint32_t val,
                               int memorder)
{
  (void)memorder;
  if (!esp32s3_atomic_is_extram((const void *)ptr))
    {
      volatile uint32_t *p = (volatile uint32_t *)ptr;
      uint32_t cur;
      uint32_t old;

      __asm__ __volatile__("memw" : : : "memory");
      do
        {
          cur = *p;
          old = esp32s3_cas32(p, cur, ~(cur & val));
        }
      while (old != cur);

      __asm__ __volatile__("memw" : : : "memory");
      return old;
    }
  else
    {
      irqstate_t flags = esp32s3_atomic_lock();
      uint32_t ret = *(volatile uint32_t *)ptr;

      *(volatile uint32_t *)ptr = ~(ret & val);
      esp32s3_atomic_unlock(flags);
      return ret;
    }
}

IRAM_ATTR uint32_t __sync_fetch_and_nand_4(volatile void *ptr, uint32_t val)
{
  return __atomic_fetch_nand_4(ptr, val, __ATOMIC_SEQ_CST);
}

IRAM_ATTR uint32_t __sync_nand_and_fetch_4(volatile void *ptr, uint32_t val)
{
  uint32_t old = __atomic_fetch_nand_4(ptr, val, __ATOMIC_SEQ_CST);

  return ~(old & val);
}

DEFINE_SYNC_CAS(4, uint32_t)
