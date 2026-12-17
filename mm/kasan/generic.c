/****************************************************************************
 * mm/kasan/generic.c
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

#include <nuttx/nuttx.h>
#include <nuttx/mm/kasan.h>
#include <nuttx/compiler.h>
#include <nuttx/spinlock.h>

#include <assert.h>
#include <stdint.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define KASAN_BYTES_PER_WORD (sizeof(uintptr_t))
#define KASAN_BITS_PER_WORD  (KASAN_BYTES_PER_WORD * 8)

#define KASAN_FIRST_WORD_MASK(start) \
  (UINTPTR_MAX << ((start) & (KASAN_BITS_PER_WORD - 1)))
#define KASAN_LAST_WORD_MASK(end) \
  (UINTPTR_MAX >> (-(end) & (KASAN_BITS_PER_WORD - 1)))

#define KASAN_SHADOW_SCALE (sizeof(uintptr_t))

#define KASAN_SHADOW_SIZE(size) \
  (KASAN_BYTES_PER_WORD * ((size) / KASAN_SHADOW_SCALE / KASAN_BITS_PER_WORD))
#define KASAN_REGION_SIZE(size) \
  (sizeof(struct kasan_region_s) + KASAN_SHADOW_SIZE(size))

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct kasan_region_s
{
  uintptr_t begin;
  uintptr_t end;
  uintptr_t shadow[1];
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

static FAR struct kasan_region_s *g_region[CONFIG_MM_KASAN_REGIONS];
static atomic_t g_region_count;
static spinlock_t g_lock;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static inline_function FAR uintptr_t *
kasan_mem_to_shadow(uintptr_t addr, size_t size,
                    FAR unsigned int *bit)
{
  size_t count = atomic_read(&g_region_count);
  size_t i;

  for (i = 0; i < count; i++)
    {
      FAR struct kasan_region_s *r = g_region[i];

      if (r && addr >= r->begin && addr < r->end)
        {
          DEBUGASSERT(addr + size <= r->end);
          addr -= r->begin;
          addr /= KASAN_SHADOW_SCALE;
          *bit  = addr % KASAN_BITS_PER_WORD;
          return &r->shadow[addr / KASAN_BITS_PER_WORD];
        }
    }

  return NULL;
}

static inline_function bool
kasan_is_poisoned(uintptr_t addr, size_t size)
{
  FAR uintptr_t *p;
  unsigned int bit;
  unsigned int nbit;
  uintptr_t mask;

  p = kasan_mem_to_shadow(addr, size, &bit);
  if (p == NULL)
    {
      return kasan_global_is_poisoned(addr, size);
    }

  if (size <= KASAN_SHADOW_SCALE)
    {
      return ((*p >> bit) & 1);
    }

  nbit = KASAN_BITS_PER_WORD - bit % KASAN_BITS_PER_WORD;
  mask = KASAN_FIRST_WORD_MASK(bit);
  size = ALIGN_UP(size, KASAN_SHADOW_SCALE);
  size /= KASAN_SHADOW_SCALE;

  while (size >= nbit)
    {
      if ((*p++ & mask) != 0)
        {
          return true;
        }

      bit  += nbit;
      size -= nbit;

      nbit = KASAN_BITS_PER_WORD;
      mask = UINTPTR_MAX;
    }

  if (size)
    {
      mask &= KASAN_LAST_WORD_MASK(bit + size);
      if ((*p & mask) != 0)
        {
          return true;
        }
    }

  return false;
}

static void kasan_set_poison(uintptr_t addr, size_t size,
                             bool poisoned)
{
  FAR uintptr_t *p;
  irqstate_t flags;
  unsigned int bit;
  unsigned int nbit;
  uintptr_t mask;

  p = kasan_mem_to_shadow(addr, size, &bit);
  if (p == NULL)
    {
      return;
    }

  nbit = KASAN_BITS_PER_WORD - bit % KASAN_BITS_PER_WORD;
  mask = KASAN_FIRST_WORD_MASK(bit);
  size /= KASAN_SHADOW_SCALE;

  flags = spin_lock_irqsave_notrace(&g_lock);
  while (size >= nbit)
    {
      if (poisoned)
        {
          *p++ |= mask;
        }
      else
        {
          *p++ &= ~mask;
        }

      bit  += nbit;
      size -= nbit;

      nbit = KASAN_BITS_PER_WORD;
      mask = UINTPTR_MAX;
    }

  if (size)
    {
      mask &= KASAN_LAST_WORD_MASK(bit + size);
      if (poisoned)
        {
          *p |= mask;
        }
      else
        {
          *p &= ~mask;
        }
    }

  spin_unlock_irqrestore_notrace(&g_lock, flags);
}

static void kasan_show_shadow_memory(FAR const void *addr, size_t size,
                                     size_t dumpsize)
{
  FAR const uint8_t *start;
  FAR const uint8_t *end;
  FAR const uint8_t *p;
  char buffer[256];

  dumpsize /= KASAN_SHADOW_SCALE;

  /* Clamp start to avoid underflow */

  if ((uintptr_t)addr > dumpsize * KASAN_SHADOW_SCALE)
    {
      start = (FAR const uint8_t *)
        (((uintptr_t)addr & ~(KASAN_SHADOW_SCALE - 1)) -
         dumpsize * KASAN_SHADOW_SCALE);
    }
  else
    {
      start = (FAR const uint8_t *)0;
    }

  end = (FAR const uint8_t *)
    (((uintptr_t)addr & ~(KASAN_SHADOW_SCALE - 1)) +
     dumpsize * KASAN_SHADOW_SCALE);

  _alert("Shadow bytes around the buggy address:\n");
  for (p = start; p < end; p += 16 * KASAN_SHADOW_SCALE)
    {
      int ret = sprintf(buffer, "  %p: ", p);
      int i;

      for (i = 0; i < 16; i++)
        {
          FAR const uint8_t *cur = p + i * KASAN_SHADOW_SCALE;
          bool poisoned = kasan_is_poisoned((uintptr_t)cur, 1);

          if (cur == (FAR const uint8_t *)
              ((uintptr_t)addr & ~(KASAN_SHADOW_SCALE - 1)))
            {
              ret += sprintf(buffer + ret,
                             "\b[\033[31m%02x\033[0m ",
                             poisoned ? 0xff : 0x00);
            }
          else if (cur == (FAR const uint8_t *)
                   ((uintptr_t)addr & ~(KASAN_SHADOW_SCALE - 1))
                   + ALIGN_UP(size, KASAN_SHADOW_SCALE) -
                   KASAN_SHADOW_SCALE)
            {
              ret += sprintf(buffer + ret,
                             "\033[31m%02x\033[0m]",
                             poisoned ? 0xff : 0x00);
            }
          else
            {
              ret += sprintf(buffer + ret, "%02x ",
                             poisoned ? 0xff : 0x00);
            }
        }

      _alert("%s\n", buffer);
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

uint8_t kasan_get_tag(FAR const void *addr)
{
  return 0;
}

FAR void *kasan_set_tag(FAR const void *addr, uint8_t tag)
{
  return (FAR void *)addr;
}

FAR void *kasan_clear_tag(FAR const void *addr)
{
  return (FAR void *)addr;
}

void kasan_poison(FAR const void *addr, size_t size)
{
  kasan_set_poison((uintptr_t)addr, size, true);
}

FAR void *kasan_unpoison(FAR const void *addr, size_t size)
{
  kasan_set_poison((uintptr_t)addr, size, false);
  return (FAR void *)addr;
}

bool kasan_bypass(bool state)
{
  return false;
}

void kasan_register(FAR void *addr, FAR size_t *size)
{
  FAR struct kasan_region_s *region;
  uintptr_t start = (uintptr_t)kasan_clear_tag(addr);
  uintptr_t end;
  irqstate_t flags;
  size_t count = atomic_read(&g_region_count);
  size_t i;
  size_t idx;

  /* The region keeps its metadata and shadow at its end, so a range that is
   * smaller than that metadata, or one whose end wraps the address space,
   * cannot be registered.
   */

  if (*size < KASAN_REGION_SIZE(*size) || *size > UINTPTR_MAX - start)
    {
      return;
    }

  end = start + *size;

  for (i = 0; i < count; i++)
    {
      if (g_region[i] &&
          start >= g_region[i]->begin &&
          end <= g_region[i]->end)
        {
          /* Covered by a registered region, reuse its shadow but the
           * range must still be poisoned.
           */

          kasan_start();
          kasan_poison(addr, *size);
          return;
        }
    }

  region = (FAR struct kasan_region_s *)
    ((FAR char *)start + *size - KASAN_REGION_SIZE(*size));

  region->begin = start;
  region->end   = region->begin + *size;

  flags = spin_lock_irqsave_notrace(&g_lock);
  idx = atomic_read(&g_region_count);

  for (i = 0; i < idx; i++)
    {
      if (g_region[i] == NULL)
        {
          g_region[i] = region;
          break;
        }
    }

  if (i == idx)
    {
      DEBUGASSERT(idx < CONFIG_MM_KASAN_REGIONS);
      g_region[idx] = region;
      atomic_add(&g_region_count, 1);
    }

  spin_unlock_irqrestore_notrace(&g_lock, flags);

  kasan_start();
  kasan_poison(addr, *size);
  *size -= KASAN_REGION_SIZE(*size);
}

void kasan_unregister(FAR void *addr)
{
  irqstate_t flags;
  size_t i;

  flags = spin_lock_irqsave_notrace(&g_lock);
  for (i = 0; i < g_region_count; i++)
    {
      if (g_region[i] && g_region[i]->begin == (uintptr_t)addr)
        {
          size_t size = g_region[i]->end - g_region[i]->begin;

          g_region[i] = NULL;
          spin_unlock_irqrestore_notrace(&g_lock, flags);
          kasan_unpoison(addr, size);
          return;
        }
    }

  spin_unlock_irqrestore_notrace(&g_lock, flags);
}
