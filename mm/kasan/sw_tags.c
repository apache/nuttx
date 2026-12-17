/****************************************************************************
 * mm/kasan/sw_tags.c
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
#include <stdlib.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define KASAN_TAG_SHIFT 56

#define KASAN_SHADOW_SCALE (sizeof(uintptr_t))

#define KASAN_SHADOW_SIZE(size) \
  ((size) + KASAN_SHADOW_SCALE - 1) / KASAN_SHADOW_SCALE
#define KASAN_REGION_SIZE(size) \
  (sizeof(struct kasan_region_s) + KASAN_SHADOW_SIZE(size))

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct kasan_region_s
{
  uintptr_t begin;
  uintptr_t end;
  uint8_t   shadow[1];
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

static inline uint8_t kasan_random_tag(void)
{
  /* Use a simple LCG that does not depend on TLS (rand() requires
   * per-task seed via tl_task which is NULL during early boot).
   */

  static unsigned long seed = 1;

  seed = seed * 1103515245 + 12345;
  return 1 + (seed >> 16) % ((1 << (64 - KASAN_TAG_SHIFT)) - 2);
}

static inline_function FAR uint8_t *
kasan_mem_to_shadow(uintptr_t addr, size_t size)
{
  size_t count = atomic_read(&g_region_count);
  int i;

  addr = (uintptr_t)kasan_clear_tag((FAR const void *)addr);

  for (i = 0; i < count; i++)
    {
      FAR struct kasan_region_s *r = g_region[i];

      if (r && addr >= r->begin && addr < r->end)
        {
          DEBUGASSERT(addr + size <= r->end);
          addr -= r->begin;
          return &r->shadow[addr / KASAN_SHADOW_SCALE];
        }
    }

  return NULL;
}

static inline_function bool
kasan_is_poisoned(uintptr_t addr, size_t size)
{
  FAR uint8_t *p;
  uint8_t tag;

  tag = kasan_get_tag((FAR const void *)addr);

#ifdef CONFIG_MM_KASAN_SKIP_ZERO_TAGS
  if (tag == 0)
    {
      return false;
    }
#endif

  p = kasan_mem_to_shadow(addr, size);
  if (p == NULL)
    {
      return kasan_global_is_poisoned(addr, size);
    }

  size = KASAN_SHADOW_SIZE(size);
  while (size--)
    {
      if (p[size] != tag)
        {
          return true;
        }
    }

  return false;
}

static void kasan_set_poison(uintptr_t addr,
                             size_t size, uint8_t value)
{
  irqstate_t flags;
  FAR uint8_t *p;

  p = kasan_mem_to_shadow(addr, size);
  if (p == NULL)
    {
      return;
    }

  size = KASAN_SHADOW_SIZE(size);
  flags = spin_lock_irqsave(&g_lock);

  while (size--)
    {
      p[size] = value;
    }

  spin_unlock_irqrestore(&g_lock, flags);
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

FAR void *kasan_set_tag(FAR const void *addr, uint8_t tag)
{
  return (FAR void *)((uint64_t)kasan_clear_tag(addr) |
                      (((uint64_t)tag) << KASAN_TAG_SHIFT));
}

void kasan_poison(FAR const void *addr, size_t size)
{
  kasan_set_poison((uintptr_t)addr, size, 0xff);
}

FAR void *kasan_clear_tag(FAR const void *addr)
{
  return (FAR void *)
         (((uint64_t)addr) & ~((uint64_t)0xff << KASAN_TAG_SHIFT));
}

uint8_t kasan_get_tag(FAR const void *addr)
{
  return (uint8_t)((uint64_t)addr >> KASAN_TAG_SHIFT);
}

bool kasan_bypass(bool state)
{
  return false;
}

FAR void *kasan_unpoison(FAR const void *addr, size_t size)
{
  uint8_t tag = kasan_random_tag();

  kasan_set_poison((uintptr_t)addr, size, tag);
  return kasan_set_tag(addr, tag);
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

  flags = spin_lock_irqsave(&g_lock);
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

  spin_unlock_irqrestore(&g_lock, flags);

  kasan_start();
  kasan_poison(addr, *size);
  *size -= KASAN_REGION_SIZE(*size);
}

void kasan_unregister(FAR void *addr)
{
  irqstate_t flags;
  size_t i;

  flags = spin_lock_irqsave(&g_lock);
  for (i = 0; i < g_region_count; i++)
    {
      if (g_region[i] && g_region[i]->begin == (uintptr_t)addr)
        {
          size_t size = g_region[i]->end - g_region[i]->begin;

          g_region[i] = NULL;
          spin_unlock_irqrestore(&g_lock, flags);
          kasan_unpoison(addr, size);
          return;
        }
    }

  spin_unlock_irqrestore(&g_lock, flags);
}
