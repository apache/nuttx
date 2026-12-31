/****************************************************************************
 * mm/mm_heap/mm_kfence.c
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

#include <assert.h>
#include <errno.h>
#include <malloc.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <syslog.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/mm/kfence.h>
#include <nuttx/mm/mm.h>
#include <nuttx/sched.h>

#include "mm_heap/mm.h"
#include "mm_heap/mm_kfence.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define MM_KFENCE_CANARY_SIZE       16
#define MM_KFENCE_CANARY_BYTE       0xa5
#define MM_KFENCE_HASH_BUCKETS      CONFIG_MM_KFENCE_HASH_BUCKETS
#define MM_KFENCE_QUARANTINE_MAX    CONFIG_MM_KFENCE_QUARANTINE_MAX
#define MM_KFENCE_FP_BYTES          128
#define MM_KFENCE_FP_SLOTS          CONFIG_MM_KFENCE_FP_SLOTS
#define MM_KFENCE_OBJECTS_MAX       64
#define MM_KFENCE_RPT_RING          512

#ifdef CONFIG_MM_KFENCE_LEAK
#  define KFENCE_GROUPS CONFIG_MM_KFENCE_LEAK_GROUPS_MAX
#  define KFENCE_THRESHOLD CONFIG_MM_KFENCE_LEAK_THRESHOLD
#else
#  define KFENCE_GROUPS 0
#  define KFENCE_THRESHOLD 0
#endif

#define MM_KFENCE_REPORT_NONE       0
#define MM_KFENCE_REPORT_OVERFLOW   MM_KFENCE_RPT_OVERFLOW
#define MM_KFENCE_REPORT_UAF        MM_KFENCE_RPT_UAF
#define MM_KFENCE_REPORT_DOUBLEFREE MM_KFENCE_RPT_DOUBLEFREE

#if (MM_KFENCE_HASH_BUCKETS & (MM_KFENCE_HASH_BUCKETS - 1)) != 0 || \
    MM_KFENCE_HASH_BUCKETS < 2 * MM_KFENCE_MAX_TRACK
#  error "Hash size must be a power of two and at least twice the table size"
#endif

#if MM_KFENCE_FP_SLOTS < 1 || MM_KFENCE_FP_SLOTS > 32 || \
    MM_KFENCE_FP_SLOTS > MM_KFENCE_QUARANTINE_MAX
#  error "Fingerprint slots must fit the quarantine and bitmap"
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct mm_kfence_fp_s
{
  uint32_t owner;
  uint32_t tail_hash;
  unsigned char shadow[MM_KFENCE_FP_BYTES];
};

struct mm_kfence_report_s
{
  FAR void *mem;
  size_t    size;
  size_t    offset;
  bool      region;    /* Tail hash mismatch, precise byte unknown */
  int       type;
  pid_t     alloc_pid;
  char      alloc_comm[MM_KFENCE_COMM_LEN];
  pid_t     free_pid;
  char      free_comm[MM_KFENCE_COMM_LEN];
  FAR void *alloc_bt[MM_KFENCE_BT_DEPTH];
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static void mm_kfence_rebuild(void);

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* The index contains USED, QUARANTINED and FREED records.  A MOVING
 * slot belongs to its resize context and cannot be recycled.  An EMPTY
 * slot is either on the free stack or has not yet been used.
 */

static struct mm_kfence_entry_s g_kfence_table[MM_KFENCE_MAX_TRACK];
static int32_t g_kfence_buckets[MM_KFENCE_HASH_BUCKETS];
static int32_t g_kfence_freed_head;
static int32_t g_kfence_freed_tail;
static int32_t g_kfence_quar_head;
static int32_t g_kfence_quar_tail;
static int32_t g_kfence_empty_head;
static int g_kfence_fresh;
static uint32_t g_kfence_rebuilt;
static uint32_t g_kfence_clock;
static int g_kfence_qcount;
static size_t g_kfence_qbytes;
static uint32_t g_kfence_realloc_inplace;
static uint32_t g_kfence_realloc_move;
static uint32_t g_kfence_realloc_fail;
static uint32_t g_kfence_realloc_untracked;
static uint32_t g_kfence_oom_drained;
static size_t g_kfence_oom_drained_bytes;
static uint32_t g_kfence_budget_evicted;
static uint32_t g_kfence_count_evicted;
static uint32_t g_kfence_bypass_large;
static uint32_t g_kfence_bypass_budget;
static bool g_kfence_draining;

/* Only quarantined entries hold fingerprints.  Both directions use
 * one-based indices.  The quarantine critical section protects the pool.
 */

static struct mm_kfence_fp_s g_kfence_fp_pool[MM_KFENCE_FP_SLOTS];
static uint32_t g_kfence_fp_busy;
static uint32_t g_kfence_fp_fallback;
static uint32_t g_kfence_fp_checked;
static uint32_t g_kfence_fp_canary_only;
static uint32_t g_kfence_fp_repairs;

/* Counters for mm_kfence_stats(): allocations ever tracked,
 * allocations that arrived while the table was full (only FREED
 * entries are recycled, so a table full of USED/QUARANTINED entries
 * leaves the newcomer untracked), and reports issued per class.
 */

static uint32_t g_kfence_total_tracked;
static uint32_t g_kfence_dropped;

static uint32_t g_kfence_sample_tick;
#ifdef CONFIG_TESTING_KFENCE
static int g_kfence_sample_override;
static uint32_t g_kfence_probe_counter;
#endif
#ifdef __GCC_HAVE_SYNC_COMPARE_AND_SWAP_8
static uint64_t g_kfence_offset_cache = UINT64_MAX;
#endif
static uint32_t g_kfence_sampled_out;

/* Index generation (seqlock) for the lock-free probe: every hash
 * chain mutation runs between mm_kfence_index_begin() and
 * mm_kfence_index_end() under the critical section, bumping the
 * generation to odd on entry and back to even on exit (nesting
 * via g_kfence_index_depth, only touched under the critical
 * section).  A probe that sees an even generation unchanged
 * across its chain walk knows the chain was stable, so a miss
 * is a true absence; anything else falls back to the lock.
 */

static uint32_t g_kfence_index_gen;
static int g_kfence_index_depth;
static uint32_t g_kfence_n_overflow;
static uint32_t g_kfence_n_uaf;
static uint32_t g_kfence_n_doublefree;

/* Keep classes separate from addresses to avoid per-entry padding. */

static uintptr_t g_kfence_rpt_mem[MM_KFENCE_RPT_RING];
static uint8_t g_kfence_rpt_type[MM_KFENCE_RPT_RING];
static unsigned int g_kfence_rpt_seq;
static struct mm_kfence_last_s g_kfence_last;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static inline int mm_kfence_interval(void)
{
#ifdef CONFIG_TESTING_KFENCE
  int n = __atomic_load_n(&g_kfence_sample_override, __ATOMIC_RELAXED);

  if (n != 0)
    {
      return n;
    }
#endif

  return CONFIG_MM_KFENCE_SAMPLE_N;
}

static inline unsigned int mm_kfence_bucket(FAR void *mem)
{
  uint32_t h = (uint32_t)((uintptr_t)mem >> 4) * 2654435761u;

  return (h >> 16) & (MM_KFENCE_HASH_BUCKETS - 1);
}

static inline bool mm_kfence_link_ok(int32_t v)
{
  return v >= 0 && v <= MM_KFENCE_MAX_TRACK;
}

/* Seqlock bracketing for index mutations.  Callers hold the
 * critical section, so mutators are serialized and the depth
 * counter needs no atomics; the generation itself is atomic
 * because lock-free probes read it.  ACQ_REL on both bumps so
 * the mutation cannot be reordered outside the odd window on
 * SMP; on the single-CPU sim these are plain increments.
 */

static void mm_kfence_index_begin(void)
{
  if (g_kfence_index_depth++ == 0)
    {
      __atomic_add_fetch(&g_kfence_index_gen, 1, __ATOMIC_ACQ_REL);
    }
}

static void mm_kfence_index_end(void)
{
  if (--g_kfence_index_depth == 0)
    {
      __atomic_add_fetch(&g_kfence_index_gen, 1, __ATOMIC_ACQ_REL);
    }
}

/* Lock-free probe: return true only if mem is definitely not in
 * the hash index (no entry, hence no stale entry to retire and
 * no tracked block to handle).  The walk is read-only, bounded
 * and range-checked like the locked lookup, but it never
 * rebuilds: a corrupt-looking chain, a possible hit, or a
 * generation change (concurrent mutation) all return false and
 * the caller takes the critical section for the authoritative
 * lookup.  Entry mem/hash_next are read with atomic loads; the
 * only writes to a linked entry's mem are same-address reuse
 * (same value), and mem changes to a different address happen
 * only while the entry is unlinked (recycle/retire), bracketed
 * by the generation bumps in hash_unlink/hash_link.  So a
 * stable-generation miss cannot have skipped a live entry:
 * the chain and the mem fields it walked did not change.
 */

static inline bool mm_kfence_probe_absent(FAR void *mem)
{
  uint32_t gen = __atomic_load_n(&g_kfence_index_gen,
                                 __ATOMIC_ACQUIRE);
  int32_t v;
  int steps = 0;

  if ((gen & 1u) != 0)
    {
      return false; /* Mutation in progress */
    }

  v = __atomic_load_n(&g_kfence_buckets[mm_kfence_bucket(mem)],
                      __ATOMIC_RELAXED);
  while (v != 0)
    {
      FAR struct mm_kfence_entry_s *e;

      if (!mm_kfence_link_ok(v) || ++steps > MM_KFENCE_MAX_TRACK)
        {
          return false; /* Corrupt-looking: let the lock sort it */
        }

      e = &g_kfence_table[v - 1];
      if ((FAR void *)__atomic_load_n((FAR uintptr_t *)&e->mem,
                                      __ATOMIC_RELAXED) == mem)
        {
          return false; /* Possible hit: authoritative check */
        }

      v = __atomic_load_n(&e->hash_next, __ATOMIC_RELAXED);
    }

  return __atomic_load_n(&g_kfence_index_gen,
                         __ATOMIC_ACQUIRE) == gen;
}

static int mm_kfence_lookup(FAR void *mem)
{
  int32_t v = g_kfence_buckets[mm_kfence_bucket(mem)];
  int steps = 0;

  while (v != 0)
    {
      if (!mm_kfence_link_ok(v) || ++steps > MM_KFENCE_MAX_TRACK)
        {
          /* Corrupt chain: rebuild from table states, retry once.
           * The rebuilt chain is well-formed by construction, so
           * the retry walk below cannot loop.
           */

          mm_kfence_rebuild();
          v = g_kfence_buckets[mm_kfence_bucket(mem)];
          while (v != 0)
            {
              if (g_kfence_table[v - 1].mem == mem)
                {
                  return (int)(v - 1);
                }

              v = g_kfence_table[v - 1].hash_next;
            }

          return -1;
        }

      if (g_kfence_table[v - 1].mem == mem)
        {
          return (int)(v - 1);
        }

      v = g_kfence_table[v - 1].hash_next;
    }

  return -1;
}

static void mm_kfence_hash_link(int idx)
{
  unsigned int b = mm_kfence_bucket(g_kfence_table[idx].mem);

  mm_kfence_index_begin();
  g_kfence_table[idx].hash_next = g_kfence_buckets[b];
  g_kfence_buckets[b] = (int32_t)(idx + 1);
  mm_kfence_index_end();
}

static void mm_kfence_hash_unlink(int idx)
{
  unsigned int b = mm_kfence_bucket(g_kfence_table[idx].mem);
  int32_t *p = &g_kfence_buckets[b];
  int steps = 0;

  mm_kfence_index_begin();

  while (*p != 0)
    {
      if (!mm_kfence_link_ok(*p) || ++steps > MM_KFENCE_MAX_TRACK)
        {
          /* Rebuild, then retry: caller expects the entry unlinked
           * (recycle/retire overwrite mem/state right after).
           */

          mm_kfence_rebuild();
          b = mm_kfence_bucket(g_kfence_table[idx].mem);
          p = &g_kfence_buckets[b];
          steps = 0;
          continue;
        }

      if (*p == (int32_t)(idx + 1))
        {
          *p = g_kfence_table[idx].hash_next;
          g_kfence_table[idx].hash_next = 0;
          mm_kfence_index_end();
          return;
        }

      p = &g_kfence_table[*p - 1].hash_next;
    }

  g_kfence_table[idx].hash_next = 0;
  mm_kfence_index_end();
}

static void mm_kfence_list_push_tail(FAR int32_t *head,
                                     FAR int32_t *tail, int idx)
{
  /* Dedupe guard: an entry already linked (or already head/tail)
   * must never be pushed again -- that is how list cycles start.
   * Callers transition state before pushing, so on inconsistency
   * the safest recovery is to rebuild from states and let the
   * rebuild place this entry; the push then becomes a no-op
   * because the entry is already linked.
   */

  if (g_kfence_table[idx].list_next != 0 ||
      g_kfence_table[idx].list_prev != 0 ||
      *head == (int32_t)(idx + 1) || *tail == (int32_t)(idx + 1) ||
      !mm_kfence_link_ok(*head) || !mm_kfence_link_ok(*tail))
    {
      mm_kfence_rebuild();
      return;
    }

  g_kfence_table[idx].list_next = 0;
  g_kfence_table[idx].list_prev = *tail;
  if (*tail != 0)
    {
      g_kfence_table[*tail - 1].list_next = (int32_t)(idx + 1);
    }
  else
    {
      *head = (int32_t)(idx + 1);
    }

  *tail = (int32_t)(idx + 1);
}

static void mm_kfence_list_unlink(FAR int32_t *head,
                                  FAR int32_t *tail, int idx)
{
  int32_t prev = g_kfence_table[idx].list_prev;
  int32_t next = g_kfence_table[idx].list_next;

  /* Consistency guard: neighbour back-pointers must agree, and
   * head/tail must match the ends.  On any mismatch rebuild from
   * states (the entry's state has not been changed by the caller
   * yet at unlink time in track/retire/eviction paths, except
   * eviction where state is still QUARANTINED -- rebuild keeps it
   * on the quarantine list and the caller re-picks the head).
   */

  if (!mm_kfence_link_ok(prev) || !mm_kfence_link_ok(next) ||
      !mm_kfence_link_ok(*head) || !mm_kfence_link_ok(*tail) ||
      (prev != 0 &&
       g_kfence_table[prev - 1].list_next != (int32_t)(idx + 1)) ||
      (next != 0 &&
       g_kfence_table[next - 1].list_prev != (int32_t)(idx + 1)) ||
      (prev == 0 && *head != (int32_t)(idx + 1)) ||
      (next == 0 && *tail != (int32_t)(idx + 1)))
    {
      /* Rebuild, then retry the unlink on the rebuilt list:
       * callers (track reuse / retire / eviction) proceed on the
       * assumption the entry is off the list.
       */

      mm_kfence_rebuild();
      prev = g_kfence_table[idx].list_prev;
      next = g_kfence_table[idx].list_next;
      if ((prev == 0 && *head != (int32_t)(idx + 1)) ||
          (next == 0 && *tail != (int32_t)(idx + 1)))
        {
          /* Entry not on this list after rebuild (state/list
           * mismatch): nothing to unlink.
           */

          g_kfence_table[idx].list_next = 0;
          g_kfence_table[idx].list_prev = 0;
          return;
        }
    }

  if (prev != 0)
    {
      g_kfence_table[prev - 1].list_next = next;
    }
  else
    {
      *head = next;
    }

  if (next != 0)
    {
      g_kfence_table[next - 1].list_prev = prev;
    }
  else
    {
      *tail = prev;
    }

  g_kfence_table[idx].list_next = 0;
  g_kfence_table[idx].list_prev = 0;
}

static FAR struct mm_kfence_fp_s *mm_kfence_fp_owned(int idx)
{
  uint32_t id = g_kfence_table[idx].fp_slot;

  if (id == 0 || id > MM_KFENCE_FP_SLOTS ||
      g_kfence_fp_pool[id - 1].owner != (uint32_t)(idx + 1))
    {
      return NULL;
    }

  return &g_kfence_fp_pool[id - 1];
}

/* Preserve the original snapshots across a rebuild.  Only reciprocal
 * links remain valid.
 */

static void mm_kfence_fp_rebuild(void)
{
  uint32_t busy = 0;
  int i;

  for (i = 0; i < MM_KFENCE_FP_SLOTS; i++)
    {
      uint32_t owner = g_kfence_fp_pool[i].owner;

      if (owner != 0 && owner <= MM_KFENCE_MAX_TRACK &&
          g_kfence_table[owner - 1].state ==
            MM_KFENCE_STATE_QUARANTINED &&
          g_kfence_table[owner - 1].fp_slot == (uint32_t)(i + 1))
        {
          busy |= UINT32_C(1) << i;
        }
      else if (owner != 0)
        {
          g_kfence_fp_pool[i].owner = 0;
          g_kfence_fp_repairs++;
        }
    }

  g_kfence_fp_busy = busy;
}

/* Rebuild hash index + state lists from table states (source of
 * truth).  Called with the critical section held when a guard
 * detects inconsistency; also safe to call any time under CS.
 * FREED/QUARANTINE lists are rebuilt oldest-first by age so
 * eviction/recycle order is preserved.  O(table^2) worst case
 * from the age selection, only on the recovery path.
 */

static void mm_kfence_rebuild(void)
{
  int i;
  int pass;

  mm_kfence_index_begin();
  g_kfence_rebuilt++;
  memset(g_kfence_buckets, 0, sizeof(g_kfence_buckets));
  g_kfence_freed_head = 0;
  g_kfence_freed_tail = 0;
  g_kfence_quar_head  = 0;
  g_kfence_quar_tail  = 0;
  g_kfence_empty_head = 0;
  g_kfence_qcount     = 0;
  g_kfence_qbytes     = 0;
  g_kfence_fresh      = MM_KFENCE_MAX_TRACK;

  for (i = 0; i < MM_KFENCE_MAX_TRACK; i++)
    {
      if (g_kfence_table[i].fp_slot != 0 &&
          (g_kfence_table[i].state != MM_KFENCE_STATE_QUARANTINED ||
           g_kfence_table[i].mem == NULL || mm_kfence_fp_owned(i) == NULL))
        {
          g_kfence_table[i].fp_slot = 0;
          g_kfence_fp_repairs++;
        }

      g_kfence_table[i].hash_next = 0;
      g_kfence_table[i].list_next = 0;
      g_kfence_table[i].list_prev = 0;
      if (g_kfence_table[i].state == MM_KFENCE_STATE_EMPTY ||
          g_kfence_table[i].mem == NULL)
        {
          g_kfence_table[i].state = MM_KFENCE_STATE_EMPTY;
          g_kfence_table[i].mem   = NULL;
          g_kfence_table[i].heap  = NULL;
          g_kfence_table[i].list_next = g_kfence_empty_head;
          g_kfence_empty_head = (int32_t)(i + 1);
        }
      else if (g_kfence_table[i].state == MM_KFENCE_STATE_MOVING)
        {
          /* The slot is owned by an in-flight realloc and
           * deliberately unlinked; relinking here would publish
           * the old address again and double-link at commit.
           */
        }
      else
        {
          mm_kfence_hash_link(i);
        }
    }

  mm_kfence_fp_rebuild();

  for (pass = 0; pass < 2; pass++)
    {
      int want = pass == 0 ? MM_KFENCE_STATE_FREED
                           : MM_KFENCE_STATE_QUARANTINED;
      uint32_t last_age = 0;
      int placed = 0;
      int total = 0;

      for (i = 0; i < MM_KFENCE_MAX_TRACK; i++)
        {
          if (g_kfence_table[i].state == want)
            {
              total++;
            }
        }

      while (placed < total)
        {
          int best = -1;

          for (i = 0; i < MM_KFENCE_MAX_TRACK; i++)
            {
              if (g_kfence_table[i].state == want &&
                  g_kfence_table[i].age >= last_age &&
                  g_kfence_table[i].list_next == 0 &&
                  g_kfence_table[i].list_prev == 0 &&
                  (pass == 0 ? g_kfence_freed_tail
                             : g_kfence_quar_tail) != (int32_t)(i + 1) &&
                  (best < 0 ||
                   g_kfence_table[i].age < g_kfence_table[best].age))
                {
                  best = i;
                }
            }

          if (best < 0)
            {
              break;
            }

          last_age = g_kfence_table[best].age;
          if (pass == 0)
            {
              /* Raw append: guards would recurse into rebuild. */

              g_kfence_table[best].list_prev = g_kfence_freed_tail;
              if (g_kfence_freed_tail != 0)
                {
                  g_kfence_table[g_kfence_freed_tail - 1].list_next =
                    (int32_t)(best + 1);
                }
              else
                {
                  g_kfence_freed_head = (int32_t)(best + 1);
                }

              g_kfence_freed_tail = (int32_t)(best + 1);
            }
          else
            {
              g_kfence_table[best].list_prev = g_kfence_quar_tail;
              if (g_kfence_quar_tail != 0)
                {
                  g_kfence_table[g_kfence_quar_tail - 1].list_next =
                    (int32_t)(best + 1);
                }
              else
                {
                  g_kfence_quar_head = (int32_t)(best + 1);
                }

              g_kfence_quar_tail = (int32_t)(best + 1);
              g_kfence_qcount++;
              g_kfence_qbytes += g_kfence_table[best].reqsize;
            }

          placed++;
        }
    }

  mm_kfence_index_end();
}

static int mm_kfence_list_pop_head(FAR int32_t *head,
                                   FAR int32_t *tail)
{
  int idx;

  if (!mm_kfence_link_ok(*head) || !mm_kfence_link_ok(*tail))
    {
      mm_kfence_rebuild();
    }

  if (*head == 0)
    {
      return -1;
    }

  idx = (int)(*head - 1);
  mm_kfence_list_unlink(head, tail, idx);
  return idx;
}

/* Unlinking may rebuild the list.  Decrement its count afterwards.
 */

static void mm_kfence_unquarantine(int idx)
{
  size_t size = g_kfence_table[idx].reqsize;

  mm_kfence_list_unlink(&g_kfence_quar_head,
                        &g_kfence_quar_tail, idx);

  /* Unlink can rebuild both totals, so subtract only afterwards. */

  if (g_kfence_qcount > 0)
    {
      g_kfence_qcount--;
    }

  g_kfence_qbytes = g_kfence_qbytes >= size ? g_kfence_qbytes - size : 0;

  if (g_kfence_table[idx].fp_slot != 0)
    {
      FAR struct mm_kfence_fp_s *fp = mm_kfence_fp_owned(idx);

      if (fp != NULL)
        {
          uint32_t pos = g_kfence_table[idx].fp_slot - 1;

          fp->owner = 0;
          g_kfence_fp_busy &= ~(UINT32_C(1) << pos);
          g_kfence_table[idx].fp_slot = 0;
        }
      else
        {
          /* Drop the stale link and reclaim only orphaned slots.
           */

          g_kfence_table[idx].fp_slot = 0;
          g_kfence_fp_repairs++;
          mm_kfence_fp_rebuild();
        }
    }
}

static void mm_kfence_set_freed(int idx)
{
  if (g_kfence_table[idx].state == MM_KFENCE_STATE_FREED)
    {
      return; /* Already FREED and on the list: never push twice */
    }

  if (g_kfence_table[idx].state == MM_KFENCE_STATE_QUARANTINED)
    {
      mm_kfence_unquarantine(idx);
    }

  g_kfence_table[idx].state = MM_KFENCE_STATE_FREED;
  g_kfence_table[idx].age   = ++g_kfence_clock;
  mm_kfence_list_push_tail(&g_kfence_freed_head,
                           &g_kfence_freed_tail, idx);
}

/* Retire a stale same-address entry (sampled-out path, and
 * cross-heap reuse in the tracked path): unlink from
 * hash and state list, mark EMPTY, recycle the slot onto the
 * empty stack.  A QUARANTINED entry retired this way leaks its
 * chunk (never real-freed); that state should be impossible
 * here because quarantined chunks are not returned to any
 * heap, so their address cannot be reallocated.
 */

static void mm_kfence_retire(int idx)
{
  uint32_t rebuilt;

  /* Unlink the hash first.  A rebuild during the hash walk may put
   * the record back on its state list.
   */

  mm_kfence_hash_unlink(idx);
  rebuilt = g_kfence_rebuilt;
  if (g_kfence_table[idx].state == MM_KFENCE_STATE_QUARANTINED)
    {
      mm_kfence_unquarantine(idx);
    }
  else if (g_kfence_table[idx].state == MM_KFENCE_STATE_FREED)
    {
      mm_kfence_list_unlink(&g_kfence_freed_head,
                            &g_kfence_freed_tail, idx);
    }

  /* A list repair also reindexes this record by address. */

  if (rebuilt != g_kfence_rebuilt)
    {
      mm_kfence_hash_unlink(idx);
    }

  g_kfence_table[idx].fp_slot = 0;
  g_kfence_table[idx].state   = MM_KFENCE_STATE_EMPTY;
  g_kfence_table[idx].mem     = NULL;
  g_kfence_table[idx].heap    = NULL;
  g_kfence_table[idx].reqsize = 0;
  g_kfence_table[idx].list_next = g_kfence_empty_head;
  g_kfence_table[idx].list_prev = 0;
  g_kfence_empty_head = (int32_t)(idx + 1);
}

static int mm_kfence_verify(FAR const unsigned char *p, size_t n,
                            unsigned char byte)
{
  size_t i;

  for (i = 0; i < n; i++)
    {
      if (p[i] != byte)
        {
          return (int)i;
        }
    }

  return -1;
}

static uint32_t mm_kfence_hash(FAR const unsigned char *p, size_t n)
{
  uint32_t hash = 2166136261u;
  size_t i;

  for (i = 0; i < n; i++)
    {
      hash = (hash ^ p[i]) * 16777619u;
    }

  return hash;
}

/* A full FIFO briefly contains MAX + 1 records.  Take a slot after
 * checking the outgoing object and returning its slot.
 */

static void mm_kfence_fp_capture(int idx)
{
  FAR struct mm_kfence_entry_s *e = &g_kfence_table[idx];
  FAR struct mm_kfence_fp_s *fp;
  FAR const unsigned char *p = e->mem;
  uint32_t avail = ~g_kfence_fp_busy &
                   (UINT32_MAX >> (32 - MM_KFENCE_FP_SLOTS));
  size_t n;
  int pos;

  e->fp_slot = 0;
  if (avail == 0)
    {
      g_kfence_fp_fallback++;
      return;
    }

  pos = ffsl(avail) - 1;
  fp = &g_kfence_fp_pool[pos];
  n = e->reqsize < MM_KFENCE_FP_BYTES ? e->reqsize : MM_KFENCE_FP_BYTES;
  memcpy(fp->shadow, p, n);
  fp->tail_hash = mm_kfence_hash(p + n, e->reqsize - n);
  fp->owner = (uint32_t)(idx + 1);
  g_kfence_fp_busy |= UINT32_C(1) << pos;
  e->fp_slot = (uint32_t)(pos + 1);
}

/* Check every canary on eviction, including allocation failure drains.
 * Compare the payload as well whenever we have a fingerprint.  Count
 * a change spanning both regions as a single overflow.
 */

static int mm_kfence_quarantine_check(int idx, FAR int *type,
                                      FAR bool *region)
{
  FAR struct mm_kfence_entry_s *e = &g_kfence_table[idx];
  FAR struct mm_kfence_fp_s *fp = mm_kfence_fp_owned(idx);
  FAR const unsigned char *p = e->mem;
  int cbad;
  int pbad = -1;
  size_t i;
  size_t n;

  *region = false;
  cbad = mm_kfence_verify(p + e->reqsize, MM_KFENCE_CANARY_SIZE,
                          MM_KFENCE_CANARY_BYTE);
  if (fp == NULL)
    {
      g_kfence_fp_canary_only++;
    }
  else
    {
      g_kfence_fp_checked++;
      n = e->reqsize < MM_KFENCE_FP_BYTES ? e->reqsize : MM_KFENCE_FP_BYTES;
      for (i = 0; i < n; i++)
        {
          if (p[i] != fp->shadow[i])
            {
              pbad = (int)i;
              break;
            }
        }

      /* Report the start of the hashed region on a tail mismatch. */

      if (pbad < 0 &&
          mm_kfence_hash(p + n, e->reqsize - n) != fp->tail_hash)
        {
          pbad = (int)n;
          *region = cbad < 0;
        }
    }

  if (cbad >= 0)
    {
      *type = MM_KFENCE_REPORT_OVERFLOW;
      return (int)e->reqsize + cbad;
    }

  if (pbad >= 0)
    {
      *type = MM_KFENCE_REPORT_UAF;
    }

  return pbad;
}

static bool mm_kfence_fp_candidate(int cand)
{
  return g_kfence_table[cand].state == MM_KFENCE_STATE_QUARANTINED &&
         g_kfence_table[cand].heap != NULL &&
         g_kfence_table[cand].mem != NULL &&
         g_kfence_table[cand].reqsize <= MM_KFENCE_QUARANTINE_MAXSIZE;
}

/****************************************************************************
 * Name: mm_kfence_who
 *
 * Description:
 *   Record the allocating/freeing task: pid + task name from the
 *   current TCB (nxsched_self()).  In interrupt context this is the
 *   interrupted task; before the scheduler starts it is "-1/?".
 *   The name is truncated to MM_KFENCE_COMM_LEN - 1 characters.
 *   Called outside the KFENCE critical section.
 *
 ****************************************************************************/

static void mm_kfence_who(FAR pid_t *pid, FAR char *comm)
{
  FAR struct tcb_s *tcb = nxsched_self();

  if (tcb != NULL)
    {
      *pid = tcb->pid;
      strlcpy(comm, get_task_name(tcb), MM_KFENCE_COMM_LEN);
    }
  else
    {
      *pid = (pid_t)-1;
      strlcpy(comm, "?", MM_KFENCE_COMM_LEN);
    }
}

/****************************************************************************
 * Name: mm_kfence_fill_report
 *
 * Description:
 *   Copy allocation and first release data from the entry and count
 *   the report.  Resolve the detecting task when printing.  Called
 *   with the KFENCE critical section held.
 *
 ****************************************************************************/

static void mm_kfence_fill_report(FAR struct mm_kfence_report_s *r,
                                  int type, FAR void *mem, size_t size,
                                  size_t offset, bool region,
                                  FAR struct mm_kfence_entry_s *e)
{
  FAR struct mm_kfence_last_s *last = &g_kfence_last;
  unsigned int slot = g_kfence_rpt_seq % MM_KFENCE_RPT_RING;
  pid_t pid;
  int frames;

  r->type      = type;
  r->mem       = mem;
  r->size      = size;
  r->offset    = offset;
  r->region    = region;
  r->alloc_pid = e->pid;
  strlcpy(r->alloc_comm, e->comm, MM_KFENCE_COMM_LEN);
  r->free_pid  = e->free_pid;
  strlcpy(r->free_comm, e->free_comm, MM_KFENCE_COMM_LEN);
  memcpy(r->alloc_bt, e->alloc_bt, sizeof(r->alloc_bt));

  if (type == MM_KFENCE_REPORT_OVERFLOW)
    {
      g_kfence_n_overflow++;
    }
  else if (type == MM_KFENCE_REPORT_UAF)
    {
      g_kfence_n_uaf++;
    }
  else if (type == MM_KFENCE_REPORT_DOUBLEFREE)
    {
      g_kfence_n_doublefree++;
    }

  g_kfence_rpt_mem[slot] = (uintptr_t)mem;
  g_kfence_rpt_type[slot] = type;
  g_kfence_rpt_seq++;

  /* Publish the fields with their own sequence under the same lock as
   * the ring. Printing later can interleave with another task's report.
   */

  mm_kfence_who(&pid, last->detect_comm);
  for (frames = 0; frames < MM_KFENCE_BT_DEPTH; frames++)
    {
      if (r->alloc_bt[frames] == NULL)
        {
          break;
        }
    }

  last->seq          = g_kfence_rpt_seq;
  last->type         = type;
  last->mem          = mem;
  last->size         = size;
  last->offset       = offset;
  last->offset_kind  = region ? MM_KFENCE_OFFSET_REGION :
                                MM_KFENCE_OFFSET_EXACT;
  last->alloc_pid    = r->alloc_pid;
  last->free_pid     = r->free_pid;
  last->detect_pid   = pid;
  last->bt_frames    = frames;
  last->bt_truncated = frames == MM_KFENCE_BT_DEPTH;
  strlcpy(last->alloc_comm, r->alloc_comm, sizeof(last->alloc_comm));
  strlcpy(last->free_comm, r->free_comm, sizeof(last->free_comm));
}

#if defined(__x86_64__) && defined(CONFIG_FRAME_POINTER) && \
    UINTPTR_MAX == UINT64_MAX
#  define MM_KFENCE_RBP_WALK 1

/* Keep this function and mm_kfence_track out of line.  The first return
 * PC belongs to mm_kfence_track and is skipped in both debug and optimized
 * builds.  Stop at the task stack boundary instead of unwinding through
 * the host thread on SIM.
 */

static noinline_function void mm_kfence_capture_bt(FAR void **bt)
{
  FAR struct tcb_s *tcb = nxsched_self();
  uintptr_t fp = (uintptr_t)__builtin_frame_address(0);
  uintptr_t base;
  uintptr_t top;
  unsigned int i;

  if (tcb == NULL || tcb->stack_base_ptr == NULL ||
      up_interrupt_context())
    {
      return;
    }

  base = (uintptr_t)tcb->stack_base_ptr;
  if (tcb->adj_stack_size > UINTPTR_MAX - base)
    {
      return;
    }

  top = base + tcb->adj_stack_size;
  for (i = 0; i <= MM_KFENCE_BT_DEPTH; i++)
    {
      uintptr_t frame[2];

      if (fp < base || fp >= top || top - fp < sizeof(frame) ||
          (fp & (sizeof(uintptr_t) - 1)) != 0)
        {
          break;
        }

      /* The saved RBP precedes the return PC. */

      memcpy(frame, (FAR const void *)fp, sizeof(frame));
      if (frame[1] < 4096)
        {
          break;
        }

      if (i > 0)
        {
          bt[i - 1] = (FAR void *)frame[1];
        }

      if (frame[0] <= fp || frame[0] - fp > 64 * 1024)
        {
          break;
        }

      fp = frame[0];
    }
}
#endif

/* Hold the critical section while picking and checking a victim.  A NULL
 * heap selects the global FIFO head.  An allocation failure can reclaim
 * memory only from the heap on which the allocation was attempted.
 */

static int mm_kfence_oldest(FAR void *heap)
{
  int32_t link = g_kfence_quar_head;
  int i;

  for (i = 0; link != 0 && i < MM_KFENCE_QUARANTINE_MAX; i++)
    {
      int idx;

      if (!mm_kfence_link_ok(link))
        {
          break;
        }

      idx = link - 1;
      if (!mm_kfence_fp_candidate(idx))
        {
          break;
        }

      if (heap == NULL || g_kfence_table[idx].heap == heap)
        {
          return idx;
        }

      link = g_kfence_table[idx].list_next;
    }

  /* Distinguish an empty or unrelated queue from inconsistent links. */

  return link == 0 && i == g_kfence_qcount ? -ENOENT : -EINVAL;
}

static FAR void *mm_kfence_evict(FAR void *heap,
                                 FAR struct mm_kfence_report_s *report)
{
  FAR struct mm_kfence_entry_s *e;
  int idx = mm_kfence_oldest(heap);
  bool region;
  int bad;

  if (idx == -EINVAL)
    {
      mm_kfence_rebuild();
      idx = mm_kfence_oldest(heap);
    }

  if (idx < 0)
    {
      return NULL;
    }

  e = &g_kfence_table[idx];
  report->type = MM_KFENCE_REPORT_NONE;
  report->mem  = e->mem;
  report->size = e->reqsize;
  bad = mm_kfence_quarantine_check(idx, &report->type, &region);
  if (bad >= 0)
    {
      mm_kfence_fill_report(report, report->type, e->mem,
                            e->reqsize, (size_t)bad, region, e);
    }

  if (heap != NULL)
    {
      g_kfence_oom_drained++;
      g_kfence_oom_drained_bytes += e->reqsize;
    }
  else if (g_kfence_qcount >= MM_KFENCE_QUARANTINE_MAX)
    {
      /* The count cap takes precedence if both limits are binding. */

      g_kfence_count_evicted++;
    }
  else
    {
      g_kfence_budget_evicted++;
    }

  mm_kfence_set_freed(idx);
  return e->heap;
}

/* The caller checks an individual block against the byte cap first. */

static bool mm_kfence_room(size_t size)
{
  return g_kfence_qcount < MM_KFENCE_QUARANTINE_MAX &&
         g_kfence_qbytes <= MM_KFENCE_QUARANTINE_BUDGET_BYTES - size;
}

/* A tail hash localizes the change only to [offset, size).  A full
 * trace buffer may omit deeper frames.  The detector is the current
 * caller, which can differ from both the allocator and the first freer.
 */

static void mm_kfence_print_report(FAR struct mm_kfence_report_s *r,
                                    bool resizing)
{
  FAR const char *what;
  char btbuf[MM_KFENCE_BT_DEPTH * 19 + 2];
  char comm[MM_KFENCE_COMM_LEN];
  char region[48] = "";
  pid_t pid;
  int frames;

  mm_kfence_who(&pid, comm);
  frames = mm_kfence_format_bt(btbuf, sizeof(btbuf), r->alloc_bt);
  if (r->type == MM_KFENCE_REPORT_DOUBLEFREE)
    {
      syslog(LOG_ERR,
             "KFENCE: double free%s detected addr=%p size=%zu "
             "alloc_pid=%d alloc_comm=%s free_pid=%d "
             "free_comm=%s detect_pid=%d detect_comm=%s "
             "bt_frames=%d bt_truncated=%d alloc_bt=%s\n",
             resizing ? " (realloc of freed block)" : "",
             r->mem, r->size, (int)r->alloc_pid, r->alloc_comm,
             (int)r->free_pid, r->free_comm, (int)pid, comm,
             frames, frames == MM_KFENCE_BT_DEPTH, btbuf);
      return;
    }

  if (r->region)
    {
      snprintf(region, sizeof(region), " offset_region=%zu..%zu",
               r->offset, r->size);
    }

  what = r->type == MM_KFENCE_REPORT_UAF ?
         "use-after-free write" : "heap overflow";
  syslog(LOG_ERR,
         "KFENCE: %s detected addr=%p size=%zu "
         "first_bad_offset=%zu offset_kind=%s%s "
         "alloc_pid=%d alloc_comm=%s free_pid=%d "
         "free_comm=%s detect_pid=%d detect_comm=%s "
         "bt_frames=%d bt_truncated=%d alloc_bt=%s\n",
         what, r->mem, r->size, r->offset,
         r->region ? "region" : "exact", region,
         (int)r->alloc_pid, r->alloc_comm, (int)r->free_pid,
         r->free_comm, (int)pid, comm, frames,
         frames == MM_KFENCE_BT_DEPTH, btbuf);
}

/* The record has been retired.  Report before reuse, then clear stale
 * payload (including old task stack contents) before returning the block.
 * Acquire the heap lock only after releasing the detector critical section.
 */

static void mm_kfence_release(FAR void *heap,
                              FAR struct mm_kfence_report_s *report,
                              bool immediate)
{
  if (report->type != MM_KFENCE_REPORT_NONE)
    {
      mm_kfence_print_report(report, false);
    }

  memset(report->mem, 0, report->size);
  if (immediate)
    {
      mm_forcefree(heap, report->mem);
    }
  else
    {
      mm_kfence_raw_free(heap, report->mem);
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: mm_kfence_format_bt
 *
 * Description:
 *   Format a recorded allocating call stack as space-separated
 *   hex addresses ("0x... 0x... ...") for the report line, so
 *   each report stays a single syslog line ending in
 *   "alloc_bt=<addresses>".  An empty stack (early boot, or no
 *   frame pointers or scheduler backtrace) formats as "-".
 *
 ****************************************************************************/

int mm_kfence_format_bt(FAR char *buf, size_t bufsize,
                        FAR void * const *bt)
{
  size_t len = 0;
  int i;

  buf[0] = '\0';
  for (i = 0; i < MM_KFENCE_BT_DEPTH && bt[i] != NULL; i++)
    {
      int n = snprintf(buf + len, bufsize - len, "%s%p",
                       len > 0 ? " " : "", bt[i]);

      if (n < 0 || (size_t)n >= bufsize - len)
        {
          break;
        }

      len += (size_t)n;
    }

  if (len == 0 && bufsize > 1)
    {
      buf[0] = '-';
      buf[1] = '\0';
    }

  return i;
}

unsigned int mm_kfence_sample_offset(unsigned int block, unsigned int n)
{
  uint32_t h = block + 0x9e3779b9u;

  h = (h ^ (h >> 16)) * 0x85ebca6bu;
  h = (h ^ (h >> 13)) * 0xc2b2ae35u;
  h ^= h >> 16;
  return n > 1 ? h % n : 0;
}

/* Take the decision before sizing the allocation.  Select one position
 * in each complete block of N decisions.  Hashing the block index varies
 * the phase for periodic workloads while keeping the sequence repeatable.
 * The 32-bit tick starts a new sequence on wrap.
 */

bool mm_kfence_sample_decide(void)
{
  int interval = mm_kfence_interval();
  uint32_t tick;
  uint32_t block;
  uint32_t n;
  uint32_t offset;

  if (interval <= 1)
    {
      return interval == 1;
    }

  n = interval;
  tick = __atomic_fetch_add(&g_kfence_sample_tick, 1, __ATOMIC_RELAXED);
  block = tick / n;

  /* Cache the interval, block and selected position as one word.
   * A competing miss can only replace the hint. Platforms without
   * native 64-bit atomics compute the same position directly.
   */

#ifdef __GCC_HAVE_SYNC_COMPARE_AND_SWAP_8
  if (n <= UINT16_MAX)
    {
      uint64_t key = ((uint64_t)n << 48) | ((uint64_t)block << 16);
      uint64_t hint = __atomic_load_n(&g_kfence_offset_cache,
                                      __ATOMIC_RELAXED);

      if ((hint >> 16) == (key >> 16))
        {
          offset = (uint16_t)hint;
        }
      else
        {
          offset = mm_kfence_sample_offset(block, n);
          __atomic_store_n(&g_kfence_offset_cache, key | offset,
                           __ATOMIC_RELAXED);
        }
    }
  else
#endif
    {
      offset = mm_kfence_sample_offset(block, n);
    }

  return tick - block * n == offset;
}

#ifdef CONFIG_TESTING_KFENCE
unsigned int mm_kfence_sample_tick(void)
{
  return __atomic_load_n(&g_kfence_sample_tick, __ATOMIC_RELAXED);
}

int mm_kfence_perf_set_sample_override(int n)
{
  return __atomic_exchange_n(&g_kfence_sample_override, n,
                             __ATOMIC_RELAXED);
}

int mm_kfence_perf_decide_once(void)
{
  return mm_kfence_sample_decide();
}

int mm_kfence_perf_probe_absent_once(FAR void *mem)
{
  return mm_kfence_probe_absent(mem);
}

int mm_kfence_perf_counter_once(void)
{
  __atomic_fetch_add(&g_kfence_probe_counter, 1, __ATOMIC_RELAXED);
  return 1;
}

int mm_kfence_perf_capture_bt_once(void)
{
#ifdef MM_KFENCE_RBP_WALK
  FAR void *bt[MM_KFENCE_BT_DEPTH];
  int i;

  memset(bt, 0, sizeof(bt));
  mm_kfence_capture_bt(bt);
  for (i = 0; i < MM_KFENCE_BT_DEPTH && bt[i] != NULL; i++)
    {
    }

  return i;
#else
  return -1;
#endif
}
#endif

/* Even a skipped allocation can reuse a previously tracked address.
 * Resolve possible hits under the lock before retiring stale history.
 */

void mm_kfence_untracked(FAR void *mem)
{
  __atomic_fetch_add(&g_kfence_sampled_out, 1, __ATOMIC_RELAXED);
  if (!mm_kfence_probe_absent(mem))
    {
      irqstate_t flags = enter_critical_section();
      int stale = mm_kfence_lookup(mem);

      if (stale >= 0)
        {
          mm_kfence_retire(stale);
        }

      leave_critical_section(flags);
    }
}

noinline_function void mm_kfence_track(FAR void *heap, FAR void *mem,
                                       size_t reqsize, FAR void *caller)
{
  irqstate_t flags;
  pid_t pid;
  char comm[MM_KFENCE_COMM_LEN];
  FAR void *alloc_bt[MM_KFENCE_BT_DEPTH];
  int slot;

  mm_kfence_who(&pid, comm);

  /* Capture outside the critical section.  Unused slots stay empty. */

  memset(alloc_bt, 0, sizeof(alloc_bt));
#ifdef MM_KFENCE_RBP_WALK
  if (pid >= 0)
    {
      mm_kfence_capture_bt(alloc_bt);
    }
#elif defined(CONFIG_SCHED_BACKTRACE) && defined(CONFIG_FRAME_POINTER)
  if (pid >= 0)
    {
      int n = sched_backtrace(pid, alloc_bt, MM_KFENCE_BT_DEPTH, 4);

      if (n < 0)
        {
          memset(alloc_bt, 0, sizeof(alloc_bt));
        }
      else if (n < MM_KFENCE_BT_DEPTH)
        {
          memset(&alloc_bt[n], 0, (MM_KFENCE_BT_DEPTH - n) * sizeof(void *));
        }
    }
#endif

  memset((FAR char *)mem + reqsize, MM_KFENCE_CANARY_BYTE,
         MM_KFENCE_CANARY_SIZE);

  flags = enter_critical_section();
  slot = mm_kfence_lookup(mem);
  if (slot >= 0 && g_kfence_table[slot].heap != heap)
    {
      /* Same address, different heap: the old entry
       * describes another heap's chunk (normally FREED after
       * eviction, its address since reused by this heap).
       * Retire it and fall through to allocate a fresh slot
       * below, so no entry ever mixes two heaps' chunks.
       */

      mm_kfence_retire(slot);
      slot = -1;
    }

  if (slot >= 0)
    {
      /* Same address tracked before (normally a FREED entry from
       * the chunk's previous life): reuse it in place; it is
       * already hash-linked.  Unlink from its state list.  A
       * QUARANTINED same-address entry should be impossible
       * (quarantined chunks are not returned to the heap), but
       * keep qcount honest if it ever happens.
       */

      if (g_kfence_table[slot].state == MM_KFENCE_STATE_FREED)
        {
          mm_kfence_list_unlink(&g_kfence_freed_head,
                                &g_kfence_freed_tail, slot);
        }
      else if (g_kfence_table[slot].state ==
               MM_KFENCE_STATE_QUARANTINED)
        {
          mm_kfence_unquarantine(slot);
        }
    }
  else if (g_kfence_empty_head != 0)
    {
      if (!mm_kfence_link_ok(g_kfence_empty_head) ||
          g_kfence_table[g_kfence_empty_head - 1].state !=
            MM_KFENCE_STATE_EMPTY)
        {
          mm_kfence_rebuild();
        }

      if (g_kfence_empty_head != 0)
        {
          slot = (int)(g_kfence_empty_head - 1);
          g_kfence_empty_head = g_kfence_table[slot].list_next;
          g_kfence_table[slot].list_next = 0;
          g_kfence_table[slot].mem = mem;
          mm_kfence_hash_link(slot);
        }
    }
  else if (g_kfence_fresh < MM_KFENCE_MAX_TRACK)
    {
      slot = g_kfence_fresh++;
      g_kfence_table[slot].mem = mem;
      mm_kfence_hash_link(slot);
    }
  else
    {
      /* No EMPTY entry: recycle the oldest FREED entry (head of
       * the FREED list), preserving recent double-free memory
       * exactly as the old age scan did.
       */

      slot = mm_kfence_list_pop_head(&g_kfence_freed_head,
                                     &g_kfence_freed_tail);
      if (slot >= 0)
        {
          mm_kfence_hash_unlink(slot);
          g_kfence_table[slot].mem = mem;
          mm_kfence_hash_link(slot);
        }
    }

  if (slot >= 0)
    {
      g_kfence_table[slot].mem     = mem;
      g_kfence_table[slot].heap    = heap;
      g_kfence_table[slot].reqsize = reqsize;
      g_kfence_table[slot].age     = ++g_kfence_clock;
      g_kfence_table[slot].state   = MM_KFENCE_STATE_USED;
      g_kfence_table[slot].pid     = pid;
      g_kfence_table[slot].free_pid = (pid_t)-1;
      g_kfence_table[slot].free_comm[0] = '?';
      g_kfence_table[slot].free_comm[1] = '\0';
      strlcpy(g_kfence_table[slot].comm, comm, MM_KFENCE_COMM_LEN);
      memcpy(g_kfence_table[slot].alloc_bt, alloc_bt,
             sizeof(g_kfence_table[slot].alloc_bt));
#ifdef CONFIG_MM_KFENCE_LEAK
      mm_kfence_leak_record(&g_kfence_table[slot], caller);
#endif
      g_kfence_total_tracked++;
    }
  else
    {
      /* Table full of USED/QUARANTINED entries (only FREED entries
       * are recycled): the block stays untracked and is counted, so
       * a silent coverage hole shows up in "kfence stats".
       */

      g_kfence_dropped++;
    }

  leave_critical_section(flags);
}

/****************************************************************************
 * Name: mm_kfence_oom_drain
 *
 * Description:
 *   Reclaim one bounded batch and let the caller retry the allocation.
 *   A large probe can shorten the monitoring window even if it still fails.
 *   Keep the recursion guard set across logging and heap operations.
 *
 ****************************************************************************/

bool mm_kfence_oom_drain(FAR void *heap, size_t need)
{
  struct mm_kfence_report_s report;
  size_t drained = 0;
  unsigned int count = 0;
  irqstate_t flags;

  if (heap == NULL || up_interrupt_context())
    {
      return false;
    }

  flags = enter_critical_section();
  if (g_kfence_draining || g_kfence_qcount == 0)
    {
      leave_critical_section(flags);
      return false;
    }

  g_kfence_draining = true;
  while (count < MM_KFENCE_OOM_BATCH && drained < need)
    {
      if (mm_kfence_evict(heap, &report) == NULL)
        {
          break;
        }

      leave_critical_section(flags);
      count++;
      drained += report.size;
      mm_kfence_release(heap, &report, true);
      flags = enter_critical_section();
    }

  g_kfence_draining = false;
  leave_critical_section(flags);
  return count != 0;
}

bool mm_kfence_free_hook(FAR void *heap, FAR void **pmem)
{
  struct mm_kfence_report_s report;
  FAR void *mem = *pmem;
  FAR struct mm_kfence_entry_s *e;
  FAR void *owner;
  bool handled = false;
  bool retry;
  irqstate_t flags;
  char comm[MM_KFENCE_COMM_LEN];
  pid_t pid;
  int evicted = 0;
  int idx;

  /* Lock-free fast path: if the probe proves no entry exists for
   * this address, it is an ordinary untracked free -- no
   * critical section, no who(), no report memset.  This is not
   * the hash-v1 double lookup v2 removed: that probe could miss
   * a live entry under concurrent mutation.  Here a miss is
   * validated by the index generation (stable chain, see
   * mm_kfence_probe_absent), and every possible hit still takes
   * the critical section and the single authoritative lookup
   * below, with identity captured only then.
   */

  if (mm_kfence_probe_absent(mem))
    {
      return false;
    }

  mm_kfence_who(&pid, comm);

again:
  retry = false;
  owner = NULL;
  report.type = MM_KFENCE_REPORT_NONE;
  flags = enter_critical_section();
  idx = mm_kfence_lookup(mem);
  if (idx < 0 || g_kfence_table[idx].state == MM_KFENCE_STATE_EMPTY)
    {
      leave_critical_section(flags);
      return false;
    }

  if (g_kfence_table[idx].heap != heap)
    {
      /* Entry belongs to another heap at this address, so
       * this free is untracked as far as the detector
       * is concerned -- no swallow, no report, entry untouched
       * for its own heap.  The caller really frees *pmem.
       */

      leave_critical_section(flags);
      return false;
    }

  /* Sanity-cap reqsize before any canary/fingerprint read: a stale
   * entry (realloc bypass) or corrupt entry must not drive an
   * out-of-bounds read.  64 MiB is the whole sim heap; no real
   * request approaches it.
   */

  if (g_kfence_table[idx].reqsize > (size_t)64 * 1024 * 1024)
    {
      mm_kfence_set_freed(idx);
      leave_critical_section(flags);
      return false;
    }

  e = &g_kfence_table[idx];
  if (e->state == MM_KFENCE_STATE_QUARANTINED ||
      e->state == MM_KFENCE_STATE_FREED)
    {
      mm_kfence_fill_report(&report,
                            MM_KFENCE_REPORT_DOUBLEFREE,
                            mem, e->reqsize, 0, false, e);
      handled = true;
    }
  else /* MM_KFENCE_STATE_USED */
    {
      int bad = mm_kfence_verify((FAR unsigned char *)mem +
                                 e->reqsize,
                                 MM_KFENCE_CANARY_SIZE,
                                 MM_KFENCE_CANARY_BYTE);

      e->free_pid = pid;
      strlcpy(e->free_comm, comm, MM_KFENCE_COMM_LEN);
      if (bad >= 0)
        {
          mm_kfence_fill_report(&report,
                                MM_KFENCE_REPORT_OVERFLOW,
                                mem, e->reqsize,
                                e->reqsize + (size_t)bad, false, e);

          mm_kfence_set_freed(idx);
          handled  = false; /* Really free the corrupted block */
        }
      else if (e->reqsize > MM_KFENCE_QUARANTINE_MAXSIZE)
        {
          /* Large block (typically a task stack): canary was
           * intact, but do not quarantine it.  A task's exit
           * path still writes the tail of its own stack after
           * the free, which is a benign sim pattern, not a
           * use-after-free we can act on.
           */

          g_kfence_bypass_large++;
          mm_kfence_set_freed(idx);
          handled  = false; /* Really free it now */
        }
      else if (e->reqsize > MM_KFENCE_QUARANTINE_BUDGET_BYTES)
        {
          /* Evicting the entire FIFO cannot make this block fit. */

          g_kfence_bypass_budget++;
          mm_kfence_set_freed(idx);
        }
      else
        {
          /* Reserve space before admission.  A smaller byte cap may
           * require multiple victims.  Keep just one snapshot on the
           * stack and recheck the entry after each unlocked release.
           */

          if (!mm_kfence_room(e->reqsize))
            {
              owner = mm_kfence_evict(NULL, &report);
              evicted++;
            }

          if (mm_kfence_room(e->reqsize))
            {
              e->state = MM_KFENCE_STATE_QUARANTINED;
              e->age   = ++g_kfence_clock;
              g_kfence_qcount++;
              g_kfence_qbytes += e->reqsize;
              mm_kfence_list_push_tail(&g_kfence_quar_head,
                                       &g_kfence_quar_tail, idx);
              mm_kfence_fp_capture(idx);
              handled = true;
            }
          else if (owner != NULL && evicted < MM_KFENCE_QUARANTINE_MAX)
            {
              retry = true;
            }
          else
            {
              /* The queue changed between releases or cannot be
               * repaired.  Bypass quarantine rather than exceed its cap.
               */

              g_kfence_bypass_budget++;
              mm_kfence_set_freed(idx);
            }
        }
    }

  leave_critical_section(flags);

  if (owner != NULL)
    {
      mm_kfence_release(owner, &report, false);
      if (retry)
        {
          goto again;
        }
    }
  else if (report.type != MM_KFENCE_REPORT_NONE)
    {
      mm_kfence_print_report(&report, false);
    }

  return handled;
}

/****************************************************************************
 * Name: mm_kfence_stats
 *
 * Description:
 *   Print KFENCE counters.  Counts
 *   are snapshotted under a critical section; printing happens after
 *   the lock is released, like the error reports above.  LOG_ERR is
 *   used deliberately: it is the same channel as the reports, proven
 *   visible on the sim console.
 *
 ****************************************************************************/

void mm_kfence_stats(void)
{
  uint32_t total;
  uint32_t dropped;
  uint32_t sampled_out;
  uint32_t tick;
#ifdef CONFIG_MM_KFENCE_LEAK
  int weights[5];
#endif
  uint32_t noverflow;
  uint32_t nuaf;
  uint32_t ndoublefree;
  uint32_t rebuilt;
  uint32_t fallback;
  uint32_t checked;
  uint32_t canary_only;
  uint32_t repairs;
  uint32_t oom_drained;
  uint32_t budget_evicted;
  uint32_t count_evicted;
  uint32_t bypass_large;
  uint32_t bypass_budget;
  unsigned int inplace;
  unsigned int moved;
  unsigned int failed;
  unsigned int untracked;
  size_t oom_drained_bytes;
  size_t qbytes;
  int inuse = 0;
  irqstate_t flags;
  int qcount;
  int nused = 0;
  int nquar = 0;
  int nfreed = 0;
  int i;

  flags = enter_critical_section();
  for (i = 0; i < MM_KFENCE_MAX_TRACK; i++)
    {
      if (g_kfence_table[i].state == MM_KFENCE_STATE_USED)
        {
          nused++;
        }
      else if (g_kfence_table[i].state == MM_KFENCE_STATE_QUARANTINED)
        {
          nquar++;
        }
      else if (g_kfence_table[i].state == MM_KFENCE_STATE_FREED)
        {
          nfreed++;
        }
    }

  total       = g_kfence_total_tracked;
  dropped     = g_kfence_dropped;
  sampled_out = __atomic_load_n(&g_kfence_sampled_out,
                                __ATOMIC_RELAXED);
  tick = __atomic_load_n(&g_kfence_sample_tick, __ATOMIC_RELAXED);
  noverflow   = g_kfence_n_overflow;
  nuaf        = g_kfence_n_uaf;
  ndoublefree = g_kfence_n_doublefree;
  qcount      = g_kfence_qcount;
  rebuilt     = g_kfence_rebuilt;
  fallback    = g_kfence_fp_fallback;
  checked     = g_kfence_fp_checked;
  canary_only = g_kfence_fp_canary_only;
  repairs     = g_kfence_fp_repairs;

  qbytes            = g_kfence_qbytes;
  oom_drained       = g_kfence_oom_drained;
  oom_drained_bytes = g_kfence_oom_drained_bytes;
  budget_evicted    = g_kfence_budget_evicted;
  count_evicted     = g_kfence_count_evicted;
  bypass_large      = g_kfence_bypass_large;
  bypass_budget     = g_kfence_bypass_budget;

  for (i = 0; i < MM_KFENCE_FP_SLOTS; i++)
    {
      if (g_kfence_fp_pool[i].owner != 0)
        {
          inuse++;
        }
    }

  leave_critical_section(flags);

  syslog(LOG_ERR,
         "KFENCE summary: tracked=%u dropped=%u sampled_out=%u "
         "reports=%u overflow=%u uaf=%u doublefree=%u "
         "used=%d quarantined=%d qbytes=%zu sample_n=%d "
         "threshold=%d groups_max=%d rebuilt=%u\n",
         total, dropped, sampled_out, noverflow + nuaf + ndoublefree,
         noverflow, nuaf, ndoublefree, nused, nquar, qbytes,
         mm_kfence_interval(), KFENCE_THRESHOLD, KFENCE_GROUPS,
         rebuilt);
  mm_kfence_realloc_stats(&inplace, &moved, &failed, &untracked);
  syslog(LOG_ERR,
         "KFENCE realloc: inplace=%u move=%u fail=%u untracked=%u\n",
         inplace, moved, failed, untracked);
  syslog(LOG_ERR,
         "KFENCE stats: table=%d tracked_total=%u dropped=%u "
         "used=%d quarantined=%d freed_entries=%d "
         "overflow=%u uaf=%u doublefree=%u qcount=%d "
         "sampled_out=%u rebuilt=%u\n",
         MM_KFENCE_MAX_TRACK, total, dropped, nused, nquar, nfreed,
         noverflow, nuaf, ndoublefree, qcount, sampled_out, rebuilt);
  syslog(LOG_ERR,
         "KFENCE fp: slots=%d inuse=%d fallback=%u checked=%u "
         "canary_only=%u repairs=%u\n",
         MM_KFENCE_FP_SLOTS, inuse, fallback, checked, canary_only, repairs);
  syslog(LOG_ERR,
         "KFENCE oom: qbytes=%zu budget=%zu oom_drained=%u "
         "oom_drained_bytes=%zu budget_evicted=%u\n",
         qbytes, (size_t)MM_KFENCE_QUARANTINE_BUDGET_BYTES, oom_drained,
         oom_drained_bytes, budget_evicted);
  syslog(LOG_ERR,
         "KFENCE quarantine: count_evicted=%u bytes_evicted=%u "
         "oom_drained=%u bypass_large=%u qcount=%d qbytes=%zu "
         "bypass_budget=%u limit=%d buckets=%d\n",
         count_evicted, budget_evicted, oom_drained, bypass_large,
         qcount, qbytes, bypass_budget, MM_KFENCE_QUARANTINE_MAX,
         MM_KFENCE_HASH_BUCKETS);
  syslog(LOG_ERR,
         "KFENCE sample: n=%d tick=%u sampled_out=%u phase=block-hash\n",
         mm_kfence_interval(), tick, sampled_out);
#ifdef CONFIG_MM_KFENCE_LEAK
  mm_kfence_leak_get_weights(weights);
  syslog(LOG_ERR,
         "KFENCE leak: weights T=%d N=%d B=%d E=%d S=%d "
         "threshold=%d age_ms=%d groups_max=%d snap_max=%d\n",
         weights[0], weights[1], weights[2], weights[3], weights[4],
         CONFIG_MM_KFENCE_LEAK_THRESHOLD, CONFIG_MM_KFENCE_LEAK_AGE_MS,
         KFENCE_GROUPS, CONFIG_MM_KFENCE_LEAK_SNAP_MAX);
#endif

  /* Query only the default heap, outside the detector critical section. */

  if (g_mmheap != NULL)
    {
      struct mallinfo info = mm_mallinfo(g_mmheap);
      int64_t scaled = (int64_t)info.mxordblk * 1000;
      int arena = info.arena > 0 ? scaled / info.arena : 0;
      int avail = info.fordblks > 0 ? scaled / info.fordblks : 1000;

      syslog(LOG_ERR,
             "KFENCE frag: arena=%d uordblks=%d fordblks=%d "
             "largest_free=%d free_chunks=%d "
             "largest_free_permille_arena=%d "
             "largest_free_permille_free=%d frag_permille=%d\n",
             info.arena, info.uordblks, info.fordblks, info.mxordblk,
             info.ordblks, arena, avail, 1000 - avail);
    }
}

/****************************************************************************
 * Name: mm_kfence_objects
 *
 * Description:
 *   Print the live tracked objects (plan section 2 "kfence
 *   objects"): address, requested size, allocating pid + task name,
 *   and age (allocation order).  At most MM_KFENCE_OBJECTS_MAX
 *   lines, with a trailing "... and N more" line when the table
 *   holds more.  Each entry is copied under a short critical
 *   section and printed after the lock is released.
 *
 ****************************************************************************/

void mm_kfence_objects(void)
{
  int total = 0;
  int shown = 0;
  int i;

  for (i = 0; i < MM_KFENCE_MAX_TRACK; i++)
    {
      FAR void *mem;
      size_t size;
      pid_t pid;
      char comm[MM_KFENCE_COMM_LEN];
      uint32_t age;
      uint8_t state;
      irqstate_t flags;

      flags = enter_critical_section();
      mem   = g_kfence_table[i].mem;
      size  = g_kfence_table[i].reqsize;
      pid   = g_kfence_table[i].pid;
      age   = g_kfence_table[i].age;
      state = g_kfence_table[i].state;
      strlcpy(comm, g_kfence_table[i].comm, MM_KFENCE_COMM_LEN);
      leave_critical_section(flags);

      if (state != MM_KFENCE_STATE_USED &&
          state != MM_KFENCE_STATE_QUARANTINED)
        {
          continue;
        }

      total++;
      if (shown < MM_KFENCE_OBJECTS_MAX)
        {
          syslog(LOG_ERR,
                 "KFENCE object: addr=%p size=%zu pid=%d comm=%s "
                 "state=%s age=%u\n",
                 mem, size, (int)pid, comm,
                 state == MM_KFENCE_STATE_USED ? "used" : "quarantined",
                 age);
          shown++;
        }
    }

  if (total > shown)
    {
      syslog(LOG_ERR, "KFENCE objects: ... and %d more\n",
             total - shown);
    }
  else
    {
      syslog(LOG_ERR, "KFENCE objects: %d live\n", total);
    }
}

int mm_kfence_counters(FAR unsigned int *tracked_total,
                       FAR unsigned int *overflow,
                       FAR unsigned int *uaf,
                       FAR unsigned int *doublefree)
{
  irqstate_t flags;

  flags = enter_critical_section();
  if (tracked_total != NULL)
    {
      *tracked_total = (unsigned int)g_kfence_total_tracked;
    }

  if (overflow != NULL)
    {
      *overflow = (unsigned int)g_kfence_n_overflow;
    }

  if (uaf != NULL)
    {
      *uaf = (unsigned int)g_kfence_n_uaf;
    }

  if (doublefree != NULL)
    {
      *doublefree = (unsigned int)g_kfence_n_doublefree;
    }

  leave_critical_section(flags);
  return 1;
}

int mm_kfence_report_last(FAR struct mm_kfence_last_s *out)
{
  irqstate_t flags;

  if (out == NULL)
    {
      return -EINVAL;
    }

  flags = enter_critical_section();
  *out = g_kfence_last;
  leave_critical_section(flags);
  return out->type != MM_KFENCE_REPORT_NONE;
}

int mm_kfence_perf_stats(FAR unsigned int *tracked_total,
                         FAR unsigned int *dropped,
                         FAR unsigned int *sampled_out,
                         FAR int *sample_n, FAR int *groups_max)
{
  irqstate_t flags = enter_critical_section();

  if (tracked_total != NULL)
    {
      *tracked_total = g_kfence_total_tracked;
    }

  if (dropped != NULL)
    {
      *dropped = g_kfence_dropped;
    }

  if (sampled_out != NULL)
    {
      *sampled_out = __atomic_load_n(&g_kfence_sampled_out,
                                     __ATOMIC_RELAXED);
    }

  leave_critical_section(flags);

  if (sample_n != NULL)
    {
      *sample_n = mm_kfence_interval();
    }

  if (groups_max != NULL)
    {
      *groups_max = KFENCE_GROUPS;
    }

  return 1;
}

unsigned int mm_kfence_report_seq(void)
{
  irqstate_t flags = enter_critical_section();
  unsigned int seq = g_kfence_rpt_seq;

  leave_critical_section(flags);
  return seq;
}

int mm_kfence_report_match(FAR void *mem, int type, unsigned int since_seq)
{
  irqstate_t flags;
  unsigned int count;
  unsigned int slot;
  int hits = 0;

  flags = enter_critical_section();
  count = g_kfence_rpt_seq - since_seq;
  if (count > MM_KFENCE_RPT_RING)
    {
      leave_critical_section(flags);
      return -EOVERFLOW;
    }

  while (count > 0)
    {
      slot = since_seq % MM_KFENCE_RPT_RING;
      if (g_kfence_rpt_mem[slot] == (uintptr_t)mem &&
          g_kfence_rpt_type[slot] == type)
        {
          hits++;
        }

      since_seq++;
      count--;
    }

  leave_critical_section(flags);
  return hits;
}

int mm_kfence_oom_stats(FAR unsigned int *oom_drained, FAR size_t *qbytes)
{
  irqstate_t flags = enter_critical_section();

  if (oom_drained != NULL)
    {
      *oom_drained = (unsigned int)g_kfence_oom_drained;
    }

  if (qbytes != NULL)
    {
      *qbytes = g_kfence_qbytes;
    }

  leave_critical_section(flags);
  return 1;
}

int mm_kfence_table_stats(FAR unsigned int *dropped,
                          FAR unsigned int *fp_fallback,
                          FAR unsigned int *fp_canary_only)
{
  irqstate_t flags = enter_critical_section();

  if (dropped != NULL)
    {
      *dropped = g_kfence_dropped;
    }

  if (fp_fallback != NULL)
    {
      *fp_fallback = g_kfence_fp_fallback;
    }

  if (fp_canary_only != NULL)
    {
      *fp_canary_only = g_kfence_fp_canary_only;
    }

  leave_critical_section(flags);
  return 1;
}

int mm_kfence_realloc_stats(FAR unsigned int *inplace,
                            FAR unsigned int *move,
                            FAR unsigned int *fail,
                            FAR unsigned int *untracked)
{
  if (inplace != NULL)
    {
      *inplace = __atomic_load_n(&g_kfence_realloc_inplace,
                                 __ATOMIC_RELAXED);
    }

  if (move != NULL)
    {
      *move = __atomic_load_n(&g_kfence_realloc_move, __ATOMIC_RELAXED);
    }

  if (fail != NULL)
    {
      *fail = __atomic_load_n(&g_kfence_realloc_fail, __ATOMIC_RELAXED);
    }

  if (untracked != NULL)
    {
      *untracked = __atomic_load_n(&g_kfence_realloc_untracked,
                                   __ATOMIC_RELAXED);
    }

  return 1;
}

int mm_kfence_is_tracked(FAR void *mem)
{
  irqstate_t flags;
  int idx;
  int tracked = 0;

  if (mem == NULL || mm_kfence_probe_absent(mem))
    {
      return 0;
    }

  flags = enter_critical_section();
  idx = mm_kfence_lookup(mem);
  if (idx >= 0 && g_kfence_table[idx].state == MM_KFENCE_STATE_USED)
    {
      tracked = 1;
    }

  leave_critical_section(flags);
  return tracked;
}

size_t mm_kfence_tracked_extra(void)
{
  return MM_KFENCE_CANARY_SIZE + sizeof(mmsize_t);
}

/* Deferred callbacks may overwrite the payload before mm_forcefree().
 * Retire the live record before the delay list writes its links.
 */

void mm_kfence_defer(FAR void *heap, FAR void *mem)
{
  irqstate_t flags;
  int idx;

  if (mm_kfence_probe_absent(mem))
    {
      return;
    }

  flags = enter_critical_section();
  idx = mm_kfence_lookup(mem);
  if (idx >= 0 && g_kfence_table[idx].heap == heap &&
      g_kfence_table[idx].state == MM_KFENCE_STATE_USED)
    {
      mm_kfence_retire(idx);
    }

  leave_critical_section(flags);
}

bool mm_kfence_realloc_begin(FAR void *heap, FAR void *oldmem,
                             size_t size,
                             FAR struct mm_kfence_realloc_ctx_s *ctx,
                             FAR size_t *effsize)
{
  struct mm_kfence_report_s report;
  bool have_report = false;
  bool invalid = false;
  irqstate_t flags;
  int idx;

  ctx->heap        = heap;
  ctx->oldmem      = oldmem;
  ctx->old_reqsize = 0;
  ctx->new_reqsize = size;
  ctx->slot        = -1;
  ctx->kind        = MM_KFENCE_REALLOC_UNTRACKED;
  *effsize         = size;

#ifdef CONFIG_MM_HEAP_MEMPOOL
  /* A mempool block was never tracked (mm_malloc returns it
   * before the sampling decision); leave the whole upstream
   * realloc, internal calls included, exactly as it is.
   */

  if (((FAR struct mm_heap_s *)heap)->mm_mpool != NULL &&
      mempool_multiple_alloc_size(
        ((FAR struct mm_heap_s *)heap)->mm_mpool, oldmem) >= 0)
    {
      ctx->kind = MM_KFENCE_REALLOC_MEMPOOL;
      return true;
    }
#endif

  if (mm_kfence_probe_absent(oldmem))
    {
      return true; /* Sampled out / dropped: inherit untracked */
    }

  flags = enter_critical_section();
  idx = mm_kfence_lookup(oldmem);
  if (idx < 0 || g_kfence_table[idx].state == MM_KFENCE_STATE_EMPTY ||
      g_kfence_table[idx].heap != heap)
    {
      /* No entry, or another heap's entry at this address;
       * untracked as far as this heap cares.
       */

      leave_critical_section(flags);
      return true;
    }

  if (g_kfence_table[idx].state == MM_KFENCE_STATE_QUARANTINED ||
      g_kfence_table[idx].state == MM_KFENCE_STATE_FREED)
    {
      /* Realloc of a freed block: report like a double free
       * and refuse, so the quarantined/freed chunk is never
       * handed back to the raw realloc logic.
       */

      mm_kfence_fill_report(&report, MM_KFENCE_REPORT_DOUBLEFREE,
                            oldmem, g_kfence_table[idx].reqsize, 0,
                            false, &g_kfence_table[idx]);
      have_report = true;
      invalid = true;
      ctx->kind = MM_KFENCE_REALLOC_INVALID;
      leave_critical_section(flags);
    }
  else if (g_kfence_table[idx].state != MM_KFENCE_STATE_USED)
    {
      /* MOVING should be unlinked and unfindable; seeing one
       * means a concurrent realloc of the same block (already
       * undefined behaviour).  Refuse rather than corrupt.
       */

      ctx->kind = MM_KFENCE_REALLOC_INVALID;
      leave_critical_section(flags);
      return false;
    }
  else if (g_kfence_table[idx].reqsize > (size_t)64 * 1024 * 1024)
    {
      /* Stale/corrupt entry (same sanity cap as the free hook):
       * retire it and treat the block as untracked rather than
       * reading a canary at a wild offset.
       */

      mm_kfence_retire(idx);
      leave_critical_section(flags);
      return true;
    }
  else
    {
      FAR struct mm_kfence_entry_s *e = &g_kfence_table[idx];
      int bad;

      ctx->old_reqsize = e->reqsize;

      /* Verify the old canary before the boundary moves, so a
       * pre-existing overflow is reported, not masked.  The
       * realloc still proceeds: the block remains tracked at
       * its new boundary.
       */

      bad = mm_kfence_verify((FAR unsigned char *)oldmem +
                             e->reqsize,
                             MM_KFENCE_CANARY_SIZE,
                             MM_KFENCE_CANARY_BYTE);
      if (bad >= 0)
        {
          mm_kfence_fill_report(&report,
                                MM_KFENCE_REPORT_OVERFLOW,
                                oldmem, e->reqsize,
                                e->reqsize + (size_t)bad, false, e);
          have_report = true;
        }

      if (size == 0)
        {
          /* realloc(p, 0): no canary at a zero boundary (it
           * would overwrite user byte 0).  Hold the slot in
           * MOVING like a tracked realloc; end() retires it on
           * success, so the returned minimum chunk is simply
           * untracked and a later free(p) is an ordinary free.
           */

          ctx->kind = MM_KFENCE_REALLOC_ZERO;
          *effsize = 0;
        }
      else if (size > (size_t)-1 - mm_kfence_tracked_extra())
        {
          /* Effective size would wrap: fail with the old block
           * and its entry completely untouched.
           */

          ctx->kind = MM_KFENCE_REALLOC_INVALID;
          leave_critical_section(flags);
          return false;
        }
      else
        {
          ctx->kind = MM_KFENCE_REALLOC_TRACKED;
          *effsize = size + mm_kfence_tracked_extra();
        }

      /* Hold the slot across the raw realloc: MOVING and
       * unlinked, so no lookup can find the old address (a
       * concurrent free/realloc of it is UB anyway) and commit
       * in end() is by slot, immune to address-reuse ABA.
       * The critical section is released before the raw
       * realloc runs; it is never held across it.
       */

      ctx->slot = idx;
      e->state = MM_KFENCE_STATE_MOVING;
      mm_kfence_hash_unlink(idx);
      leave_critical_section(flags);
    }

  if (have_report)
    {
      mm_kfence_print_report(&report, true);
    }

  return !invalid;
}

void mm_kfence_realloc_end(FAR struct mm_kfence_realloc_ctx_s *ctx,
                           FAR void *newmem)
{
  irqstate_t flags;
  int stale;

  if (ctx->kind == MM_KFENCE_REALLOC_MEMPOOL ||
      ctx->kind == MM_KFENCE_REALLOC_INVALID)
    {
      return; /* Upstream path untouched / never started */
    }

  if (ctx->kind == MM_KFENCE_REALLOC_UNTRACKED)
    {
      __atomic_fetch_add(&g_kfence_realloc_untracked, 1, __ATOMIC_RELAXED);

      /* Inherit untracked.  The result chunk may reuse an
       * address with a stale entry from a previous tracked
       * life; retire it so a later free is not reported as a
       * double free.  Keep the allocation count unchanged.
       */

      if (newmem != NULL && !mm_kfence_probe_absent(newmem))
        {
          flags = enter_critical_section();
          stale = mm_kfence_lookup(newmem);
          if (stale >= 0 &&
              g_kfence_table[stale].state != MM_KFENCE_STATE_MOVING)
            {
              mm_kfence_retire(stale);
            }

          leave_critical_section(flags);
        }

      return;
    }

  /* TRACKED or ZERO, slot held in MOVING. */

  if (newmem == NULL)
    {
      __atomic_fetch_add(&g_kfence_realloc_fail, 1, __ATOMIC_RELAXED);

      /* Rollback: raw realloc failure leaves the old chunk
       * untouched, so republish the entry exactly as it was.
       */

      flags = enter_critical_section();
      g_kfence_table[ctx->slot].mem   = ctx->oldmem;
      g_kfence_table[ctx->slot].state = MM_KFENCE_STATE_USED;
      mm_kfence_hash_link(ctx->slot);
      leave_critical_section(flags);
      return;
    }

  if (newmem == ctx->oldmem)
    {
      __atomic_fetch_add(&g_kfence_realloc_inplace, 1, __ATOMIC_RELAXED);
    }
  else
    {
      __atomic_fetch_add(&g_kfence_realloc_move, 1, __ATOMIC_RELAXED);
    }

  if (ctx->kind == MM_KFENCE_REALLOC_ZERO)
    {
      flags = enter_critical_section();
      mm_kfence_retire(ctx->slot);
      leave_critical_section(flags);
      return;
    }

  /* Success.  Clear only the old-canary bytes that now fall
   * inside the new user area (grow case; they arrived via the
   * raw copy or stayed in place), then write the canary at
   * the new boundary.  The old canary location beyond the new
   * boundary is never touched: after a shrink it may already
   * be free-chunk metadata or another block's data.  The
   * block is caller-owned and the entry is still unlinked, so
   * this runs outside the critical section.
   */

  if (ctx->new_reqsize > ctx->old_reqsize)
    {
      size_t clear = ctx->new_reqsize - ctx->old_reqsize;

      if (clear > MM_KFENCE_CANARY_SIZE)
        {
          clear = MM_KFENCE_CANARY_SIZE;
        }

      memset((FAR char *)newmem + ctx->old_reqsize, 0, clear);
    }

  memset((FAR char *)newmem + ctx->new_reqsize,
         MM_KFENCE_CANARY_BYTE, MM_KFENCE_CANARY_SIZE);

  flags = enter_critical_section();

  /* A stale entry may sit at the result address (previous
   * tracked life of this chunk, retained for double-free
   * detection).  Retire it before republishing our slot, so
   * the one-entry-per-address invariant holds.  Commit is by
   * slot: whatever now lives at the old address is not ours
   * to touch.
   */

  stale = mm_kfence_lookup(newmem);
  if (stale >= 0 && stale != ctx->slot &&
      g_kfence_table[stale].state != MM_KFENCE_STATE_MOVING)
    {
      mm_kfence_retire(stale);
    }

  g_kfence_table[ctx->slot].mem     = newmem;
  g_kfence_table[ctx->slot].reqsize = ctx->new_reqsize;
  g_kfence_table[ctx->slot].age     = ++g_kfence_clock;
  g_kfence_table[ctx->slot].state   = MM_KFENCE_STATE_USED;
  mm_kfence_hash_link(ctx->slot);
  leave_critical_section(flags);
}

bool mm_kfence_malloc_size(FAR void *heap, FAR void *mem,
                           FAR size_t *out)
{
  irqstate_t flags;
  int idx;
  bool found = false;

  if (mem == NULL || mm_kfence_probe_absent(mem))
    {
      return false;
    }

  flags = enter_critical_section();
  idx = mm_kfence_lookup(mem);
  if (idx >= 0 && g_kfence_table[idx].heap == heap &&
      g_kfence_table[idx].state == MM_KFENCE_STATE_USED)
    {
      *out = g_kfence_table[idx].reqsize;
      found = true;
    }

  leave_critical_section(flags);
  return found;
}

#ifdef CONFIG_MM_KFENCE_LEAK
void mm_kfence_loss_counters(FAR uint32_t *dropped, FAR uint32_t *sampled)
{
  *dropped = g_kfence_dropped;
  *sampled = __atomic_load_n(&g_kfence_sampled_out, __ATOMIC_RELAXED);
}

FAR const struct mm_kfence_entry_s *mm_kfence_entries(void)
{
  return g_kfence_table;
}

FAR const struct mm_kfence_entry_s *mm_kfence_entry(FAR void *mem)
{
  int idx = mm_kfence_lookup(mem);

  return idx < 0 ? NULL : &g_kfence_table[idx];
}
#endif
