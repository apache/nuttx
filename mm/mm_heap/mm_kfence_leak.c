/****************************************************************************
 * mm/mm_heap/mm_kfence_leak.c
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

#include <string.h>
#include <syslog.h>

#include <nuttx/clock.h>
#include <nuttx/irq.h>
#include <nuttx/mm/kfence.h>
#include <nuttx/mutex.h>
#include <nuttx/sched.h>

#include "mm_heap/mm_kfence.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* These weights are heuristics, not calibrated probabilities. */

#define MM_KFENCE_LEAK_W_AGE      20
#define MM_KFENCE_LEAK_W_COUNT    30
#define MM_KFENCE_LEAK_W_BYTES    20
#define MM_KFENCE_LEAK_W_EXITED   30
#define MM_KFENCE_LEAK_W_STREAK   20
#define MM_KFENCE_LEAK_THRESHOLD  60
#define MM_KFENCE_LEAK_AGE_MS     2000
#define MM_KFENCE_LEAK_SHOW_MAX   5
#define MM_KFENCE_LEAK_GROUPS_MAX 128

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct mm_kfence_leak_snap_s
{
  pid_t    pid;
  char     comm[MM_KFENCE_COMM_LEN];
  uint32_t site;       /* Call-site hash of alloc_bt */
  FAR void *site_pc;   /* Return address for symbolization */
  size_t   reqsize;
  uint32_t time_ms;
  uint32_t seq;
  FAR void *mem;
};

struct mm_kfence_leak_group_s
{
  pid_t    pid;
  char     comm[MM_KFENCE_COMM_LEN];
  uint32_t site;
  FAR void *site_pc;
  uint32_t count;
  uint64_t bytes;
  uint32_t oldest_ms;
  int      score;
  int      feat_age;
  int      feat_count;
  int      feat_bytes;
  int      feat_exited;
  int      feat_streak;
  uint32_t growth_streak;
  bool     warned;
  bool     pending;
  FAR void *rep_mem;
  size_t   rep_size;
  uint32_t rep_seq;
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* Serialize controllers, never hold this mutex on allocator paths. */

static mutex_t g_kfence_leak_lock = NXMUTEX_INITIALIZER;
static bool     g_kfence_leak_active;
static uint32_t g_kfence_leak_epoch;
static int      g_kfence_leak_pid_filter = -1;

/* Previous-scan group table (growth baseline) and warned set,
 * kept across scans of one epoch.  Static: scan must not
 * allocate (its own allocations would be tracked and scored).
 */

static struct mm_kfence_leak_group_s
  g_kfence_leak_prev[MM_KFENCE_LEAK_GROUPS_MAX];
static int g_kfence_leak_prev_n;
static struct mm_kfence_leak_snap_s
  g_kfence_leak_snap[MM_KFENCE_MAX_TRACK];
static struct mm_kfence_leak_group_s
  g_kfence_leak_groups[MM_KFENCE_LEAK_GROUPS_MAX];

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static uint32_t mm_kfence_leak_now_ms(void)
{
  return (uint32_t)((uint64_t)clock_systime_ticks() *
                    USEC_PER_TICK / 1000);
}

static uint32_t
mm_kfence_leak_site(FAR const struct mm_kfence_entry_s *entry,
                    FAR void **pc)
{
  uint32_t h = 2166136261u;
  int first = entry->leak_frame;
  int i;

  /* Hash the API frame and its caller, not the outer loop.  The latter
   * of these two addresses identifies the allocation in the common
   * malloc path.  Both GROUP and WARN use this one saved address.
   */

  *pc = entry->alloc_bt[first];
  for (i = first; i <= first + 1 && i < MM_KFENCE_BT_DEPTH; i++)
    {
      uintptr_t v = (uintptr_t)entry->alloc_bt[i];

      h = (h ^ (uint32_t)v) * 16777619u;
      h = (h ^ (uint32_t)(v >> 16)) * 16777619u;
      if (v != 0)
        {
          *pc = entry->alloc_bt[i];
        }
    }

  return h;
}

/* Recheck the representative instead of copying every stack into the
 * snapshot.  A changed sequence also rejects reuse at the same site.
 * Copy the addresses under the lock and format them after releasing it.
 */

static void
mm_kfence_leak_rep_bt(FAR const struct mm_kfence_leak_group_s *g,
                      uint32_t epoch, FAR char *buf, size_t bufsize)
{
  FAR const struct mm_kfence_entry_s *e;
  FAR void *bt[MM_KFENCE_BT_DEPTH];
  FAR void *pc;
  irqstate_t flags;

  memset(bt, 0, sizeof(bt));
  flags = enter_critical_section();
  e = mm_kfence_entry(g->rep_mem);
  if (e != NULL && e->state == MM_KFENCE_STATE_USED &&
      e->pid == g->pid && e->reqsize == g->rep_size &&
      e->leak_epoch == epoch && e->age == g->rep_seq &&
      mm_kfence_leak_site(e, &pc) == g->site)
    {
      memcpy(bt, e->alloc_bt, sizeof(bt));
    }

  leave_critical_section(flags);
  mm_kfence_format_bt(buf, bufsize, bt);
}

static FAR struct mm_kfence_leak_group_s *
mm_kfence_leak_find(FAR struct mm_kfence_leak_group_s *groups, int n,
                    pid_t pid, uint32_t site)
{
  int i;

  for (i = 0; i < n; i++)
    {
      if (groups[i].pid == pid && groups[i].site == site)
        {
          return &groups[i];
        }
    }

  return NULL;
}

/* Count an overflow key only on its first occurrence in the snapshot. */

static bool mm_kfence_leak_first(int index)
{
  FAR const struct mm_kfence_leak_snap_s *sn = &g_kfence_leak_snap[index];
  int i;

  for (i = 0; i < index; i++)
    {
      if (g_kfence_leak_snap[i].pid == sn->pid &&
          g_kfence_leak_snap[i].site == sn->site)
        {
          return false;
        }
    }

  return true;
}

static void mm_kfence_scan(void)
{
  FAR const struct mm_kfence_entry_s *table;
  irqstate_t flags;
  uint32_t epoch;
  int pid_filter;
  int nsnap = 0;
  int nstock = 0;
  int nmoving = 0;
  int nquar_freed = 0;
  int nbig = 0;
  int nother_pid = 0;
  int ngroups = 0;
  int pass;
  int i;
  uint32_t now_ms;
  int nwarn = 0;
  int nsuppressed = 0;
  int nshown = 0;
  int ndeferred = 0;
  int ngroups_overflow = 0;
  int noverflow_objects = 0;

  flags = enter_critical_section();
  if (!g_kfence_leak_active)
    {
      leave_critical_section(flags);
      syslog(LOG_ERR,
             "KFENCE LEAK scan: no active epoch "
             "(run kfence leak start first)\n");
      return;
    }

  now_ms = mm_kfence_leak_now_ms();
  table = mm_kfence_entries();
  epoch = g_kfence_leak_epoch;
  pid_filter = g_kfence_leak_pid_filter;

  /* Snapshot only; no printing or aggregation under the lock. */

  for (i = 0; i < MM_KFENCE_MAX_TRACK; i++)
    {
      FAR const struct mm_kfence_entry_s *e = &table[i];
      FAR struct mm_kfence_leak_snap_s *sn;

      if (e->state == MM_KFENCE_STATE_MOVING)
        {
          nmoving++;
          continue;
        }

      if (e->state == MM_KFENCE_STATE_QUARANTINED ||
          e->state == MM_KFENCE_STATE_FREED)
        {
          nquar_freed++;
          continue;
        }

      if (e->state != MM_KFENCE_STATE_USED)
        {
          continue;
        }

      if (e->leak_epoch != epoch)
        {
          nstock++;
          continue;
        }

      if (e->reqsize > MM_KFENCE_QUARANTINE_MAXSIZE)
        {
          nbig++;
          continue;
        }

      if (pid_filter >= 0 && (int)e->pid != pid_filter)
        {
          nother_pid++;
          continue;
        }

      sn = &g_kfence_leak_snap[nsnap++];
      sn->pid = e->pid;
      strlcpy(sn->comm, e->comm, MM_KFENCE_COMM_LEN);
      sn->site = mm_kfence_leak_site(e, &sn->site_pc);
      sn->reqsize = e->reqsize;
      sn->time_ms = e->leak_time_ms;
      sn->seq = e->age;
      sn->mem = e->mem;
    }

  leave_critical_section(flags);

  /* Admit surviving groups first so that a new key in a low snapshot
   * slot cannot displace a growth baseline or a pending warning.
   */

  for (pass = 0; pass < 2; pass++)
    {
      for (i = 0; i < nsnap; i++)
        {
          FAR const struct mm_kfence_leak_snap_s *sn;
          FAR struct mm_kfence_leak_group_s *g;

          sn = &g_kfence_leak_snap[i];
          g = mm_kfence_leak_find(g_kfence_leak_prev,
                                  g_kfence_leak_prev_n, sn->pid, sn->site);
          if ((pass == 0) != (g != NULL))
            {
              continue;
            }

          g = mm_kfence_leak_find(g_kfence_leak_groups, ngroups,
                                  sn->pid, sn->site);
          if (g == NULL)
            {
              if (ngroups >= MM_KFENCE_LEAK_GROUPS_MAX)
                {
                  noverflow_objects++;
                  if (mm_kfence_leak_first(i))
                    {
                      ngroups_overflow++;
                    }

                  continue;
                }

              g = &g_kfence_leak_groups[ngroups++];
              memset(g, 0, sizeof(*g));
              g->pid = sn->pid;
              strlcpy(g->comm, sn->comm, MM_KFENCE_COMM_LEN);
              g->site = sn->site;
              g->site_pc = sn->site_pc;
            }

          /* Select the oldest object, using tracking order to break
           * ties between allocations in the same millisecond.
           */

          if (g->count == 0 || sn->time_ms < g->oldest_ms ||
              (sn->time_ms == g->oldest_ms && sn->seq < g->rep_seq))
            {
              g->oldest_ms = sn->time_ms;
              g->rep_mem = sn->mem;
              g->rep_size = sn->reqsize;
              g->rep_seq = sn->seq;
            }

          g->count++;
          g->bytes += sn->reqsize;
        }
    }

  /* Score each group against the previous scan. */

  for (i = 0; i < ngroups; i++)
    {
      FAR struct mm_kfence_leak_group_s *g = &g_kfence_leak_groups[i];
      FAR const struct mm_kfence_leak_group_s *prev;

      prev = mm_kfence_leak_find(g_kfence_leak_prev, g_kfence_leak_prev_n,
                                 g->pid, g->site);
      g->feat_age =
        (now_ms - g->oldest_ms > MM_KFENCE_LEAK_AGE_MS) ? 1 : 0;
      g->feat_exited =
        (g->pid >= 0 && nxsched_get_tcb(g->pid) == NULL) ? 1 : 0;

      if (prev != NULL && g->count > prev->count)
        {
          g->feat_count = 1;
          g->growth_streak = prev->growth_streak + 1;
          g->feat_streak = g->growth_streak >= 2;
        }

      if (prev != NULL && g->bytes > prev->bytes)
        {
          /* Correlation guard: byte growth fully explained by
           * more objects at the previous average size does not
           * earn the bytes weight on top of the count weight.
           */

          uint64_t predicted = prev->bytes;

          if (prev->count > 0 && g->count > prev->count)
            {
              predicted += (prev->bytes / prev->count) *
                           (g->count - prev->count);
            }

          if (g->bytes > predicted ||
              (prev->count > 0 &&
               g->bytes / g->count > prev->bytes / prev->count))
            {
              g->feat_bytes = 1;
            }
        }

      g->score = MM_KFENCE_LEAK_W_AGE * g->feat_age +
                 MM_KFENCE_LEAK_W_COUNT * g->feat_count +
                 MM_KFENCE_LEAK_W_BYTES * g->feat_bytes +
                 MM_KFENCE_LEAK_W_EXITED * g->feat_exited +
                 MM_KFENCE_LEAK_W_STREAK * g->feat_streak;
      g->warned = (prev != NULL && prev->warned);

      /* GROUP reports the current score before any deferred warning. */

      syslog(LOG_ERR,
             "KFENCE LEAK GROUP pid=%d comm=%s site=%p "
             "objects=%u bytes=%llu age_ms=%u score=%d "
             "(T=%d N=%d B=%d E=%d S=%d) rep_addr=%p rep_size=%zu\n",
             (int)g->pid, g->comm, g->site_pc, g->count,
             (unsigned long long)g->bytes,
             (unsigned)(now_ms - g->oldest_ms), g->score,
             g->feat_age, g->feat_count, g->feat_bytes,
             g->feat_exited, g->feat_streak, g->rep_mem, g->rep_size);

      /* Carry the higher score and its reasons together.  The current
       * count and bytes remain the baseline for the next scan.
       */

      if (prev != NULL && prev->pending && prev->score > g->score)
        {
          g->score = prev->score;
          g->feat_age = prev->feat_age;
          g->feat_count = prev->feat_count;
          g->feat_bytes = prev->feat_bytes;
          g->feat_exited = prev->feat_exited;
          g->feat_streak = prev->feat_streak;
        }
    }

  /* Print warnings, highest score first, at most SHOW_MAX. */

  for (; ; )
    {
      FAR struct mm_kfence_leak_group_s *g;
      int best = -1;

      for (i = 0; i < ngroups; i++)
        {
          if (g_kfence_leak_groups[i].score >
                MM_KFENCE_LEAK_THRESHOLD &&
              g_kfence_leak_groups[i].score > 0 &&
              (best < 0 ||
               g_kfence_leak_groups[i].score >
                 g_kfence_leak_groups[best].score))
            {
              best = i;
            }
        }

      if (best < 0)
        {
          break;
        }

      g = &g_kfence_leak_groups[best];

      nwarn++;
      if (g->warned)
        {
          nsuppressed++;
        }
      else if (nshown < MM_KFENCE_LEAK_SHOW_MAX)
        {
          char btbuf[MM_KFENCE_BT_DEPTH * 19 + 2];

          mm_kfence_leak_rep_bt(g, epoch, btbuf, sizeof(btbuf));
          syslog(LOG_ERR,
                 "KFENCE LEAK WARN pid=%d comm=%s site=%p "
                 "objects=%u bytes=%llu score=%d "
                 "(age=%d count_growth=%d bytes_growth=%d "
                 "task_exited=%d sustained=%d) "
                 "rep_addr=%p rep_size=%zu rep_alloc_bt=%s possible leak, "
                 "score explains warning only\n",
                 (int)g->pid, g->comm, g->site_pc,
                 g->count, (unsigned long long)g->bytes,
                 g->score, g->feat_age, g->feat_count,
                 g->feat_bytes, g->feat_exited, g->feat_streak,
                 g->rep_mem, g->rep_size, btbuf);
          nshown++;
          g->warned = true;
        }
      else
        {
          ndeferred++;
          g->pending = true;
        }

      g->score = -g->score; /* Mark processed for this scan. */
    }

  for (i = 0; i < ngroups; i++)
    {
      if (g_kfence_leak_groups[i].score < 0)
        {
          g_kfence_leak_groups[i].score =
            -g_kfence_leak_groups[i].score;
        }
    }

  syslog(LOG_ERR,
         "KFENCE LEAK scan epoch=%u scored_objects=%d groups=%d "
         "warnings=%d shown=%d suppressed_repeat=%d "
         "deferred=%d groups_overflow=%d overflow_objects=%d "
         "excluded stock=%d moving=%d quarantined_freed=%d "
         "big=%d other_pid=%d\n",
         epoch, nsnap, ngroups, nwarn, nshown, nsuppressed,
         ndeferred, ngroups_overflow, noverflow_objects,
         nstock, nmoving, nquar_freed, nbig, nother_pid);

  /* This scan becomes the growth baseline for the next. */

  memcpy(g_kfence_leak_prev, g_kfence_leak_groups,
         sizeof(g_kfence_leak_groups[0]) * ngroups);
  g_kfence_leak_prev_n = ngroups;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/* Called with interrupts disabled when publishing a new allocation. */

void mm_kfence_leak_record(FAR struct mm_kfence_entry_s *entry,
                            FAR void *caller)
{
  int i;

  /* Tail calls and inlining change the number of internal frames.
   * Locate the return PC saved at the heap API boundary instead of
   * assuming a fixed build.  If the unwinder omitted the PC, keep the
   * SIM debug layout as a best-effort fallback.
   */

  entry->leak_frame = 2;
  if (caller != NULL && g_kfence_leak_active)
    {
      for (i = 0; i < MM_KFENCE_BT_DEPTH && entry->alloc_bt[i]; i++)
        {
          if (entry->alloc_bt[i] == caller)
            {
              entry->leak_frame = i;
              break;
            }
        }
    }

  entry->leak_epoch = g_kfence_leak_active ? g_kfence_leak_epoch : 0;
  entry->leak_gen++;
  entry->leak_time_ms = mm_kfence_leak_now_ms();
}

void mm_kfence_leak_start(int pid_filter)
{
  irqstate_t flags;

  if (nxmutex_lock(&g_kfence_leak_lock) < 0)
    {
      return;
    }

  flags = enter_critical_section();

  g_kfence_leak_epoch++;
  if (g_kfence_leak_epoch == 0)
    {
      g_kfence_leak_epoch = 1;
    }

  g_kfence_leak_active = true;
  g_kfence_leak_pid_filter = pid_filter;
  g_kfence_leak_prev_n = 0;
  leave_critical_section(flags);

  syslog(LOG_ERR,
         "KFENCE LEAK start epoch=%u pid_filter=%d "
         "(only allocations tracked from now are scored)\n",
         g_kfence_leak_epoch, pid_filter);
  nxmutex_unlock(&g_kfence_leak_lock);
}

void mm_kfence_leak_stop(void)
{
  irqstate_t flags;

  if (nxmutex_lock(&g_kfence_leak_lock) < 0)
    {
      return;
    }

  flags = enter_critical_section();

  g_kfence_leak_active = false;
  g_kfence_leak_pid_filter = -1;
  g_kfence_leak_prev_n = 0;
  leave_critical_section(flags);
  syslog(LOG_ERR, "KFENCE LEAK stop\n");
  nxmutex_unlock(&g_kfence_leak_lock);
}

void mm_kfence_leak_scan(void)
{
  if (nxmutex_lock(&g_kfence_leak_lock) == 0)
    {
      mm_kfence_scan();
      nxmutex_unlock(&g_kfence_leak_lock);
    }
}
