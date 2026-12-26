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

#include <errno.h>
#include <string.h>
#include <syslog.h>
#include <time.h>

#include <nuttx/clock.h>
#include <nuttx/irq.h>
#include <nuttx/mm/kfence.h>
#include <nuttx/mutex.h>
#include <nuttx/sched.h>

#include "mm_heap/mm_kfence.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define MM_KFENCE_LEAK_SHOW_MAX   5
#define MM_KFENCE_LEAK_GROUPS_MAX CONFIG_MM_KFENCE_LEAK_GROUPS_MAX

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct mm_kfence_leak_snap_s
{
  FAR void *mem;
  FAR void *site_pc;
  char     comm[MM_KFENCE_COMM_LEN];
  pid_t    pid;
  uint32_t site;
  uint32_t reqsize;
  uint32_t time_ms;
  uint32_t seq;
  uint32_t task_id;
};

#if MM_KFENCE_QUARANTINE_MAXSIZE > UINT32_MAX
#  error "Snapshot size must fit in 32 bits"
#endif

struct mm_kfence_leak_group_s
{
  pid_t    pid;
  char     comm[MM_KFENCE_COMM_LEN];
  uint32_t site;
  FAR void *site_pc;
  uint32_t task_id;
  uint32_t count;
  uint64_t bytes;
  uint32_t oldest_ms;
  int      score;
  int      current_score;
  int      feat_age;
  int      feat_count;
  int      feat_bytes;
  int      feat_exited;
  int      feat_streak;
  uint32_t growth_streak;
  bool     warned;
  bool     pending;
  uint8_t  current_feats;
  uint32_t pending_since;
  uint32_t first_over_seq;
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
static bool     g_kfence_leak_verbose;
static uint32_t g_kfence_leak_epoch;
static uint32_t g_kfence_leak_dropped0;
static uint32_t g_kfence_leak_sampled0;
static int      g_kfence_leak_pid_filter = -1;
static int g_kfence_weights[5] =
{
  CONFIG_MM_KFENCE_LEAK_W_AGE,
  CONFIG_MM_KFENCE_LEAK_W_COUNT,
  CONFIG_MM_KFENCE_LEAK_W_BYTES,
  CONFIG_MM_KFENCE_LEAK_W_EXITED,
  CONFIG_MM_KFENCE_LEAK_W_STREAK
};

/* Previous-scan group table (growth baseline) and warned set,
 * kept across scans of one epoch.  Static: scan must not
 * allocate (its own allocations would be tracked and scored).
 */

static struct mm_kfence_leak_group_s
  g_kfence_leak_prev[MM_KFENCE_LEAK_GROUPS_MAX];
static int g_kfence_leak_prev_n;
static uint32_t g_kfence_leak_scan_seq;
static int g_kfence_leak_shown_pending;
static int g_kfence_leak_shown_new;
static int g_kfence_leak_deferred;
static int g_kfence_leak_max_wait;
static int g_kfence_leak_last_suppressed;
static int g_kfence_leak_last_big;
static uint64_t g_kfence_leak_last_big_bytes;
static struct mm_kfence_leak_snap_s
  g_kfence_leak_snap[CONFIG_MM_KFENCE_LEAK_SNAP_MAX];
static struct mm_kfence_leak_group_s
  g_kfence_leak_groups[MM_KFENCE_LEAK_GROUPS_MAX];

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static int mm_kfence_leak_feature_mask(
    FAR const struct mm_kfence_leak_group_s *g)
{
  return (g->feat_age ? 1 : 0) | (g->feat_count ? 2 : 0) |
         (g->feat_bytes ? 4 : 0) | (g->feat_exited ? 8 : 0) |
         (g->feat_streak ? 16 : 0);
}

static uint32_t mm_kfence_leak_now_ms(void)
{
  return (uint32_t)((uint64_t)clock_systime_ticks() *
                    USEC_PER_TICK / 1000);
}

/* Interval differences use unsigned arithmetic.  Resolution is limited
 * to the system tick on targets without a finer monotonic clock.
 */

static uint32_t mm_kfence_now_us(void)
{
  struct timespec ts;

  clock_systime_timespec(&ts);
  return (uint32_t)((uint64_t)ts.tv_sec * 1000000 + ts.tv_nsec / 1000);
}

/* Order timestamps across a wrap for distances below 2^31 ms. */

static bool mm_kfence_ms_before(uint32_t a, uint32_t b)
{
  return (int32_t)(a - b) < 0;
}

/* Distinguish most recycled PIDs.  Hash collisions and reuse of the same
 * TCB address, start PC and PID remain possible.  Zero means unknown.
 * Call with preemption disabled so the TCB cannot be reclaimed.
 */

static uint32_t mm_kfence_task_token(FAR struct tcb_s *tcb)
{
  uint32_t h;

  if (tcb == NULL)
    {
      return 0;
    }

  h = (uint32_t)(uintptr_t)tcb;
  h ^= (uint32_t)((uintptr_t)tcb >> 16);
  h = h * 2654435761u;
  h ^= (uint32_t)(uintptr_t)tcb->start;
  h ^= (uint32_t)((uintptr_t)tcb->start >> 16);
  h = h * 2654435761u;
  h ^= (uint32_t)tcb->pid + 0x9e3779b9u;
  h ^= h >> 13;
  h *= 0x5bd1e995u;
  h ^= h >> 15;
  return h != 0 ? h : 1;
}

static bool mm_kfence_task_exited(pid_t pid, uint32_t task_id)
{
  FAR struct tcb_s *tcb;
  irqstate_t flags;
  bool exited;

  if (pid < 0)
    {
      return false;
    }

  flags = enter_critical_section();
  tcb = nxsched_get_tcb(pid);
  exited = tcb == NULL ||
           (task_id != 0 && mm_kfence_task_token(tcb) != task_id);
  leave_critical_section(flags);
  return exited;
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

static int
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
      e->leak_task_id == g->task_id && e->leak_epoch == epoch &&
      e->age == g->rep_seq &&
      mm_kfence_leak_site(e, &pc) == g->site)
    {
      memcpy(bt, e->alloc_bt, sizeof(bt));
    }

  leave_critical_section(flags);
  return mm_kfence_format_bt(buf, bufsize, bt);
}

static FAR struct mm_kfence_leak_group_s *
mm_kfence_leak_find(FAR struct mm_kfence_leak_group_s *groups, int n,
                    pid_t pid, uint32_t task_id, uint32_t site)
{
  int i;

  for (i = 0; i < n; i++)
    {
      if (groups[i].pid == pid && groups[i].task_id == task_id &&
          groups[i].site == site)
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
          g_kfence_leak_snap[i].task_id == sn->task_id &&
          g_kfence_leak_snap[i].site == sn->site)
        {
          return false;
        }
    }

  return true;
}

/* Previously deferred groups go first, oldest first.  Rank equal waits
 * and new groups by score.  A group absent for a scan loses its history.
 */

static bool
mm_kfence_priority(FAR const struct mm_kfence_leak_group_s *g,
                   FAR const struct mm_kfence_leak_group_s *other)
{
  if (g->pending != other->pending)
    {
      return g->pending;
    }

  if (g->pending && g->pending_since != other->pending_since)
    {
      return (int32_t)(g->pending_since - other->pending_since) < 0;
    }

  return g->score > other->score;
}

static int mm_kfence_scan(void)
{
  FAR const struct mm_kfence_entry_s *table;
  irqstate_t flags;
  uint32_t epoch;
  uint32_t dropped;
  uint32_t sampled;
  bool partial;
  int pid_filter;
  int nsnap = 0;
  int nsnap_overflow = 0;
  int nstock = 0;
  int nmoving = 0;
  int nquar_freed = 0;
  uint64_t nbig_bytes = 0;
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
  int shown_pending = 0;
  int shown_new = 0;
  int max_wait = 0;
  uint32_t scan_seq;
  uint32_t start;
  uint32_t snapshot;
  uint32_t aggregate;
  uint32_t printed;

  flags = enter_critical_section();
  start = mm_kfence_now_us();
  if (!g_kfence_leak_active)
    {
      leave_critical_section(flags);
      syslog(LOG_ERR,
             "KFENCE LEAK scan: no active epoch "
             "(run kfence leak start first)\n");
      return -ENOENT;
    }

  now_ms = mm_kfence_leak_now_ms();
  table = mm_kfence_entries();
  epoch = g_kfence_leak_epoch;
  scan_seq = ++g_kfence_leak_scan_seq;
  pid_filter = g_kfence_leak_pid_filter;
  mm_kfence_loss_counters(&dropped, &sampled);
  dropped -= g_kfence_leak_dropped0;
  sampled -= g_kfence_leak_sampled0;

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
          nbig_bytes += e->reqsize;
          continue;
        }

      if (pid_filter >= 0 && (int)e->pid != pid_filter)
        {
          nother_pid++;
          continue;
        }

      /* Continue counting eligible objects after the snapshot fills. */

      if (nsnap >= CONFIG_MM_KFENCE_LEAK_SNAP_MAX)
        {
          nsnap_overflow++;
          continue;
        }

      sn = &g_kfence_leak_snap[nsnap++];
      sn->pid = e->pid;
      sn->task_id = e->leak_task_id;
      strlcpy(sn->comm, e->comm, MM_KFENCE_COMM_LEN);
      sn->site = mm_kfence_leak_site(e, &sn->site_pc);
      sn->reqsize = (uint32_t)e->reqsize;
      sn->time_ms = e->leak_time_ms;
      sn->seq = e->age;
      sn->mem = e->mem;
    }

  snapshot = mm_kfence_now_us();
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
                                  g_kfence_leak_prev_n, sn->pid,
                                  sn->task_id, sn->site);
          if ((pass == 0) != (g != NULL))
            {
              continue;
            }

          g = mm_kfence_leak_find(g_kfence_leak_groups, ngroups,
                                  sn->pid, sn->task_id, sn->site);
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
              g->task_id = sn->task_id;
              strlcpy(g->comm, sn->comm, MM_KFENCE_COMM_LEN);
              g->site = sn->site;
              g->site_pc = sn->site_pc;
            }

          /* Select the oldest object, using tracking order to break
           * ties between allocations in the same millisecond.
           */

          if (g->count == 0 ||
              mm_kfence_ms_before(sn->time_ms, g->oldest_ms) ||
              (sn->time_ms == g->oldest_ms &&
               (int32_t)(sn->seq - g->rep_seq) < 0))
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
                                 g->pid, g->task_id, g->site);
      g->feat_age =
        (now_ms - g->oldest_ms > CONFIG_MM_KFENCE_LEAK_AGE_MS) ? 1 : 0;
      g->feat_exited = mm_kfence_task_exited(g->pid, g->task_id);

      if (prev != NULL && g->count > prev->count)
        {
          g->feat_count = 1;
          g->growth_streak = prev->growth_streak + 1;
          g->feat_streak = g->growth_streak >= 2;
        }

      /* Require both total and mean size to grow.  Cross multiplication
       * keeps fractional means exact.  Both products fit in 64 bits.
       */

      if (prev != NULL && g->bytes > prev->bytes &&
          g->bytes * prev->count > prev->bytes * g->count)
        {
          g->feat_bytes = 1;
        }

      g->score = g_kfence_weights[0] * g->feat_age +
                 g_kfence_weights[1] * g->feat_count +
                 g_kfence_weights[2] * g->feat_bytes +
                 g_kfence_weights[3] * g->feat_exited +
                 g_kfence_weights[4] * g->feat_streak;

      /* Keep this scan's observation before pending display evidence
       * restores the earlier score and its features.
       */

      g->current_score = g->score;
      g->current_feats = mm_kfence_leak_feature_mask(g);
      if (prev != NULL)
        {
          g->first_over_seq = prev->first_over_seq;
          g->warned = prev->warned;
          g->pending = prev->pending;
          g->pending_since = prev->pending_since;
        }

      if (g->first_over_seq == 0 &&
          g->score > CONFIG_MM_KFENCE_LEAK_THRESHOLD)
        {
          g->first_over_seq = scan_seq;
        }
    }

  aggregate = mm_kfence_now_us();

  /* Report the current score before restoring any deferred warning. */

  for (i = 0; i < ngroups; i++)
    {
      FAR struct mm_kfence_leak_group_s *g = &g_kfence_leak_groups[i];
      FAR const struct mm_kfence_leak_group_s *prev;

      if (g_kfence_leak_verbose)
        {
          syslog(LOG_ERR,
                 "KFENCE LEAK GROUP pid=%d comm=%s site=%p "
                 "objects=%u bytes=%llu age_ms=%u score=%d "
                 "(T=%d N=%d B=%d E=%d S=%d) first_over_scan=%u "
                 "rep_addr=%p rep_size=%zu\n",
                 (int)g->pid, g->comm, g->site_pc, g->count,
                 (unsigned long long)g->bytes,
                 (unsigned)(now_ms - g->oldest_ms), g->score,
                 g->feat_age, g->feat_count, g->feat_bytes,
                 g->feat_exited, g->feat_streak, g->first_over_seq,
                 g->rep_mem, g->rep_size);
        }

      if (!g->pending)
        {
          continue;
        }

      prev = mm_kfence_leak_find(g_kfence_leak_prev, g_kfence_leak_prev_n,
                                 g->pid, g->task_id, g->site);

      /* Carry the higher score and its reasons together.  The current
       * count and bytes remain the baseline for the next scan.
       */

      if (prev != NULL && prev->score > g->score)
        {
          g->score = prev->score;
          g->feat_age = prev->feat_age;
          g->feat_count = prev->feat_count;
          g->feat_bytes = prev->feat_bytes;
          g->feat_exited = prev->feat_exited;
          g->feat_streak = prev->feat_streak;
        }
    }

  /* Present at most SHOW_MAX warnings per scan. */

  for (; ; )
    {
      FAR struct mm_kfence_leak_group_s *g;
      int best = -1;

      for (i = 0; i < ngroups; i++)
        {
          g = &g_kfence_leak_groups[i];
          if (g->score > CONFIG_MM_KFENCE_LEAK_THRESHOLD &&
              (best < 0 ||
               mm_kfence_priority(g, &g_kfence_leak_groups[best])))
            {
              best = i;
            }
        }

      if (best < 0)
        {
          break;
        }

      g = &g_kfence_leak_groups[best];
      if (g->pending)
        {
          int wait = (int)(scan_seq - g->pending_since);

          if (wait > max_wait)
            {
              max_wait = wait;
            }
        }

      nwarn++;
      if (g->warned)
        {
          nsuppressed++;
        }
      else if (nshown < MM_KFENCE_LEAK_SHOW_MAX)
        {
          char btbuf[MM_KFENCE_BT_DEPTH * 19 + 2];
          int frames;

          frames = mm_kfence_leak_rep_bt(g, epoch, btbuf, sizeof(btbuf));
          syslog(LOG_ERR,
                 "KFENCE LEAK WARN pid=%d comm=%s site=%p "
                 "objects=%u bytes=%llu score=%d "
                 "(age=%d count_growth=%d bytes_growth=%d "
                 "task_exited=%d sustained=%d) "
                 "rep_addr=%p rep_size=%zu "
                 "rep_bt_frames=%d rep_bt_truncated=%d "
                 "epoch=%u first_over_scan=%u shown_scan=%u "
                 "rep_alloc_bt=%s possible leak, "
                 "score explains warning only\n",
                 (int)g->pid, g->comm, g->site_pc,
                 g->count, (unsigned long long)g->bytes,
                 g->score, g->feat_age, g->feat_count,
                 g->feat_bytes, g->feat_exited, g->feat_streak,
                 g->rep_mem, g->rep_size, frames,
                 frames == MM_KFENCE_BT_DEPTH, epoch,
                 g->first_over_seq, scan_seq, btbuf);
          nshown++;
          if (g->pending)
            {
              shown_pending++;
            }
          else
            {
              shown_new++;
            }

          g->warned = true;
          g->pending = false;
          g->pending_since = 0;
        }
      else
        {
          ndeferred++;
          if (!g->pending)
            {
              g->pending_since = scan_seq;
              g->pending = true;
            }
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

  partial = CONFIG_MM_KFENCE_SAMPLE_N > 1 || dropped != 0 ||
            sampled != 0 || ngroups_overflow != 0 || nsnap_overflow != 0;
  g_kfence_leak_shown_pending = shown_pending;
  g_kfence_leak_shown_new = shown_new;
  g_kfence_leak_deferred = ndeferred;
  g_kfence_leak_max_wait = max_wait;
  g_kfence_leak_last_suppressed = nsuppressed;
  g_kfence_leak_last_big = nbig;
  g_kfence_leak_last_big_bytes = nbig_bytes;

  /* Count all live tracked objects from this epoch as eligible.  Only
   * objects admitted to a group participate in scoring.
   */

  syslog(LOG_ERR,
         "KFENCE LEAK scan epoch=%u eligible_objects=%d "
         "scored_objects=%d groups=%d "
         "warnings=%d shown=%d shown_pending=%d shown_new=%d "
         "suppressed_repeat=%d deferred=%d max_pending_wait=%d "
         "groups_overflow=%d overflow_objects=%d snap_overflow=%d "
         "excluded stock=%d moving=%d quarantined_freed=%d "
         "big=%d other_pid=%d log=%s coverage=%s\n",
         epoch, nsnap + nsnap_overflow + nbig + nother_pid,
         nsnap - noverflow_objects, ngroups, nwarn, nshown,
         shown_pending, shown_new, nsuppressed, ndeferred, max_wait,
         ngroups_overflow, noverflow_objects, nsnap_overflow,
         nstock, nmoving, nquar_freed, nbig, nother_pid,
         g_kfence_leak_verbose ? "verbose" : "summary",
         partial ? "partial" : "full");

  if (nbig > 0)
    {
      syslog(LOG_ERR,
             "KFENCE LEAK big-block hint big_objects=%d "
             "big_bytes=%llu threshold=%d "
             "note=excluded-from-scoring "
             "growth-here-cannot-warn\n",
             nbig, (unsigned long long)nbig_bytes,
             MM_KFENCE_QUARANTINE_MAXSIZE);
    }

  if (partial)
    {
      syslog(LOG_ERR,
             "KFENCE LEAK coverage partial sample_n=%d "
             "sampled_out_delta=%u dropped_delta=%u "
             "groups_overflow=%d snap_overflow=%d "
             "eligible_objects=%d scored_objects=%d "
             "note=only-tracked-subset-scored "
             "no-warn-is-not-proof-of-no-leak\n",
             CONFIG_MM_KFENCE_SAMPLE_N, sampled, dropped,
             ngroups_overflow, nsnap_overflow,
             nsnap + nsnap_overflow + nbig + nother_pid,
             nsnap - noverflow_objects);
    }

  printed = mm_kfence_now_us();
  syslog(LOG_ERR,
         "KFENCE LEAK timing snapshot_us=%u aggregate_us=%u "
         "print_us=%u total_us=%u\n",
         (unsigned)(snapshot - start), (unsigned)(aggregate - snapshot),
         (unsigned)(printed - aggregate), (unsigned)(printed - start));

  /* This scan becomes the growth baseline for the next. */

  memcpy(g_kfence_leak_prev, g_kfence_leak_groups,
         sizeof(g_kfence_leak_groups[0]) * ngroups);
  g_kfence_leak_prev_n = ngroups;
  return nwarn;
}

/* Serialize the active check with epoch replacement. */

static int mm_kfence_start(int pid_filter, bool exclusive)
{
  irqstate_t flags;
  int ret;

  ret = nxmutex_lock(&g_kfence_leak_lock);
  if (ret < 0)
    {
      return ret;
    }

  if (exclusive && g_kfence_leak_active)
    {
      nxmutex_unlock(&g_kfence_leak_lock);
      return -EBUSY;
    }

  flags = enter_critical_section();
  g_kfence_leak_epoch++;
  if (g_kfence_leak_epoch == 0)
    {
      g_kfence_leak_epoch = 1;
    }

  g_kfence_leak_scan_seq = 0;
  g_kfence_leak_shown_pending = 0;
  g_kfence_leak_shown_new = 0;
  g_kfence_leak_deferred = 0;
  g_kfence_leak_max_wait = 0;
  g_kfence_leak_last_suppressed = 0;
  g_kfence_leak_last_big = 0;
  g_kfence_leak_last_big_bytes = 0;
  g_kfence_leak_active = true;
  g_kfence_leak_pid_filter = pid_filter;
  g_kfence_leak_prev_n = 0;
  mm_kfence_loss_counters(&g_kfence_leak_dropped0,
                          &g_kfence_leak_sampled0);
  leave_critical_section(flags);

  syslog(LOG_ERR,
         "KFENCE LEAK start epoch=%u pid_filter=%d log=%s "
         "(only allocations tracked from now are scored)\n",
         g_kfence_leak_epoch, pid_filter,
         g_kfence_leak_verbose ? "verbose" : "summary");
  nxmutex_unlock(&g_kfence_leak_lock);
  return 0;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/* Called with interrupts disabled when publishing a new allocation. */

void mm_kfence_leak_record(FAR struct mm_kfence_entry_s *entry,
                            FAR void *caller)
{
  int i;

  /* Stock objects are excluded by epoch before any metadata reads. */

  if (!g_kfence_leak_active)
    {
      entry->leak_epoch = 0;
      return;
    }

  /* Tail calls and inlining change the number of internal frames.
   * Locate the return PC saved at the heap API boundary instead of
   * assuming a fixed build.  If the unwinder omitted the PC, keep the
   * SIM debug layout as a best-effort fallback.
   */

  entry->leak_frame = 2;
  if (caller != NULL)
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

  entry->leak_epoch = g_kfence_leak_epoch;
  entry->leak_task_id = mm_kfence_task_token(nxsched_self());
  entry->leak_gen++;
  entry->leak_time_ms = mm_kfence_leak_now_ms();
}

int mm_kfence_leak_get_weights(FAR int *weights)
{
  irqstate_t flags;

  if (weights == NULL)
    {
      return -EINVAL;
    }

  flags = enter_critical_section();
  memcpy(weights, g_kfence_weights, sizeof(g_kfence_weights));
  leave_critical_section(flags);
  return 1;
}

#ifdef CONFIG_TESTING_KFENCE
int mm_kfence_leak_set_weights(int age, int count, int bytes, int exited,
                               int streak)
{
  int weights[5] =
  {
    age, count, bytes, exited, streak
  };

  irqstate_t flags;
  int ret;
  int i;

  for (i = 0; i < 5; i++)
    {
      if (weights[i] < 0 || weights[i] > 100)
        {
          return -EINVAL;
        }
    }

  ret = nxmutex_lock(&g_kfence_leak_lock);
  if (ret < 0)
    {
      return ret;
    }

  if (g_kfence_leak_active)
    {
      ret = -EBUSY;
    }
  else
    {
      flags = enter_critical_section();
      memcpy(g_kfence_weights, weights, sizeof(weights));
      leave_critical_section(flags);
      ret = 1;
    }

  nxmutex_unlock(&g_kfence_leak_lock);
  return ret;
}
#endif

int mm_kfence_leak_start(int pid_filter)
{
  return mm_kfence_start(pid_filter, false);
}

int mm_kfence_leak_try_start(int pid_filter)
{
  return mm_kfence_start(pid_filter, true);
}

int mm_kfence_leak_is_active(void)
{
  irqstate_t flags = enter_critical_section();
  int active = g_kfence_leak_active;

  leave_critical_section(flags);
  return active;
}

int mm_kfence_leak_set_verbose(int verbose)
{
  int ret;

  ret = nxmutex_lock(&g_kfence_leak_lock);
  if (ret < 0)
    {
      return ret;
    }

  ret = g_kfence_leak_verbose;
  g_kfence_leak_verbose = verbose != 0;
  syslog(LOG_ERR, "KFENCE LEAK log=%s\n",
         g_kfence_leak_verbose ? "verbose" : "summary");
  nxmutex_unlock(&g_kfence_leak_lock);
  return ret;
}

int mm_kfence_leak_stop(void)
{
  irqstate_t flags;
  int ret;

  ret = nxmutex_lock(&g_kfence_leak_lock);
  if (ret < 0)
    {
      return ret;
    }

  flags = enter_critical_section();

  g_kfence_leak_active = false;
  g_kfence_leak_pid_filter = -1;
  g_kfence_leak_prev_n = 0;
  leave_critical_section(flags);
  syslog(LOG_ERR, "KFENCE LEAK stop\n");
  nxmutex_unlock(&g_kfence_leak_lock);
  return 0;
}

int mm_kfence_leak_scan(void)
{
  int ret;

  ret = nxmutex_lock(&g_kfence_leak_lock);
  if (ret >= 0)
    {
      ret = mm_kfence_scan();
      nxmutex_unlock(&g_kfence_leak_lock);
    }

  return ret;
}

int mm_kfence_leak_scan_stats(FAR int *shown_pending,
                              FAR int *shown_new,
                              FAR int *deferred,
                              FAR int *max_pending_wait)
{
  int ret = nxmutex_lock(&g_kfence_leak_lock);

  if (ret < 0)
    {
      return ret;
    }

  if (shown_pending != NULL)
    {
      *shown_pending = g_kfence_leak_shown_pending;
    }

  if (shown_new != NULL)
    {
      *shown_new = g_kfence_leak_shown_new;
    }

  if (deferred != NULL)
    {
      *deferred = g_kfence_leak_deferred;
    }

  if (max_pending_wait != NULL)
    {
      *max_pending_wait = g_kfence_leak_max_wait;
    }

  nxmutex_unlock(&g_kfence_leak_lock);
  return 1;
}

int mm_kfence_leak_last_big(FAR int *big_objects,
                            FAR unsigned long long *big_bytes)
{
  int ret = nxmutex_lock(&g_kfence_leak_lock);

  if (ret < 0)
    {
      return ret;
    }

  if (big_objects != NULL)
    {
      *big_objects = g_kfence_leak_last_big;
    }

  if (big_bytes != NULL)
    {
      *big_bytes = g_kfence_leak_last_big_bytes;
    }

  nxmutex_unlock(&g_kfence_leak_lock);
  return 1;
}

int mm_kfence_leak_last_suppressed(void)
{
  int ret = nxmutex_lock(&g_kfence_leak_lock);

  if (ret >= 0)
    {
      ret = g_kfence_leak_last_suppressed;
      nxmutex_unlock(&g_kfence_leak_lock);
    }

  return ret;
}

int mm_kfence_leak_last_group(int index, FAR int *pid,
                              FAR unsigned int *count,
                              FAR unsigned long long *bytes,
                              FAR int *score, FAR int *feats,
                              FAR unsigned int *first_over_seq)
{
  FAR const struct mm_kfence_leak_group_s *g;
  int ret = nxmutex_lock(&g_kfence_leak_lock);

  if (ret < 0)
    {
      return ret;
    }

  if (index < 0 || index >= g_kfence_leak_prev_n)
    {
      nxmutex_unlock(&g_kfence_leak_lock);
      return -EINVAL;
    }

  g = &g_kfence_leak_prev[index];
  if (pid != NULL)
    {
      *pid = (int)g->pid;
    }

  if (count != NULL)
    {
      *count = g->count;
    }

  if (bytes != NULL)
    {
      *bytes = (unsigned long long)g->bytes;
    }

  if (score != NULL)
    {
      *score = g->score;
    }

  if (feats != NULL)
    {
      *feats = mm_kfence_leak_feature_mask(g);
    }

  if (first_over_seq != NULL)
    {
      *first_over_seq = g->first_over_seq;
    }

  ret = g_kfence_leak_prev_n;
  nxmutex_unlock(&g_kfence_leak_lock);
  return ret;
}

/****************************************************************************
 * Name: mm_kfence_leak_observe_group
 *
 * Description:
 *   Copy one group from the last completed scan under the scan mutex.
 *   Return the current features and score separately from retained
 *   warning evidence.  No live allocator or classification state changes.
 *
 ****************************************************************************/

int mm_kfence_leak_observe_group(int index,
    FAR struct mm_kfence_leak_observation_s *out)
{
  FAR const struct mm_kfence_leak_group_s *g;
  int ret;

  if (out == NULL)
    {
      return -EINVAL;
    }

  ret = nxmutex_lock(&g_kfence_leak_lock);
  if (ret < 0)
    {
      return ret;
    }

  if (index < 0 || index >= g_kfence_leak_prev_n)
    {
      nxmutex_unlock(&g_kfence_leak_lock);
      return -EINVAL;
    }

  g = &g_kfence_leak_prev[index];
  out->epoch = g_kfence_leak_epoch;
  out->scan_seq = g_kfence_leak_scan_seq;
  out->pid = (int)g->pid;
  out->count = g->count;
  out->bytes = (unsigned long long)g->bytes;
  out->current_score = g->current_score;
  out->current_feats = g->current_feats;
  out->retained_score = g->score;
  out->retained_feats = mm_kfence_leak_feature_mask(g);
  out->first_over_seq = g->first_over_seq;
  out->site_pc = g->site_pc;
  out->rep_mem = g->rep_mem;
  out->rep_size = g->rep_size;
  out->warned = g->warned;
  out->pending = g->pending;

  ret = g_kfence_leak_prev_n;
  nxmutex_unlock(&g_kfence_leak_lock);
  return ret;
}
