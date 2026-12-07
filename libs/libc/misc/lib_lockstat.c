/****************************************************************************
 * libs/libc/misc/lib_lockstat.c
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

#include <inttypes.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <syslog.h>

#include <nuttx/clock.h>
#include <nuttx/compiler.h>
#include <nuttx/init.h>
#include <nuttx/irq.h>
#include <nuttx/kmalloc.h>
#include <nuttx/lock_stat.h>
#include <nuttx/mm/mm.h>
#include <nuttx/mutex.h>
#include <nuttx/sched.h>
#include <nuttx/spinlock.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* What the key of a table entry is */

#define LOCK_STAT_KEY_SITE   0   /* Call site of nxmutex_init/spin_lock_init */
#define LOCK_STAT_KEY_ADDR   1   /* Address of a statically allocated lock */
#define LOCK_STAT_KEY_DYN    2   /* Dynamic lock that was never initialized */

/* Index 0 means "not assigned yet", so entry 0 is never used.  A lock that
 * did not fit in the table gets LOCK_STAT_UNTRACKED and is not counted.
 */

#define LOCK_STAT_UNTRACKED  UINT16_MAX

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* The identity of an entry, written once when the entry is taken */

struct lock_stat_entry_s
{
  uintptr_t key;                 /* Call site or lock address */
  uintptr_t last_viol_ip;        /* Caller of the last non-owner unlock */
  uint8_t   type;                /* LOCK_STAT_TYPE_SPIN / _MUTEX */
  uint8_t   kind;                /* LOCK_STAT_KEY_* */
  bool      used;
};

/* The counters of an entry.  Each CPU has its own copy, updated with local
 * interrupts disabled, so the lock and unlock paths never share a lock or
 * a cache line with another CPU.  The dump adds the copies up.
 */

struct lock_stat_data_s
{
  unsigned long contentions;     /* Contended acquisitions */
  unsigned long acquisitions;    /* Completed hold periods */
  unsigned long violations;      /* Non-owner unlocks */
  clock_t       wait_max;
  clock_t       hold_max;
  uint64_t      wait_total;
  uint64_t      hold_total;
};

/* One row of a dump, the sum over all CPUs */

struct lock_stat_snap_s
{
  uint16_t                index;
  struct lock_stat_data_s data;
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct lock_stat_entry_s g_lock_stat_entry[CONFIG_LOCK_STAT_NENTRIES];
static struct lock_stat_data_s
              g_lock_stat_data[CONFIG_NCPUS][CONFIG_LOCK_STAT_NENTRIES];

/* Only taken to add an entry, never on the lock and unlock paths */

static spinlock_t g_lock_stat_lock = SP_UNLOCKED;
static unsigned long g_lock_stat_dropped;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: lock_stat_lookup
 *
 * Description:
 *   Find the entry for (key, type, kind) or take a free one.  Return
 *   LOCK_STAT_UNTRACKED if the table is full.
 *
 ****************************************************************************/

static uint16_t lock_stat_lookup(uintptr_t key, uint8_t type, uint8_t kind)
{
  FAR struct lock_stat_entry_s *entry;
  const size_t nslots = CONFIG_LOCK_STAT_NENTRIES - 1;
  uint16_t index = LOCK_STAT_UNTRACKED;
  irqstate_t flags;
  size_t hash;
  size_t i;

  hash = ((key >> 3) ^ (key >> 11) ^ type ^ kind) % nslots;

  flags = spin_lock_irqsave_notrace(&g_lock_stat_lock);

  for (i = 0; i < nslots; i++)
    {
      uint16_t slot = 1 + (hash + i) % nslots;

      entry = &g_lock_stat_entry[slot];
      if (!entry->used)
        {
          entry->key  = key;
          entry->type = type;
          entry->kind = kind;
          entry->used = true;
          index = slot;
          break;
        }

      if (entry->key == key && entry->type == type && entry->kind == kind)
        {
          index = slot;
          break;
        }
    }

  if (index == LOCK_STAT_UNTRACKED)
    {
      g_lock_stat_dropped++;
    }

  spin_unlock_irqrestore_notrace(&g_lock_stat_lock, flags);
  return index;
}

/****************************************************************************
 * Name: lock_stat_is_dynamic
 *
 * Description:
 *   Whether a lock lives in the heap or on the stack of the calling thread.
 *   Such locks come and go, so keying them by address would fill the table.
 *   Before the heap and the task lists exist, every lock is static.
 *
 ****************************************************************************/

static bool lock_stat_is_dynamic(FAR void *lock)
{
  FAR struct tcb_s *rtcb;
  uintptr_t addr = (uintptr_t)lock;

  if (OSINIT_MM_READY())
    {
      if (umm_heapmember(lock))
        {
          return true;
        }

#ifdef CONFIG_MM_KERNEL_HEAP
      if (kmm_heapmember(lock))
        {
          return true;
        }
#endif
    }

  if (OSINIT_TASK_READY() && !up_interrupt_context())
    {
      rtcb = nxsched_self();
      if (rtcb != NULL && rtcb->stack_alloc_ptr != NULL &&
          addr >= (uintptr_t)rtcb->stack_alloc_ptr &&
          addr < (uintptr_t)rtcb->stack_base_ptr + rtcb->adj_stack_size)
        {
          return true;
        }
    }

  return false;
}

/****************************************************************************
 * Name: lock_stat_index
 *
 * Description:
 *   Return the table entry of a lock, assigning it on first use for a lock
 *   that was never initialized through lock_stat_init().  The caller holds
 *   the lock, so the write to stat->index does not race.
 *
 ****************************************************************************/

static uint16_t lock_stat_index(FAR struct lock_stat_s *stat,
                                FAR void *lock, uint8_t type)
{
  uint16_t index = stat->index;

  if (index == 0)
    {
      if (lock_stat_is_dynamic(lock))
        {
          index = lock_stat_lookup(0, type, LOCK_STAT_KEY_DYN);
        }
      else
        {
          index = lock_stat_lookup((uintptr_t)lock, type,
                                   LOCK_STAT_KEY_ADDR);
        }

      stat->index = index;
    }

  return index;
}

/****************************************************************************
 * Name: lock_stat_this_data
 *
 * Description:
 *   The counters of 'index' for the calling CPU, or NULL if the lock is not
 *   counted.  'index' may come from memory that was never initialized, so
 *   it is range checked.  Must be called with local interrupts disabled.
 *
 ****************************************************************************/

static FAR struct lock_stat_data_s *lock_stat_this_data(uint16_t index)
{
  if (index == 0 || index >= CONFIG_LOCK_STAT_NENTRIES)
    {
      return NULL;
    }

  return &g_lock_stat_data[this_cpu()][index];
}

/****************************************************************************
 * Name: lock_stat_sane
 *
 * Description:
 *   Return 'elapsed', or 0 if it is the result of perf_gettime() going
 *   backwards.  Some timers do that when read with interrupts disabled
 *   across a tick.  With a signed clock_t such a sample is negative; with
 *   an unsigned one it wraps (to about 2^32 for a 32-bit clock_t) and would
 *   swamp the maximum and the total.
 *
 ****************************************************************************/

static clock_t lock_stat_sane(clock_t elapsed)
{
  if ((clock_t)-1 < 0)
    {
      return elapsed < 0 ? 0 : elapsed;
    }

  return elapsed > ((clock_t)-1) / 2 ? 0 : elapsed;
}

/****************************************************************************
 * Name: lock_stat_to_us
 ****************************************************************************/

static uint64_t lock_stat_to_us(uint64_t count)
{
  uint64_t freq = perf_getfreq();

  if (freq == 0)
    {
      return count;
    }

  return count / freq * 1000000 + count % freq * 1000000 / freq;
}

/****************************************************************************
 * Name: lock_stat_format_key
 ****************************************************************************/

static void lock_stat_format_key(FAR char *buf, size_t size,
                                 FAR const struct lock_stat_entry_s *entry)
{
  switch (entry->kind)
    {
      case LOCK_STAT_KEY_ADDR:
        snprintf(buf, size, "%p", (FAR void *)entry->key);
        break;

      case LOCK_STAT_KEY_SITE:
        snprintf(buf, size, "init@%p", (FAR void *)entry->key);
        break;

      default:
        snprintf(buf, size, "uninit-dynamic");
        break;
    }
}

/****************************************************************************
 * Name: lock_stat_snapshot
 *
 * Description:
 *   Add up the per-CPU counters of every used entry into 'snaps', which has
 *   room for CONFIG_LOCK_STAT_NENTRIES rows.  The counters are read without
 *   stopping the writers, so a dump taken under load is approximate.
 *
 ****************************************************************************/

static unsigned int lock_stat_snapshot(FAR struct lock_stat_snap_s *snaps)
{
  unsigned int n = 0;
  unsigned int index;
  int cpu;

  for (index = 1; index < CONFIG_LOCK_STAT_NENTRIES; index++)
    {
      FAR struct lock_stat_data_s *sum;

      if (!g_lock_stat_entry[index].used)
        {
          continue;
        }

      snaps[n].index = index;
      sum = &snaps[n].data;
      memset(sum, 0, sizeof(*sum));

      for (cpu = 0; cpu < CONFIG_NCPUS; cpu++)
        {
          FAR const struct lock_stat_data_s *d =
            &g_lock_stat_data[cpu][index];

          sum->contentions  += d->contentions;
          sum->acquisitions += d->acquisitions;
          sum->violations   += d->violations;
          sum->wait_total   += d->wait_total;
          sum->hold_total   += d->hold_total;

          if (d->wait_max > sum->wait_max)
            {
              sum->wait_max = d->wait_max;
            }

          if (d->hold_max > sum->hold_max)
            {
              sum->hold_max = d->hold_max;
            }
        }

      n++;
    }

  return n;
}

/****************************************************************************
 * Name: lock_stat_snap_compare
 ****************************************************************************/

static int lock_stat_snap_compare(FAR const void *a, FAR const void *b)
{
  FAR const struct lock_stat_data_s *da =
    &((FAR const struct lock_stat_snap_s *)a)->data;
  FAR const struct lock_stat_data_s *db =
    &((FAR const struct lock_stat_snap_s *)b)->data;

  /* Hottest first: by total wait time, then by total hold time */

  if (da->wait_total != db->wait_total)
    {
      return da->wait_total < db->wait_total ? 1 : -1;
    }

  if (da->hold_total != db->hold_total)
    {
      return da->hold_total < db->hold_total ? 1 : -1;
    }

  return 0;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: lock_stat_check_deadlock
 *
 * Description:
 *   Report deadlock chains by reusing the scheduler's shared detector
 *   nxsched_collect_deadlock(), which walks the wait-for graph across
 *   both mutexes and spinlocks.
 *
 ****************************************************************************/

void lock_stat_check_deadlock(void)
{
  pid_t deadlock[CONFIG_ARCH_DEADLOCKDUMP_MAX];
  size_t count;
  size_t i;

  count = nxsched_collect_deadlock(deadlock, CONFIG_ARCH_DEADLOCKDUMP_MAX);

  syslog(LOG_INFO, "\ndeadlock check:\n");

  if (count == 0)
    {
      syslog(LOG_INFO, "  (no deadlock detected)\n");
      return;
    }

  syslog(LOG_INFO, "  *** DEADLOCK DETECTED (%zu threads):\n", count);

  for (i = 0; i < count; i++)
    {
      FAR struct tcb_s *tcb = nxsched_get_tcb(deadlock[i]);
      FAR const char *tname = tcb != NULL ? get_task_name(tcb) : "?";

      syslog(LOG_INFO, "    thread %d (%s) is in the deadlock chain\n",
             deadlock[i], tname);
      nxsched_put_tcb(tcb);
    }
}

/****************************************************************************
 * Name: lock_stat_init
 ****************************************************************************/

void lock_stat_init(FAR struct lock_stat_s *stat, uint8_t type,
                    FAR void *site)
{
  stat->hold_start = 0;
  stat->index = lock_stat_lookup((uintptr_t)site, type, LOCK_STAT_KEY_SITE);
}

/****************************************************************************
 * Name: lock_stat_spin_init
 *
 * Description:
 *   spin_lock_init() is a macro, so the caller of this function is the
 *   place where the spinlock is initialized.
 *
 ****************************************************************************/

noinline_function void lock_stat_spin_init(FAR struct lock_stat_s *stat)
{
  lock_stat_init(stat, LOCK_STAT_TYPE_SPIN, return_address(0));
}

/****************************************************************************
 * Name: lock_stat_acquired
 ****************************************************************************/

void lock_stat_acquired(FAR struct lock_stat_s *stat, FAR void *lock,
                        uint8_t type, clock_t wait)
{
  uint16_t index = lock_stat_index(stat, lock, type);

  wait = lock_stat_sane(wait);
  if (wait > 0)
    {
      FAR struct lock_stat_data_s *data;
      irqstate_t flags;

      flags = up_irq_save();
      data = lock_stat_this_data(index);
      if (data != NULL)
        {
          data->contentions++;
          data->wait_total += wait;
          if (wait > data->wait_max)
            {
              data->wait_max = wait;
            }
        }

      up_irq_restore(flags);
    }

  stat->hold_start = perf_gettime();
}

/****************************************************************************
 * Name: lock_stat_released
 ****************************************************************************/

void lock_stat_released(FAR struct lock_stat_s *stat)
{
  FAR struct lock_stat_data_s *data;
  clock_t start = stat->hold_start;
  irqstate_t flags;
  clock_t hold;

  if (start == 0)
    {
      return;
    }

  hold = lock_stat_sane(perf_gettime() - start);
  stat->hold_start = 0;

  flags = up_irq_save();
  data = lock_stat_this_data(stat->index);
  if (data != NULL)
    {
      data->acquisitions++;
      data->hold_total += hold;
      if (hold > data->hold_max)
        {
          data->hold_max = hold;
        }
    }

  up_irq_restore(flags);
}

/****************************************************************************
 * Name: lock_stat_record_violation
 ****************************************************************************/

void lock_stat_record_violation(FAR struct lock_stat_s *stat, FAR void *lock,
                                uint8_t type, FAR void *ip)
{
  FAR struct lock_stat_data_s *data;
  uint16_t index = lock_stat_index(stat, lock, type);
  irqstate_t flags;

  flags = up_irq_save();
  data = lock_stat_this_data(index);
  if (data != NULL)
    {
      data->violations++;
      g_lock_stat_entry[index].last_viol_ip = (uintptr_t)ip;
    }

  up_irq_restore(flags);
}

/****************************************************************************
 * Name: lock_stat_mutex_released
 ****************************************************************************/

void lock_stat_mutex_released(FAR struct mutex_s *mutex, FAR void *ip)
{
  uint32_t mholder = (uint32_t)atomic_read(NXSEM_MHOLDER(&mutex->sem)) &
                     ~NXSEM_MBLOCKING_BIT;

  /* The same test as the one nxsem_post() asserts on, with the encoding of
   * the lock side, so that a task being torn down (whose id is -ESRCH)
   * still matches its own lock.  _SCHED_GETTID() is also safe in early
   * boot, before the TLS of the idle thread is set up.
   */

  if (NXSEM_MACQUIRED(mholder) &&
      mholder != NXSEM_MAKE_MHOLDER(_SCHED_GETTID()))
    {
      lock_stat_record_violation(&mutex->debug.stat, mutex,
                                 LOCK_STAT_TYPE_MUTEX, ip);
    }

  lock_stat_released(&mutex->debug.stat);
}

/****************************************************************************
 * Name: lock_stat_reset
 *
 * Description:
 *   Clear the counters.  The table entries are kept, so the locks keep
 *   the entry they were given.
 *
 ****************************************************************************/

void lock_stat_reset(void)
{
  int index;

  memset(g_lock_stat_data, 0, sizeof(g_lock_stat_data));
  for (index = 0; index < CONFIG_LOCK_STAT_NENTRIES; index++)
    {
      g_lock_stat_entry[index].last_viol_ip = 0;
    }

  g_lock_stat_dropped = 0;
}

/****************************************************************************
 * Name: lock_stat_dump_violations
 ****************************************************************************/

void lock_stat_dump_violations(void)
{
  FAR struct lock_stat_snap_s *snaps;
  unsigned int found = 0;
  unsigned int n;
  unsigned int i;

  syslog(LOG_INFO, "\nlock_stat violations:\n");
  syslog(LOG_INFO, "%-5s %-18s %-8s %s\n",
         "type", "key", "viol-nr", "last-ip");

  snaps = malloc(CONFIG_LOCK_STAT_NENTRIES * sizeof(*snaps));
  if (snaps == NULL)
    {
      syslog(LOG_ERR, "  (out of memory)\n");
      return;
    }

  n = lock_stat_snapshot(snaps);
  for (i = 0; i < n; i++)
    {
      FAR const struct lock_stat_entry_s *entry;
      char key[24];

      if (snaps[i].data.violations == 0)
        {
          continue;
        }

      entry = &g_lock_stat_entry[snaps[i].index];
      lock_stat_format_key(key, sizeof(key), entry);
      syslog(LOG_INFO, "%-5s %-18s %-8lu [<%08" PRIxPTR ">] NOT_OWNER\n",
             entry->type == LOCK_STAT_TYPE_SPIN ? "spin" : "mutex",
             key, snaps[i].data.violations, entry->last_viol_ip);
      found++;
    }

  free(snaps);

  if (found == 0)
    {
      syslog(LOG_INFO, "  (no violations detected)\n");
    }
}

/****************************************************************************
 * Name: lock_stat_dump
 *
 * Description:
 *   Print up to 'count' entries, hottest first, or all of them if 'count'
 *   is negative.  Times are in microseconds.
 *
 ****************************************************************************/

void lock_stat_dump(int count)
{
  FAR struct lock_stat_snap_s *snaps;
  unsigned int shown = 0;
  unsigned int n;
  unsigned int i;

  syslog(LOG_INFO, "\n%-5s %-18s %-7s %-9s %-10s %-8s %-9s %-10s\n",
         "type", "key", "con-nr", "wait-max", "wait-tot",
         "acq-nr", "hold-max", "hold-tot");
  syslog(LOG_INFO, "%-5s %-18s %-7s %-9s %-10s %-8s %-9s %-10s\n",
         "", "", "", "(us)", "(us)", "", "(us)", "(us)");

  snaps = malloc(CONFIG_LOCK_STAT_NENTRIES * sizeof(*snaps));
  if (snaps == NULL)
    {
      syslog(LOG_ERR, "  (out of memory)\n");
      return;
    }

  n = lock_stat_snapshot(snaps);
  qsort(snaps, n, sizeof(*snaps), lock_stat_snap_compare);

  for (i = 0; i < n && (count < 0 || shown < (unsigned int)count); i++)
    {
      FAR const struct lock_stat_data_s *d = &snaps[i].data;
      FAR const struct lock_stat_entry_s *entry;
      char key[24];

      if (d->contentions == 0 && d->acquisitions == 0)
        {
          continue;
        }

      entry = &g_lock_stat_entry[snaps[i].index];
      lock_stat_format_key(key, sizeof(key), entry);
      syslog(LOG_INFO,
             "%-5s %-18s %-7lu %-9" PRIu64 " %-10" PRIu64 " %-8lu %-9"
             PRIu64 " %-10" PRIu64 "\n",
             entry->type == LOCK_STAT_TYPE_SPIN ? "spin" : "mutex",
             key, d->contentions, lock_stat_to_us(d->wait_max),
             lock_stat_to_us(d->wait_total), d->acquisitions,
             lock_stat_to_us(d->hold_max), lock_stat_to_us(d->hold_total));
      shown++;
    }

  free(snaps);

  if (shown == 0)
    {
      syslog(LOG_INFO, "  (no statistics collected)\n");
    }

  if (g_lock_stat_dropped > 0)
    {
      syslog(LOG_INFO, "  (%lu locks not counted, increase "
             "CONFIG_LOCK_STAT_NENTRIES)\n", g_lock_stat_dropped);
    }
}
