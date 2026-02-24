/****************************************************************************
 * sched/sched/sched_profil.c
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

#include <errno.h>
#include <unistd.h>

#include <nuttx/arch.h>
#include <nuttx/wdog.h>
#include <nuttx/spinlock.h>
#include <nuttx/hrtimer.h>

#include "sched/sched.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define PROFTICK_NSEC (NSEC_PER_SEC / CONFIG_SCHED_PROFILE_TICKSPERSEC)

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct profinfo_s
{
  FAR unsigned short *counter; /* Histogram PC sample array */
  uintptr_t lowpc;             /* Range to be profiled */
  uintptr_t highpc;            /* Range to be profiled */
  unsigned int scale;          /* Scale value of bins */
  struct hrtimer_s timer;      /* High resolution timer */
  spinlock_t lock;             /* Lock for this structure */
};

#ifdef CONFIG_SMP
static int profil_timer_handler_cpu(FAR void *arg);
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

#ifdef CONFIG_SMP
static struct profinfo_s g_prof;
static struct cpu_call_data_s g_call_data =
CPU_CALL_INITIALIZER(profil_timer_handler_cpu, &g_prof);
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static int profil_timer_handler_cpu(FAR void *arg)
{
  FAR struct profinfo_s *prof = (FAR struct profinfo_s *)arg;
  uintptr_t pc = up_getusrpc(NULL);
  irqstate_t flags;

  flags = spin_lock_irqsave(&prof->lock);
  if (pc >= prof->lowpc && pc < prof->highpc)
    {
      size_t idx = (pc - prof->lowpc) / 2;
#if UINTMAX_MAX > SIZE_MAX
      idx = (uintmax_t)idx * prof->scale / 65536;
#else
      idx = idx / 65536 * prof->scale + idx % 65536 * prof->scale / 65536;
#endif
      prof->counter[idx]++;
    }

  spin_unlock_irqrestore(&prof->lock, flags);
  return OK;
}

static uint64_t profil_timer_handler(FAR const hrtimer_t *timer,
                                     uint64_t expired)
{
  FAR struct profinfo_s *prof = container_of(timer,
                                struct profinfo_s, timer);

#ifdef CONFIG_SMP
  cpu_set_t cpus = (1 << CPU_SETSIZE) - 1;

  CPU_CLR(this_cpu(), &cpus);
  nxsched_cpu_call_async(cpus, &g_call_data);
#endif

  profil_timer_handler_cpu(prof);

  return PROFTICK_NSEC;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: profil
 *
 * Description:
 *   This routine provides a means to find out in what areas your
 *   program spends most of its time.  The argument buf points to
 *   bufsiz bytes of core.  the user's program counter (PC) is
 *   examined SCHED_PROFILE_TICKSPERSEC times in every second:
 *   offset is subtracted and the result is multiplied by scale
 *   and divided by 65536.  If the resulting value is less than
 *   bufsiz, then the corresponding entry in buf is incremented.
 *   If buf is NULL, profiling is disabled.
 *
 * Input Parameters:
 *   buf    - Buffer to record the hitting count
 *   bufsiz - Size of buffer in bytes
 *   offset - The lowest address to be sampled
 *   scale  - Multiply address by scale / 65536
 *
 * Returned Value:
 *   Zero (OK) if successful. Otherwise, ERROR is returned and
 *   errno is set to indicate the error.
 *
 ****************************************************************************/

int profil(FAR unsigned short *buf, size_t bufsiz,
           size_t offset, unsigned int scale)
{
#ifndef CONFIG_SMP
  static struct profinfo_s g_prof;
#endif
  FAR struct profinfo_s *prof = &g_prof;
  irqstate_t flags;
  uintptr_t highpc;
  int ret = OK;

  if (scale <= 65536)
    {
      if (buf != NULL && scale != 0)
        {
          memset(buf, 0, bufsiz);
          highpc = (uintmax_t)(bufsiz & ~1) * 65536 / scale;

          flags = spin_lock_irqsave(&prof->lock);
          prof->counter = buf;
          prof->lowpc   = offset;
          prof->highpc  = offset + highpc;
          prof->scale   = scale;
          spin_unlock_irqrestore(&prof->lock, flags);

          hrtimer_start(&prof->timer, profil_timer_handler, PROFTICK_NSEC,
                        HRTIMER_MODE_REL);
        }
      else
        {
          hrtimer_cancel(&prof->timer);
        }
    }
  else
    {
      set_errno(EINVAL);
      ret = ERROR;
    }

  return ret;
}
