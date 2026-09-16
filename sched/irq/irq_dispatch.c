/****************************************************************************
 * sched/irq/irq_dispatch.c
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

#include <nuttx/debug.h>
#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/irq_monitor.h>
#include <nuttx/mm/mm.h>
#include <nuttx/random.h>
#include <nuttx/sched_note.h>

#if defined(CONFIG_SCHED_IRQMONITOR) && defined(CONFIG_PM)
#  include <nuttx/power/pm.h>
#endif

#include "irq/irq.h"
#include "clock/clock.h"
#include "sched/sched.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef CONFIG_ARCH_MINIMAL_VECTORTABLE
#  define NUSER_IRQS CONFIG_ARCH_NUSER_INTERRUPTS
#else
#  define NUSER_IRQS NR_IRQS
#endif

/* CALL_VECTOR - Call the interrupt service routine attached to this
 * interrupt request
 */

#ifdef CONFIG_SCHED_IRQMONITOR

#  ifdef CONFIG_ARCH_IRQPRIO
#    define INC_NESTLEVEL() atomic_add(&g_irq_level, 1)
#    define DEC_NESTLEVEL(ndx) \
       do \
         { \
           if (atomic_sub(&g_irq_level, 1) > 1) \
             { \
               atomic_add(&g_irqvector[ndx].nests, 1); \
             } \
         } \
       while (0)
#  else
#    define INC_NESTLEVEL()
#    define DEC_NESTLEVEL(ndx)
#  endif

#  ifdef CONFIG_PM
#    define WAKEUP_COUNT(ndx, ts) \
       if (g_wakeup_state != PM_NORMAL) \
         { \
           clock_t elapsed = ts - g_wakeup_ts; \
           atomic_add(&g_irqvector[ndx].nwakeup[g_wakeup_state], 1); \
           g_irqvector[ndx].wakeup_lat = elapsed; \
           if (elapsed > g_irqvector[ndx].wakeup_lat_max[g_wakeup_state]) \
             { \
               g_irqvector[ndx].wakeup_lat_max[g_wakeup_state] = elapsed; \
             } \
           g_wakeup_state = PM_NORMAL; \
         }
#  else
#    define WAKEUP_COUNT(ndx, ts)
#  endif

/* CALL_VECTOR always collects the cheap statistics (interrupt count, nest
 * level and, when PM is enabled, the wakeup count) for any valid IRQ.  The
 * expensive timing statistics are only collected for IRQs that opted in via
 * the per-IRQ monitor flag.
 */

#  define CALL_VECTOR(ndx, vector, irq, context, arg) \
     do \
       { \
         if ((unsigned int)(ndx) < NUSER_IRQS) \
           { \
             clock_t start; \
             INC_NESTLEVEL(); \
             start = perf_gettime(); \
             WAKEUP_COUNT(ndx, start); \
             atomic_add(&g_irqvector[ndx].count, 1); \
             if (g_irqvector[ndx].monitor) \
               { \
                 clock_t elapsed; \
                 vector(irq, context, arg); \
                 elapsed = perf_gettime() - start; \
                 if (elapsed > g_irqvector[ndx].time) \
                   { \
                     g_irqvector[ndx].time = elapsed; \
                   } \
                 if (CONFIG_SCHED_CRITMONITOR_MAXTIME_IRQ > 0 && \
                     elapsed > CONFIG_SCHED_CRITMONITOR_MAXTIME_IRQ) \
                   { \
                     CRITMONITOR_PANIC("IRQ %d(%p), execute time too long " \
                                       "%ju\n", irq, vector, \
                                       (uintmax_t)elapsed); \
                   } \
               } \
             else \
               { \
                 vector(irq, context, arg); \
               } \
             DEC_NESTLEVEL(ndx); \
           } \
         else \
           { \
             vector(irq, context, arg); \
           } \
       } \
     while (0)
#else
#  define CALL_VECTOR(ndx, vector, irq, context, arg) \
     vector(irq, context, arg)
#endif /* CONFIG_SCHED_IRQMONITOR */

/****************************************************************************
 * Privtae Data
 ****************************************************************************/

#if defined(CONFIG_SCHED_IRQMONITOR) && defined(CONFIG_ARCH_IRQPRIO)
static DEFINE_PER_CPU_BSS(atomic_t, g_irq_level);
#  define g_irq_level this_cpu_var(g_irq_level)
#endif

#if defined(CONFIG_SCHED_IRQMONITOR) && defined(CONFIG_PM)
static DEFINE_PER_CPU_BSS(enum pm_state_e, g_wakeup_state);
#  define g_wakeup_state this_cpu_var(g_wakeup_state)

static struct pm_callback_s g_wakeup_cb[CONFIG_PM_NDOMAINS];

static DEFINE_PER_CPU_BSS(clock_t, g_wakeup_ts);
#  define g_wakeup_ts this_cpu_var(g_wakeup_ts)

/****************************************************************************
 * Name: irq_wakeup_notify_timestamp
 *
 * Description:
 *   PM notify_timestamp callback.  On the wakeup/restore transition
 *   (pmstate == PM_RESTORE) it arms the wakeup tag with the low-power state
 *   the system woke from (lastpmstate) and records the wakeup start point
 *   (timestamp, t0), so the first IRQ dispatched afterwards is attributed as
 *   the wakeup source and consumes the tag in WAKEUP_COUNT().  Transitions
 *   whose lastpmstate is not a low-power state leave the tag untouched.
 *
 * Input Parameters:
 *   cb          - The registered PM callback structure (unused).
 *   domain      - The PM domain (unused).
 *   pmstate     - The new PM state (PM_RESTORE on the wakeup path).
 *   lastpmstate - The PM state the system woke from (the low-power state).
 *   timestamp   - Wakeup start point (t0); stored as the pending wakeup
 *                 start that WAKEUP_COUNT() consumes on the first IRQ
 *                 dispatch.
 *
 * Returned Value:
 *   None.
 *
 ****************************************************************************/

static void irq_wakeup_notify_timestamp(FAR struct pm_callback_s *cb,
                                        int domain, enum pm_state_e pmstate,
                                        enum pm_state_e lastpmstate,
                                        clock_t timestamp)
{
  /* Arm the wakeup tag with the low-power state we woke from.  The first
   * IRQ dispatched after this point is the one that woke the system, so it
   * consumes the tag in WAKEUP_COUNT().  Transitions that are not a wakeup
   * from a low-power state leave the tag untouched.
   */

  if (lastpmstate >= PM_IDLE && lastpmstate < PM_COUNT)
    {
      g_wakeup_state = lastpmstate;
    }

  g_wakeup_ts = timestamp;
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

#if defined(CONFIG_SCHED_IRQMONITOR) && defined(CONFIG_PM)
void irq_wakeup_initialize(void)
{
  int i;

  for (i = 0; i < CONFIG_PM_NDOMAINS; i++)
    {
      g_wakeup_cb[i].notify_timestamp = irq_wakeup_notify_timestamp;
      pm_domain_register(i, &g_wakeup_cb[i]);
    }
}

/****************************************************************************
 * Name: irq_monitor_get_wakeup_latency
 *
 * Description:
 *   Return the wakeup latency attributed to a specific IRQ, i.e. the time
 *   from WFI return to that IRQ's dispatch, but only for the wakeup where
 *   this IRQ was the one that woke the system.  Two values are reported: the
 *   most recent wakeup ('lat') and the per-PM-state running maximum
 *   ('lat_max').
 *
 *   A driver typically reads 'lat' from its own handler to compensate the
 *   interrupt timestamp.  This is a pure read; use irq_monitor_reset() to
 *   clear the statistics.
 *
 * Input Parameters:
 *   irq     - The IRQ number to query.
 *   lat     - Location to store the most-recent wakeup latency, or NULL.
 *             Zero means this IRQ has not woken the system yet.
 *   lat_max - Caller-provided array of PM_COUNT entries to receive the
 *             maximum wakeup latency for each PM state (indexed by enum
 *             pm_state_e, like nwakeup), or NULL.
 *
 * Returned Value:
 *   OK on success, -EINVAL on bad IRQ.
 *
 ****************************************************************************/

int irq_monitor_get_wakeup_latency(int irq,
                                   FAR clock_t *lat,
                                   FAR clock_t *lat_max)
{
  int ndx = IRQ_TO_NDX(irq);
  int i;

  if (ndx < 0 || ndx >= NUSER_IRQS)
    {
      return -EINVAL;
    }

  if (lat != NULL)
    {
      *lat = g_irqvector[ndx].wakeup_lat;
    }

  if (lat_max != NULL)
    {
      for (i = 0; i < PM_COUNT; i++)
        {
          lat_max[i] = g_irqvector[ndx].wakeup_lat_max[i];
        }
    }

  return OK;
}
#endif

/****************************************************************************
 * Name: irq_dispatch
 *
 * Description:
 *   This function must be called from the architecture-specific logic in
 *   order to dispatch an interrupt to the appropriate, registered handling
 *   logic.
 *
 ****************************************************************************/

void irq_dispatch(int irq, FAR void *context)
{
#ifdef CONFIG_DEBUG_MM
  struct tcb_s *rtcb = this_task();
  uint32_t heap_check = atomic_read(&rtcb->shared_flags) &
                        TCB_FLAG_HEAP_CHECK;
#endif
  xcpt_t vector = irq_unexpected_isr;
  FAR void *arg = NULL;
  int ndx = IRQ_TO_NDX(irq);

#if NR_IRQS > 0
  if (ndx >= 0)
    {
#ifdef CONFIG_ARCH_MINIMAL_VECTORTABLE
      if (ndx < CONFIG_ARCH_NUSER_INTERRUPTS)
        {
          if (g_irqvector[ndx].handler)
            {
              vector = g_irqvector[ndx].handler;
              arg    = g_irqvector[ndx].arg;
            }
        }
#else
      if (g_irqvector[ndx].handler)
        {
          vector = g_irqvector[ndx].handler;
          arg    = g_irqvector[ndx].arg;
        }
#endif
    }
#endif

#ifdef CONFIG_CRYPTO_RANDOM_POOL_COLLECT_IRQ_RANDOMNESS
  /* Add interrupt timing randomness to entropy pool */

  add_irq_randomness(irq);
#endif

#ifdef CONFIG_SCHED_INSTRUMENTATION_IRQHANDLER
  /* Notify that we are entering into the interrupt handler */

  sched_note_irq_enter(irq, vector);
#endif

  /* Then dispatch to the interrupt handler */

  CALL_VECTOR(ndx, vector, irq, context, arg);
  UNUSED(ndx);

#ifdef CONFIG_SCHED_INSTRUMENTATION_IRQHANDLER
  /* Notify that we are leaving from the interrupt handler */

  sched_note_irq_leave(irq, vector);
#endif

#ifdef CONFIG_DEBUG_MM
  if (heap_check || (atomic_read(&(this_task()->shared_flags)) &
                     TCB_FLAG_HEAP_CHECK))
    {
      kmm_checkcorruption();
    }
#endif

#if defined(CONFIG_STACKCHECK_MARGIN) && (CONFIG_STACKCHECK_MARGIN > 0) && \
    defined(CONFIG_ARCH_INTERRUPTSTACK) && (CONFIG_ARCH_INTERRUPTSTACK > 0)
  DEBUGASSERT(up_check_intstack(this_cpu(),
              CONFIG_STACKCHECK_MARGIN) == 0);
#endif
}

/****************************************************************************
 * Name: irq_monitor_enable / irq_monitor_disable
 *
 * Description:
 *   Dynamically enable/disable IRQ timing statistics for a specific IRQ.
 *
 ****************************************************************************/

#ifdef CONFIG_SCHED_IRQMONITOR
void irq_monitor_enable(int irq)
{
  int ndx = IRQ_TO_NDX(irq);

  if (ndx >= 0 && ndx < NUSER_IRQS)
    {
      g_irqvector[ndx].monitor = true;
    }
}

void irq_monitor_disable(int irq)
{
  int ndx = IRQ_TO_NDX(irq);

  if (ndx >= 0 && ndx < NUSER_IRQS)
    {
      g_irqvector[ndx].monitor = false;
    }
}

/****************************************************************************
 * Name: irq_monitor_enable_all / irq_monitor_disable_all
 *
 * Description:
 *   Global enable/disable of IRQ statistics collection for all IRQs.
 *   When disabled, no IRQ timing statistics, frequency information, or
 *   counters are updated for any IRQ.
 *
 * Input Parameters:
 *   None
 *
 ****************************************************************************/

void irq_monitor_enable_all(void)
{
  int i;

  for (i = 0; i < NUSER_IRQS; i++)
    {
      g_irqvector[i].monitor = true;
    }
}

void irq_monitor_disable_all(void)
{
  int i;

  for (i = 0; i < NUSER_IRQS; i++)
    {
      g_irqvector[i].monitor = false;
    }
}

/****************************************************************************
 * Name: irq_monitor_get_freq
 *
 * Description:
 *   Query the interrupt frequency (rate) for a specific IRQ.  This is a pure
 *   read; use irq_monitor_reset() to restart the measurement window.
 *
 * Input Parameters:
 *   irq      - The IRQ number to query
 *   freq     - Pointer to store the integer part of frequency
 *              (interrupts/sec). Must not be NULL.
 *   fracfreq - Pointer to store the fractional part (*1000) of
 *              frequency. Can be NULL if not needed.
 *
 * Returned Value:
 *   OK on success, -EINVAL on bad IRQ or NULL freq.
 *
 ****************************************************************************/

int irq_monitor_get_freq(int irq, FAR unsigned long *freq,
                         FAR unsigned long *fracfreq)
{
  int ndx = IRQ_TO_NDX(irq);
  clock_t elapsed;
  unsigned long long intcount;

  if (freq == NULL || ndx < 0 || ndx >= NUSER_IRQS)
    {
      return -EINVAL;
    }

  /* Calculate elapsed perf ticks since last reset */

  elapsed = perf_gettime() - g_irqvector[ndx].start;
  elapsed = elapsed ? elapsed : 1;

  /* freq = count * perf_getfreq() / elapsed
   * Use 64-bit arithmetic to avoid overflow.
   */

  intcount = (uint32_t)atomic_read(&g_irqvector[ndx].count) *
             (unsigned long long)perf_getfreq();
  *freq    = intcount / elapsed;

  if (fracfreq != NULL)
    {
      *fracfreq = (intcount - *freq * elapsed) * 1000 / elapsed;
    }

  return OK;
}

/****************************************************************************
 * Name: irq_monitor_reset
 *
 * Description:
 *   Reset all monitor statistics for a specific IRQ: the frequency window
 *   (start time and interrupt count), the maximum handler execution time,
 *   the preemption count and, when PM is enabled, the per-PM-state wakeup
 *   counters and the wakeup latencies (most recent and per-state maximum).
 *
 * Input Parameters:
 *   irq - The IRQ number to reset.
 *
 * Returned Value:
 *   None.
 *
 ****************************************************************************/

void irq_monitor_reset(int irq)
{
  int ndx = IRQ_TO_NDX(irq);
#ifdef CONFIG_PM
  int i;
#endif

  if (ndx < 0 || ndx >= NUSER_IRQS)
    {
      return;
    }

  g_irqvector[ndx].start = perf_gettime();
  g_irqvector[ndx].time  = 0;
  atomic_set(&g_irqvector[ndx].count, 0);
#ifdef CONFIG_ARCH_IRQPRIO
  atomic_set(&g_irqvector[ndx].nests, 0);
#endif
#ifdef CONFIG_PM
  for (i = 0; i < PM_COUNT; i++)
    {
      atomic_set(&g_irqvector[ndx].nwakeup[i], 0);
      g_irqvector[ndx].wakeup_lat_max[i] = 0;
    }

  g_irqvector[ndx].wakeup_lat = 0;
#endif
}
#endif
