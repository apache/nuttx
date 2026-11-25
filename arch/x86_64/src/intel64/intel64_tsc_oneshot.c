/****************************************************************************
 * arch/x86_64/src/intel64/intel64_tsc_oneshot.c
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
#include <inttypes.h>
#include <stdint.h>
#include <stdbool.h>
#include <time.h>

#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/spinlock.h>
#include <nuttx/timers/oneshot.h>
#include <nuttx/timers/arch_alarm.h>

#include "intel64_lowsetup.h"
#include "x86_64_internal.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define TMR_IRQ IRQ14

/* Value written to IA32_TSC_DEADLINE to disarm the local APIC timer.
 *
 * Intel SDM Vol. 3, "TSC-Deadline Mode": writing 0 to the
 * IA32_TSC_DEADLINE MSR disarms the local-APIC timer.  Do NOT use
 * UINT64_MAX as a "never expire" deadline: a hypervisor translates the
 * guest deadline into a host TSC value by subtracting the (negative)
 * VMX TSC offset, and UINT64_MAX makes that computation wrap around to a
 * timestamp in the past, which arms an immediately expiring timer and
 * livelocks the guest in a timer interrupt storm.
 */

#define TSC_DEADLINE_DISARM (0ull)

/* The driver that the kernel can choose at boot always uses the deadline */

#if defined(CONFIG_ARCH_INTEL64_HPET_ALARM_TSC) || \
    defined(CONFIG_ARCH_INTEL64_TSC_DEADLINE)
#  define INTEL64_TSC_USE_DEADLINE
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

static clkcnt_t intel64_tsc_max_delay(struct oneshot_lowerhalf_s *lower);
static clkcnt_t intel64_tsc_current(struct oneshot_lowerhalf_s *lower);
static void intel64_tsc_start_absolute(struct oneshot_lowerhalf_s *lower,
                                       clkcnt_t expected);
static void intel64_tsc_start(struct oneshot_lowerhalf_s *lower,
                              clkcnt_t delta);
static void intel64_tsc_cancel(struct oneshot_lowerhalf_s *lower);

static const struct oneshot_operations_s g_intel64_tsc_ops =
{
  .current        = intel64_tsc_current,
  .start          = intel64_tsc_start,
  .start_absolute = intel64_tsc_start_absolute,
  .cancel         = intel64_tsc_cancel,
  .max_delay      = intel64_tsc_max_delay
};

static struct oneshot_lowerhalf_s g_intel64_tsc_lowerhalf =
{
  .ops = &g_intel64_tsc_ops
};

static uint64_t g_tsc_offset;

/* The driver counts in units of 2^g_tsc_shift TSC cycles, because the
 * frequency of a one-shot lower half is 32 bits.
 */

static uint8_t g_tsc_shift;

/****************************************************************************
 * Inline Functions
 ****************************************************************************/

extern unsigned long g_x86_64_timer_freq;

#ifdef CONFIG_ARCH_INTEL64_HAVE_TSC_ADJUST
static inline_function void intel64_tsc_set_offset(uint64_t offset)
{
  uint64_t val = read_msr(MSR_IA32_TSC_ADJUST) + (offset << g_tsc_shift);
  write_msr(MSR_IA32_TSC_ADJUST, val);
}

static inline_function uint64_t intel64_tsc_get_offset(void)
{
  return 0ull;
}
#else
static inline_function void intel64_tsc_set_offset(uint64_t offset)
{
  g_tsc_offset = offset;
}
static inline_function uint64_t intel64_tsc_get_offset(void)
{
  return g_tsc_offset;
}
#endif

static inline_function void intel64_mask_tmr(void)
{
  /* Disable TSC Deadline interrupt */

#ifdef INTEL64_TSC_USE_DEADLINE
  apic_write(APIC_LVTT, TMR_IRQ | APIC_LVTT_TSC_DEADLINE |
             (1 << 16));
#else
  apic_write(APIC_LVTT, TMR_IRQ | (1 << 16));
#endif

  /* Required when using TSC deadline mode. */

  __asm__ volatile("mfence" : : : "memory");
}

static inline_function void intel64_unmask_tmr(void)
{
  /* Enable TSC Deadline interrupt */

#ifdef INTEL64_TSC_USE_DEADLINE
  apic_write(APIC_LVTT, TMR_IRQ | APIC_LVTT_TSC_DEADLINE);
#else
  apic_write(APIC_LVTT, TMR_IRQ);
#endif

  /* Required when using TSC deadline mode. */

  __asm__ volatile("mfence" : : : "memory");
}

static inline_function void intel64_tsc_set_compare(uint64_t deadline)
{
  /* Never write 0 for a real deadline: it stops the timer */

  deadline <<= g_tsc_shift;
  write_msr(MSR_IA32_TSC_DEADLINE, deadline != 0 ? deadline : 1);
}

static inline_function void intel64_tsc_stop(void)
{
  write_msr(MSR_IA32_TSC_DEADLINE, TSC_DEADLINE_DISARM);
}

static inline_function uint64_t intel64_tsc_count(void)
{
  /* We do not need the memory barrier here. */

  return rdtsc() >> g_tsc_shift;
}

#ifndef CONFIG_ARCH_INTEL64_HPET_ALARM_TSC
static inline_function uint64_t intel64_tsc_freq(void)
{
#if CONFIG_ARCH_INTEL64_CORE_FREQ_KHZ == 0
  return g_x86_64_timer_freq;
#else
  return CONFIG_ARCH_INTEL64_CORE_FREQ_KHZ * 1000ull;
#endif
}
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: intel64_tsc_compare_isr
 *
 * Description:
 *   Common timer interrupt callback.  When any oneshot timer interrupt
 *   expires, this function will be called.  It will forward the call to
 *   the next level up.
 *
 * Input Parameters:
 *   oneshot - The state associated with the expired timer
 *
 * Returned Value:
 *   Always returns OK
 *
 ****************************************************************************/

static int intel64_tsc_compare_isr(int irq, void *regs, void *arg)
{
  struct oneshot_lowerhalf_s *priv = &g_intel64_tsc_lowerhalf;

  intel64_tsc_stop();

  /* Then perform the callback */

  oneshot_process_callback(priv);

  return OK;
}

static clkcnt_t intel64_tsc_max_delay(struct oneshot_lowerhalf_s *lower)
{
  /* Keep the deadline away from the top of the 64-bit range so that a
   * hypervisor can still translate it into a host TSC value without
   * wrapping around.  INT64_MAX ticks is more than a century at any
   * realistic TSC frequency.
   */

  return INT64_MAX >> g_tsc_shift;
}

static clkcnt_t intel64_tsc_current(struct oneshot_lowerhalf_s *lower)
{
  /* We do not need memory barrier here. */

  return intel64_tsc_count() + intel64_tsc_get_offset();
}

static void intel64_tsc_start_absolute(struct oneshot_lowerhalf_s *lower,
                                       clkcnt_t expected)
{
  intel64_tsc_set_compare(expected - intel64_tsc_get_offset());
}

static void intel64_tsc_start(struct oneshot_lowerhalf_s *lower,
                              clkcnt_t delta)
{
  /* TSC Deadline is triggered when the counter is less than or equal
   * to the compare value, so it cannot set an overflow value.
   */

  clkcnt_t now      = intel64_tsc_count();
  clkcnt_t expected = now + delta >= now ? now + delta :
                                          INT64_MAX >> g_tsc_shift;

  intel64_tsc_set_compare(expected);
}

static void intel64_tsc_cancel(struct oneshot_lowerhalf_s *lower)
{
  intel64_tsc_stop();
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: oneshot_initialize
 *
 * Description:
 *   Initialize the oneshot timer and return a oneshot lower half driver
 *   instance.
 *
 * Returned Value:
 *   On success, a non-NULL instance of the oneshot lower-half driver is
 *   returned.  NULL is return on any failure.
 *
 ****************************************************************************/

struct oneshot_lowerhalf_s *intel64_tsc_initialize(uint64_t freq)
{
  struct oneshot_lowerhalf_s *priv = &g_intel64_tsc_lowerhalf;

  tmrinfo("oneshot_initialize\n");

  while ((freq >> g_tsc_shift) > UINT32_MAX)
    {
      g_tsc_shift++;
    }

  g_tsc_offset = 0ull - intel64_tsc_count();

  /* Attach handler */

  irq_attach(TMR_IRQ, (xcpt_t)intel64_tsc_compare_isr, NULL);

  intel64_tsc_secondary_init();

  oneshot_count_init(priv, (uint32_t)(freq >> g_tsc_shift));

  tmrinfo("oneshot_initialize ok %p \n", priv);

  return priv;
}

void intel64_tsc_secondary_init(void)
{
  intel64_tsc_set_offset(g_tsc_offset);

  intel64_tsc_stop();
  intel64_unmask_tmr();
}

#ifndef CONFIG_ARCH_INTEL64_HPET_ALARM_TSC
void up_timer_initialize(void)
{
  up_alarm_set_lowerhalf(intel64_tsc_initialize(intel64_tsc_freq()));
}

void intel64_timer_secondary_init(void)
{
  intel64_tsc_secondary_init();
}
#endif
