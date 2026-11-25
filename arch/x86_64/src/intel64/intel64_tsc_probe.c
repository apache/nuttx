/****************************************************************************
 * arch/x86_64/src/intel64/intel64_tsc_probe.c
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
#include <stdint.h>
#include <string.h>

#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/compiler.h>
#include <nuttx/debug.h>

#include "intel64_hpet.h"
#include "intel64_lowsetup.h"
#include "x86_64_internal.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define CPUID_HYPERVISOR            (1u << 31) /* CPUID 1, ECX */
#define CPUID_EXTMAX                0x80000000
#define CPUID_POWER                 0x80000007
#define CPUID_POWER_INVTSC          (1u << 8)  /* EDX */

/* The interface of KVM (Documentation/virt/kvm in Linux).  A hypervisor
 * can give it at another base, in steps of 0x100 up to 0x40010000.
 */

#define CPUID_HV_BASE_FIRST         0x40000000
#define CPUID_HV_BASE_LAST          0x40010000
#define CPUID_HV_BASE_STEP          0x100
#define CPUID_KVM_FEATURES          1   /* Leaf after the base */
#define CPUID_KVM_CLOCKSOURCE2      (1u << 3)
#define CPUID_KVM_STABLE            (1u << 24)
#define MSR_KVM_SYSTEM_TIME_NEW     0x4b564d01
#define KVMCLOCK_ENABLE             1
#define KVMCLOCK_TSC_STABLE         (1u << 0)

/* The time for each measure of the TSC against the HPET */

#define MEASURE_NSEC                50000000ull

/* The number of register reads to find a good pair of TSC and HPET values */

#define MEASURE_TRIES               8

/* Stop waiting for a HPET that does not count after this many TSC cycles */

#define MEASURE_MAX_CYCLES          20000000000ull

/* Two measures must agree to 1/2000, and a frequency that the CPU reports
 * must agree with a measure to 1/1000.
 */

#define MEASURE_AGREE               2000
#define REPORT_AGREE                1000

/* A pair is wrong by at most half the time of its HPET read.  A constant
 * read time does not change a measure, but a change of the read time from
 * the first pair to the last one can.  A measure is good only if half of
 * that change is at most 1/20000 (50 ppm) of the measure.
 */

#define MEASURE_COST_AGREE          20000

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* struct pvclock_vcpu_time_info of KVM */

begin_packed_struct struct kvmclock_s
{
  uint32_t version;
  uint32_t pad0;
  uint64_t tsc_timestamp;
  uint64_t system_time;
  uint32_t tsc_to_system_mul;
  int8_t   tsc_shift;
  uint8_t  flags;
  uint8_t  pad[2];
} end_packed_struct;

/****************************************************************************
 * Private Data
 ****************************************************************************/

static volatile struct kvmclock_s g_kvmclock aligned_data(64);

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: intel64_tsc_kvm
 *
 * Description:
 *   Read the clock of KVM.  Under KVM the CPU often does not show the
 *   invariant TSC bit, because a virtual machine can move to another host.
 *   KVM tells it in the flags of its clock if the TSC of this host is
 *   stable.  The clock also gives the frequency of the TSC that the host
 *   uses: it counts nanoseconds as TSC cycles times tsc_to_system_mul /
 *   2^32, shifted by tsc_shift (as Linux reads it in pvclock_tsc_khz()).
 *   Enable the clock for a moment to read it.  KVM writes it before the
 *   guest continues.
 *
 * Input Parameters:
 *   freq - The frequency of the TSC in Hz, or 0 if there is no KVM clock.
 *
 * Returned Value:
 *   true if KVM says that the TSC is stable.
 *
 ****************************************************************************/

static bool intel64_tsc_kvm(FAR uint64_t *freq)
{
  char     sig[12];
  uint32_t base;
  uint32_t eax;
  uint32_t ebx;
  uint32_t ecx;
  uint32_t edx;
  uint32_t version;
  uint32_t mul;
  int8_t   shift;
  bool     stable;

  *freq = 0;

  for (base = CPUID_HV_BASE_FIRST; base < CPUID_HV_BASE_LAST;
       base += CPUID_HV_BASE_STEP)
    {
      x86_64_cpuid(base, 0, &eax, &ebx, &ecx, &edx);
      memcpy(sig, &ebx, 4);
      memcpy(sig + 4, &ecx, 4);
      memcpy(sig + 8, &edx, 4);
      if (memcmp(sig, "KVMKVMKVM\0\0\0", 12) == 0 &&
          eax >= base + CPUID_KVM_FEATURES)
        {
          break;
        }
    }

  if (base >= CPUID_HV_BASE_LAST)
    {
      return false;
    }

  x86_64_cpuid(base + CPUID_KVM_FEATURES, 0, &eax, &ebx, &ecx, &edx);
  if ((eax & CPUID_KVM_CLOCKSOURCE2) == 0)
    {
      return false;
    }

  g_kvmclock.version           = 0;
  g_kvmclock.flags             = 0;
  g_kvmclock.tsc_to_system_mul = 0;
  write_msr(MSR_KVM_SYSTEM_TIME_NEW,
            ((uintptr_t)&g_kvmclock - X86_64_LOAD_OFFSET) |
            KVMCLOCK_ENABLE);
  version = g_kvmclock.version;
  stable  = (eax & CPUID_KVM_STABLE) != 0 &&
            (g_kvmclock.flags & KVMCLOCK_TSC_STABLE) != 0;
  mul     = g_kvmclock.tsc_to_system_mul;
  shift   = g_kvmclock.tsc_shift;
  write_msr(MSR_KVM_SYSTEM_TIME_NEW, 0);

  /* An odd version is a clock that KVM did not write to the end */

  if (mul != 0 && (version & 1) == 0 && shift >= -8 && shift <= 8)
    {
      *freq = (((uint64_t)NSEC_PER_SEC << 32) + mul / 2) / mul;
      *freq = shift < 0 ? *freq << -shift : *freq >> shift;
    }

  return stable;
}

/****************************************************************************
 * Name: intel64_tsc_invariant
 ****************************************************************************/

static bool intel64_tsc_invariant(void)
{
  uint32_t eax;
  uint32_t ebx;
  uint32_t ecx;
  uint32_t edx;

  x86_64_cpuid(CPUID_EXTMAX, 0, &eax, &ebx, &ecx, &edx);
  if (eax >= CPUID_POWER)
    {
      x86_64_cpuid(CPUID_POWER, 0, &eax, &ebx, &ecx, &edx);
      return (edx & CPUID_POWER_INVTSC) != 0;
    }

  return false;
}

/****************************************************************************
 * Name: intel64_tsc_reported
 *
 * Description:
 *   The frequency of the TSC in Hz that the CPU or the hypervisor reports,
 *   or 0.
 *
 * Input Parameters:
 *   cap    - ECX of CPUID leaf 1.
 *   source - The CPUID leaf of the frequency.
 *
 ****************************************************************************/

static uint64_t intel64_tsc_reported(uint32_t cap, FAR const char **source)
{
  uint32_t eax;
  uint32_t ebx;
  uint32_t ecx;
  uint32_t edx;
  uint32_t maxleaf;

  x86_64_cpuid(X86_64_CPUID_VENDOR, 0, &maxleaf, &ebx, &ecx, &edx);
  if (maxleaf >= X86_64_CPUID_TSC)
    {
      x86_64_cpuid(X86_64_CPUID_TSC, 0, &eax, &ebx, &ecx, &edx);
      if (eax != 0 && ebx != 0 && ecx != 0)
        {
          *source = "CPUID 0x15";
          return (uint64_t)ecx * ebx / eax;
        }
    }

  if ((cap & CPUID_HYPERVISOR) != 0)
    {
      x86_64_cpuid(CPUID_HV_BASE_FIRST, 0, &eax, &ebx, &ecx, &edx);
      if (eax >= X86_64_CPUID_TSC_VMWARE)
        {
          x86_64_cpuid(X86_64_CPUID_TSC_VMWARE, 0, &eax, &ebx, &ecx, &edx);
          *source = "CPUID 0x40000010";
          return 1000ull * eax;
        }
    }

  return 0;
}

/****************************************************************************
 * Name: intel64_tsc_pair
 *
 * Description:
 *   Read the HPET counter and the TSC at the same time, as well as possible.
 *   A read of the HPET can be slow and take a variable time, so keep the
 *   fastest of some tries, with the TSC in the middle of the read.
 *
 * Returned Value:
 *   The TSC cycles of the kept read.
 *
 ****************************************************************************/

static uint64_t intel64_tsc_pair(struct intel64_tim_dev_s *hpet,
                                 uint64_t *count, uint64_t *tsc)
{
  uint64_t best = UINT64_MAX;
  int      i;

  for (i = 0; i < MEASURE_TRIES; i++)
    {
      uint64_t t0 = rdtscp();
      uint64_t h  = INTEL64_TIM_GETCOUNTER(hpet);
      uint64_t t1 = rdtscp();

      if (t1 - t0 < best)
        {
          best   = t1 - t0;
          *count = h;
          *tsc   = t0 + (t1 - t0) / 2;
        }
    }

  return best;
}

/****************************************************************************
 * Name: intel64_tsc_measure
 *
 * Description:
 *   Measure the frequency of the TSC against the HPET.
 *
 * Input Parameters:
 *   good - false if the time of the HPET read changed too much during the
 *          measure (MEASURE_COST_AGREE)
 *
 * Returned Value:
 *   The frequency in Hz, or 0 if the HPET does not count.
 *
 ****************************************************************************/

static uint64_t intel64_tsc_measure(struct intel64_tim_dev_s *hpet,
                                    uint32_t period_fs, FAR bool *good)
{
  uint64_t h0;
  uint64_t h1;
  uint64_t t0;
  uint64_t t1;
  uint64_t c0;
  uint64_t c1;
  uint64_t nsec;

  c0 = intel64_tsc_pair(hpet, &h0, &t0);
  do
    {
      c1 = intel64_tsc_pair(hpet, &h1, &t1);
      nsec = (h1 - h0) * period_fs / 1000000;

      if (t1 - t0 > MEASURE_MAX_CYCLES)
        {
          return 0;
        }
    }
  while (nsec < MEASURE_NSEC);

  *good = (c1 > c0 ? c1 - c0 : c0 - c1) / 2 <=
          (t1 - t0) / MEASURE_COST_AGREE;
  return (t1 - t0) * NSEC_PER_SEC / nsec;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: intel64_tsc_probe
 ****************************************************************************/

uint64_t intel64_tsc_probe(FAR const char **source)
{
  struct intel64_tim_dev_s *hpet;
  FAR const char *repsrc = NULL;
  uint32_t period_fs;
  uint32_t eax;
  uint32_t ebx;
  uint32_t ecx;
  uint32_t edx;
  uint64_t reported;
  uint64_t kvm = 0;
  uint64_t m1;
  uint64_t m2;
  uint64_t spread;
  uint64_t diff;
  bool     good1;
  bool     good2;
  bool     stable;

  x86_64_cpuid(X86_64_CPUID_CAP, 0, &eax, &ebx, &ecx, &edx);
  if ((ecx & X86_64_CPUID_01_TSCDEA) == 0)
    {
      *source = "no TSC deadline timer";
      return 0;
    }

  stable = intel64_tsc_invariant();
  if ((ecx & CPUID_HYPERVISOR) != 0)
    {
      stable = intel64_tsc_kvm(&kvm) || stable;
    }

  if (!stable)
    {
      *source = "TSC not stable";
      return 0;
    }

  reported = intel64_tsc_reported(ecx, &repsrc);

  hpet      = intel64_hpet_init(CONFIG_INTEL64_HPET_BASE);
  period_fs = INTEL64_TIM_GETPERIOD(hpet);
  m1        = intel64_tsc_measure(hpet, period_fs, &good1);
  m2        = intel64_tsc_measure(hpet, period_fs, &good2);

  /* A TSC with a rate that changes is of no use, and a HPET that does not
   * count cannot tell.
   */

  if (m1 == 0 || m2 == 0)
    {
      *source = "HPET does not count";
      return 0;
    }

  spread = m1 > m2 ? m1 - m2 : m2 - m1;
  m1     = (m1 + m2) / 2;

  /* Each read of an emulated HPET is a trap to the host.  On a busy host
   * the time of a read can change during a measure, and then the measure
   * is wrong by up to half that change.  Do not use such a measure.  Use
   * the frequency of the clock of KVM if it agrees with the measure to
   * 1/1000, else the HPET as the timer.
   */

  if (!good1 || !good2 || spread > m1 / MEASURE_AGREE)
    {
      diff = kvm > m1 ? kvm - m1 : m1 - kvm;
      if (kvm != 0 && diff <= m1 / REPORT_AGREE)
        {
          *source = "KVM clock";
          return kvm;
        }

      tmrwarn("TSC not used: measured %" PRIu64 " Hz, %" PRIu64 " apart\n",
              m1, spread);
      *source = spread > m1 / MEASURE_AGREE ? "TSC measures differ" :
                "HPET read time changed";
      return 0;
    }

  /* A reported value has no error of the measure.  A wrong one is possible:
   * the measure decides.
   */

  diff = reported > m1 ? reported - m1 : m1 - reported;
  if (reported != 0 && diff <= m1 / REPORT_AGREE)
    {
      *source = repsrc;
      return reported;
    }

  *source = "measured against the HPET";
  return m1;
}
