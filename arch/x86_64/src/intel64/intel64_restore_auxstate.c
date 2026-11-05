/****************************************************************************
 * arch/x86_64/src/intel64/intel64_restore_auxstate.c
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
#include <nuttx/sched.h>

#include <arch/arch.h>
#include <arch/irq.h>
#include <arch/io.h>

#include "x86_64_internal.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: x86_64_restore_auxstate
 *
 * Description:
 *   This function performs some additional action required to complete the
 *   CTX on intel64 processor.
 *
 ****************************************************************************/

void x86_64_restore_auxstate(struct tcb_s *rtcb)
{
  /* Set PCID, avoid TLB flush */

#ifdef CONFIG_ARCH_INTEL64_HAVE_PCID
  set_pcid(rtcb->pid);
#endif
}

/****************************************************************************
 * Name: x86_64_switch_ugsbase
 *
 * Description:
 *   While the kernel runs, MSR_KERNELGS_BASE has the GS base of the user
 *   code of the thread that runs.  Save it for the thread rtcb, which can be
 *   NULL, and load the one of the thread tcb.  Almost no program changes its
 *   GS base, so the write, which is slow, is rarely necessary.
 *
 ****************************************************************************/

#ifdef CONFIG_BUILD_KERNEL
void x86_64_switch_ugsbase(struct tcb_s *rtcb, struct tcb_s *tcb)
{
  uint64_t base = read_msr(MSR_KERNELGS_BASE);

  if (rtcb != NULL)
    {
      rtcb->xcp.ugsbase = base;
    }

  if (tcb->xcp.ugsbase != base)
    {
      write_msr(MSR_KERNELGS_BASE, tcb->xcp.ugsbase);
    }
}
#endif
