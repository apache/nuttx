/****************************************************************************
 * arch/arm/src/arm_a_r/arm_tcbinfo.c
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

#include <nuttx/sched.h>
#include <arch/irq.h>
#include <sys/param.h>

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct reginfo_s g_reginfo[] =
{
  REGINFO_AUTO("r0",   4, 0,  TCB_REG_OFF(REG_R0)),
  REGINFO_AUTO("r1",   4, 1,  TCB_REG_OFF(REG_R1)),
  REGINFO_AUTO("r2",   4, 2,  TCB_REG_OFF(REG_R2)),
  REGINFO_AUTO("r3",   4, 3,  TCB_REG_OFF(REG_R3)),
  REGINFO_AUTO("r4",   4, 4,  TCB_REG_OFF(REG_R4)),
  REGINFO_AUTO("r5",   4, 5,  TCB_REG_OFF(REG_R5)),
  REGINFO_AUTO("r6",   4, 6,  TCB_REG_OFF(REG_R6)),
  REGINFO_AUTO("r7",   4, 7,  TCB_REG_OFF(REG_R7)),
  REGINFO_AUTO("r8",   4, 8,  TCB_REG_OFF(REG_R8)),
  REGINFO_AUTO("r9",   4, 9,  TCB_REG_OFF(REG_R9)),
  REGINFO_AUTO("r10",  4, 10, TCB_REG_OFF(REG_R10)),
  REGINFO_AUTO("r11",  4, 11, TCB_REG_OFF(REG_R11)),
  REGINFO_AUTO("r12",  4, 12, TCB_REG_OFF(REG_R12)),
  REGINFO_AUTO("sp",   4, 13, TCB_REG_OFF(REG_R13)),
  REGINFO_AUTO("lr",   4, 14, TCB_REG_OFF(REG_R14)),
  REGINFO_AUTO("pc",   4, 15, TCB_REG_OFF(REG_R15)),

  REGINFO_AUTO("cpsr", 4, 41, TCB_REG_OFF(REG_CPSR)),

#if defined(CONFIG_ARCH_FPU) || defined(CONFIG_ARM_DPFPU32)
#  ifdef CONFIG_ARCH_FPU
  REGINFO_AUTO("d0",  8, 42, TCB_REG_OFF(REG_D0)),
  REGINFO_AUTO("d1",  8, 43, TCB_REG_OFF(REG_D1)),
  REGINFO_AUTO("d2",  8, 44, TCB_REG_OFF(REG_D2)),
  REGINFO_AUTO("d3",  8, 45, TCB_REG_OFF(REG_D3)),
  REGINFO_AUTO("d4",  8, 46, TCB_REG_OFF(REG_D4)),
  REGINFO_AUTO("d5",  8, 47, TCB_REG_OFF(REG_D5)),
  REGINFO_AUTO("d6",  8, 48, TCB_REG_OFF(REG_D6)),
  REGINFO_AUTO("d7",  8, 49, TCB_REG_OFF(REG_D7)),
  REGINFO_AUTO("d8",  8, 50, TCB_REG_OFF(REG_D8)),
  REGINFO_AUTO("d9",  8, 51, TCB_REG_OFF(REG_D9)),
  REGINFO_AUTO("d10",  8, 52, TCB_REG_OFF(REG_D10)),
  REGINFO_AUTO("d11",  8, 53, TCB_REG_OFF(REG_D11)),
  REGINFO_AUTO("d12",  8, 54, TCB_REG_OFF(REG_D12)),
  REGINFO_AUTO("d13",  8, 55, TCB_REG_OFF(REG_D13)),
  REGINFO_AUTO("d14",  8, 56, TCB_REG_OFF(REG_D14)),
  REGINFO_AUTO("d15",  8, 57, TCB_REG_OFF(REG_D15)),
#  endif

#  ifdef CONFIG_ARM_DPFPU32
  REGINFO_AUTO("d16",  8, 58, TCB_REG_OFF(REG_D16)),
  REGINFO_AUTO("d17",  8, 59, TCB_REG_OFF(REG_D17)),
  REGINFO_AUTO("d18",  8, 60, TCB_REG_OFF(REG_D18)),
  REGINFO_AUTO("d19",  8, 61, TCB_REG_OFF(REG_D19)),
  REGINFO_AUTO("d20",  8, 62, TCB_REG_OFF(REG_D20)),
  REGINFO_AUTO("d21",  8, 63, TCB_REG_OFF(REG_D21)),
  REGINFO_AUTO("d22",  8, 64, TCB_REG_OFF(REG_D22)),
  REGINFO_AUTO("d23",  8, 65, TCB_REG_OFF(REG_D23)),
  REGINFO_AUTO("d24",  8, 66, TCB_REG_OFF(REG_D24)),
  REGINFO_AUTO("d25",  8, 67, TCB_REG_OFF(REG_D25)),
  REGINFO_AUTO("d26",  8, 68, TCB_REG_OFF(REG_D26)),
  REGINFO_AUTO("d27",  8, 69, TCB_REG_OFF(REG_D27)),
  REGINFO_AUTO("d28",  8, 70, TCB_REG_OFF(REG_D28)),
  REGINFO_AUTO("d29",  8, 71, TCB_REG_OFF(REG_D29)),
  REGINFO_AUTO("d30",  8, 72, TCB_REG_OFF(REG_D30)),
  REGINFO_AUTO("d31",  8, 73, TCB_REG_OFF(REG_D31)),
#  endif

#  ifdef CONFIG_ARCH_FPU
  REGINFO_AUTO("fpscr", 4, 74, TCB_REG_OFF(REG_FPSCR)),
#  endif
#endif
};

/****************************************************************************
 * Public Data
 ****************************************************************************/

const struct tcbinfo_s g_tcbinfo used_data =
{
  .pid_off        = TCB_PID_OFF,
  .state_off      = TCB_STATE_OFF,
  .pri_off        = TCB_PRI_OFF,
  .name_off       = TCB_NAME_OFF,
  .stack_off      = TCB_STACK_OFF,
  .stack_size_off = TCB_STACK_SIZE_OFF,
  .regs_off       = TCB_REGS_OFF,
  .regs_num       = nitems(g_reginfo),
  {
    .reginfo = g_reginfo,
  },
};

/****************************************************************************
 * Public Functions
 ****************************************************************************/
