/****************************************************************************
 * arch/xtensa/src/common/xtensa_tcbinfo.c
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
  REGINFO_AUTO("pc", 4, 0, TCB_REG_OFF(REG_PC)),
  REGINFO_AUTO("ps", 4, 1, TCB_REG_OFF(REG_PS)),
#if XCHAL_HAVE_LOOPS != 0
  REGINFO_AUTO("lbeg", 4, 2, TCB_REG_OFF(REG_LBEG)),
  REGINFO_AUTO("lend", 4, 3, TCB_REG_OFF(REG_LEND)),
  REGINFO_AUTO("lcount", 4, 4, TCB_REG_OFF(REG_LCOUNT)),
#endif
  REGINFO_AUTO("sar", 4, 8, TCB_REG_OFF(REG_SAR)),
  REGINFO_AUTO("a0", 4, 67, TCB_REG_OFF(REG_A0)),
  REGINFO_AUTO("a1", 4, 68, TCB_REG_OFF(REG_A1)),
  REGINFO_AUTO("a2", 4, 69, TCB_REG_OFF(REG_A2)),
  REGINFO_AUTO("a3", 4, 70, TCB_REG_OFF(REG_A3)),
  REGINFO_AUTO("a4", 4, 71, TCB_REG_OFF(REG_A4)),
  REGINFO_AUTO("a5", 4, 72, TCB_REG_OFF(REG_A5)),
  REGINFO_AUTO("a6", 4, 73, TCB_REG_OFF(REG_A6)),
  REGINFO_AUTO("a7", 4, 74, TCB_REG_OFF(REG_A7)),
  REGINFO_AUTO("a8", 4, 75, TCB_REG_OFF(REG_A8)),
  REGINFO_AUTO("a9", 4, 76, TCB_REG_OFF(REG_A9)),
  REGINFO_AUTO("a10", 4, 77, TCB_REG_OFF(REG_A10)),
  REGINFO_AUTO("a11", 4, 78, TCB_REG_OFF(REG_A11)),
  REGINFO_AUTO("a12", 4, 79, TCB_REG_OFF(REG_A12)),
  REGINFO_AUTO("a13", 4, 80, TCB_REG_OFF(REG_A13)),
  REGINFO_AUTO("a14", 4, 81, TCB_REG_OFF(REG_A14)),
  REGINFO_AUTO("a15", 4, 82, TCB_REG_OFF(REG_A15)),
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
  .regs_num       = COMMON_CTX_REGS,
  {
    .reginfo = g_reginfo,
  },
};

/****************************************************************************
 * Public Functions
 ****************************************************************************/
