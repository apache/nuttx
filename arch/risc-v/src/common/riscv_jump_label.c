/****************************************************************************
 * arch/risc-v/src/common/riscv_jump_label.c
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

#include <nuttx/arch.h>
#include <nuttx/atomic.h>
#include <nuttx/jump_label.h>
#include <nuttx/sched.h>

#include <stdint.h>
#include <assert.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* RISC-V instruction encodings:
 *
 * NOP: addi x0, x0, 0 = 0x00000013
 *
 * JAL x0, offset (J-type, unconditional jump, discard return address):
 *   bits[31:12] = imm[20|10:1|11|19:12]
 *   bits[11:7]  = rd = x0 (0)
 *   bits[6:0]   = opcode = 0x6f (JAL)
 *   Range: +/-1 MB (21-bit signed offset, 2-byte aligned)
 */

#define RISCV_INSN_NOP        0x00000013u
#define RISCV_OPCODE_JAL      0x6fu

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

#ifdef CONFIG_SMP
static int riscv_jump_label_fencei(FAR void *arg);
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

#ifdef CONFIG_SMP
static struct cpu_call_data_s g_jump_label_call =
  CPU_CALL_INITIALIZER(riscv_jump_label_fencei, NULL);
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

#ifdef CONFIG_SMP
/****************************************************************************
 * Name: riscv_jump_label_fencei
 *
 * Description:
 *   Run fence.i on the CPU that receives the CPU call, so that its
 *   instruction fetches see the patched site.
 *
 ****************************************************************************/

static int riscv_jump_label_fencei(FAR void *arg)
{
  UNUSED(arg);
  __asm__ volatile ("fence.i" ::: "memory");
  return OK;
}
#endif

/****************************************************************************
 * Name: riscv_gen_jal
 *
 * Description:
 *   Generate a JAL x0, offset instruction (unconditional jump).
 *   J-type encoding (little-endian):
 *     imm[20|10:1|11|19:12] | rd(x0) | opcode(0x6f)
 *
 ****************************************************************************/

static uint32_t riscv_gen_jal(uintptr_t pc, uintptr_t target)
{
  int32_t offset = (int32_t)(target - pc);
  uint32_t imm20;
  uint32_t imm10_1;
  uint32_t imm11;
  uint32_t imm19_12;

  /* JAL range: +/-1 MB, must be 2-byte aligned */

  DEBUGASSERT((offset & 1) == 0);
  DEBUGASSERT(offset >= -1048576 && offset <= 1048574);

  /* J-type immediate encoding:
   *   bit 31    = imm[20]
   *   bits 30:21 = imm[10:1]
   *   bit 20    = imm[11]
   *   bits 19:12 = imm[19:12]
   */

  imm20    = (offset >> 20) & 0x1;
  imm10_1  = (offset >> 1)  & 0x3ff;
  imm11    = (offset >> 11) & 0x1;
  imm19_12 = (offset >> 12) & 0xff;

  return (imm20 << 31) | (imm10_1 << 21) | (imm11 << 20) |
         (imm19_12 << 12) | RISCV_OPCODE_JAL;
}

/****************************************************************************
 * Name: riscv_patch_text
 *
 * Description:
 *   Atomically patch a 4-byte instruction in the text section.
 *   Uses atomic store for single-word write, followed by fence rw,rw
 *   and fence.i to ensure subsequent instruction fetches see the new
 *   instruction.
 *
 *   fence.i only covers the CPU that executes it.  On SMP the other
 *   CPUs are asked to run fence.i through an asynchronous CPU call.
 *   It is not waited for, because static keys may be switched with a
 *   spinlock held and interrupts disabled, where waiting for another CPU
 *   could deadlock.  Until a CPU takes the call it may still run the old
 *   instruction; both the old and the new instruction are complete, valid
 *   instructions.
 *
 ****************************************************************************/

static void riscv_patch_text(FAR atomic_t *addr, uint32_t insn)
{
#ifdef CONFIG_SMP
  cpu_set_t cpuset = (1 << CPU_SETSIZE) - 1;
#endif

  atomic_set(addr, insn);
  __asm__ volatile ("fence rw, rw" ::: "memory");
  __asm__ volatile ("fence.i" ::: "memory");

#ifdef CONFIG_SMP
  /* Include this CPU as well: the caller may have migrated since the
   * fence.i above, and nxsched_cpu_call_async() runs the call directly
   * on the CPU it is invoked on.
   */

  nxsched_cpu_call_async(cpuset, &g_jump_label_call);
#endif
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: up_static_branch_patch
 *
 * Description:
 *   Patch a single jump site: replace NOP with JAL or vice versa.
 *
 *   enable=true  -> write JAL x0, <target>
 *   enable=false -> write NOP
 *
 ****************************************************************************/

void up_static_branch_patch(FAR struct jump_entry_s *entry, bool enable)
{
  uint32_t insn;

  insn = enable ? riscv_gen_jal(entry->code, entry->target) :
                  RISCV_INSN_NOP;

  riscv_patch_text((FAR atomic_t *)entry->code, insn);
}
