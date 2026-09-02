/****************************************************************************
 * arch/arm/src/common/arm_backtrace_unwind.c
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
#include <nuttx/elf.h>
#include <nuttx/debug.h>

#include <stdbool.h>

#include "sched/sched.h"
#include "arm_internal.h"

#ifdef CONFIG_ARCH_ARM_M
#  include "exc_return.h"
#  include "psr.h"
#endif

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Maximum iterations for binary search to prevent infinite loops
 * in case of corrupted .exidx tables. Binary search on 2^20 entries
 * needs only 20 iterations, so 32 is safe for embedded environments.
 */

#define BACKTRACE_MAX_DEPTH 32

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef CONFIG_BUILD_PROTECTED
#define UEXIDX_START ((__EIT_entry *)(USERSPACE->us_unwindstart))
#define UEXIDX_END   ((__EIT_entry *)(USERSPACE->us_unwindend))
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

enum regs
{
#ifdef CONFIG_ARM_THUMB
  FP = 7,
#else
  FP = 11,
#endif /* CONFIG_ARM_THUMB */
  SP = 13,
  LR = 14,
  PC = 15
};

#ifdef CONFIG_ARCH_ARM_M
enum exc_regs
{
  EXC_LR = 5,
  EXC_PC = 6,
};
#endif

/****************************************************************************
 * Private Data Types
 ****************************************************************************/

struct unwind_frame_s
{
  unsigned long fp;
  unsigned long sp;
  unsigned long lr;
  unsigned long pc;

  /* Address of the LR value on the stack */

  unsigned long *lr_addr;

  /* Lowest value of sp allowed */

  unsigned long stack_base;

  /* Highest value of sp allowed */

  unsigned long stack_top;
};

struct unwind_ctrl_s
{
  unsigned long        vrs[16];   /* Virtual register set */
  const unsigned long *insn;      /* Pointer to the current instructions word */
  unsigned long        stack_top; /* Highest value of sp allowed */
  unsigned long       *lr_addr;   /* Address of LR value on the stack */
  int                  entries;   /* Number of entries left to interpret */
  int                  byte;      /* Current byte number in the instructions word */

  /* 1 : Check for stack overflow for each register pop.
   * 0 : Save overhead if there is plenty of stack remaining.
   */

  int check_each_pop;
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/* Convert a prel31 symbol to an absolute address */

#define prel31_to_addr(ptr)  \
  ({  \
  /* Sign-extend to 32 bits */  \
  long offset = (((long)*(ptr)) << 1) >> 1;  \
  (unsigned long)(ptr) + offset;  \
  })

/****************************************************************************
 * Name: search_index
 *
 * Description:
 *  Binary search in the unwind index. The entries are
 *  guaranteed to be sorted in ascending order by the linker.
 *
 *  start    = first entry
 *  origin   = first entry with positive offset
 *             (or stop if there is no such entry)
 *  stop - 1 = last entry
 *
 ****************************************************************************/

nosanitize_address static const struct __EIT_entry *
search_index(unsigned long addr, const struct __EIT_entry *start,
             const struct __EIT_entry *origin,
             const struct __EIT_entry *stop)
{
  unsigned long addr_prel31;
  int iterations = 0;

  /* Only search in the section with the matching sign. This way the
   * prel31 numbers can be compared as unsigned longs.
   */

  if (addr < (unsigned long)start)
    {
      /* Negative offsets: [start; origin) */

      stop = origin;
    }
  else
    {
      /* Positive offsets: [origin; stop) */

      start = origin;
    }

  /* Possible userspace unwind empty */

  if (start == stop)
    {
      return NULL;
    }

  /* Prel31 for address relavive to start */

  addr_prel31 = (addr - (unsigned long)start) & 0x7fffffff;

  while (start < stop - 1)
    {
      const struct __EIT_entry *mid = start + ((stop - start) >> 1);

      /* Guard against infinite loops in corrupted .exidx tables */

      if (++iterations > BACKTRACE_MAX_DEPTH)
        {
          sinfo("search_index: exceeded max iterations at addr 0x%lx, "
                "possible corrupted .exidx table (start=%p, stop=%p)\n",
                addr, start, stop);
          return NULL;
        }

      /* As addr_prel31 is relative to start an offset is needed to
       * make it relative to mid.
       */

      if (addr_prel31 -
          ((unsigned long)mid - (unsigned long)start) < mid->fnoffset)
        {
          stop = mid;
        }
      else
        {
          /* Keep addr_prel31 relative to start */

          addr_prel31 -= ((unsigned long)mid - (unsigned long)start);
          start = mid;
        }
    }

  return (start->fnoffset <= addr_prel31) ? start : NULL;
}

nosanitize_address static const struct __EIT_entry *
unwind_find_origin(const struct __EIT_entry *start,
                   const struct __EIT_entry *stop)
{
  const struct __EIT_entry *mid;
  int iterations = 0;

  while (start < stop)
    {
      /* Guard against infinite loops in corrupted .exidx tables */

      if (++iterations > BACKTRACE_MAX_DEPTH)
        {
          sinfo("unwind_find_origin: exceeded max iterations, "
                "possible corrupted .exidx table (start=%p, stop=%p)\n",
                start, stop);
          return stop;
        }

      mid = start + ((stop - start) >> 1);

      if (mid->fnoffset >= 0x40000000)
        {
          /* Negative offset */

          start = mid + 1;
        }
      else
        {
          /* Positive offset */

          stop = mid;
        }
    }

  return stop;
}

nosanitize_address
static const struct __EIT_entry *unwind_find_entry(unsigned long addr)
{
  static const struct __EIT_entry *origin;
  const __EIT_entry *ret = NULL;

  /* The origin (first .ARM.exidx entry with a positive prel31 offset) is a
   * link-time constant of the read-only unwind table, so cache it instead
   * of recomputing on every lookup.  backtrace_record() reaches here for
   * every frame of every recorded allocation when CONFIG_MM_RECORD_STACK
   * is enabled; the redundant O(log N) binary search it previously ran per
   * frame was a dominant cost on large KASAN debug builds and could stretch
   * heavy allocation phases (e.g. C++ static initialization) past the test
   * framework's busy-loop threshold.  The value is a pure function of
   * read-only data, so the lock-free lazy init is safe: concurrent callers
   * simply recompute the same pointer.
   */

  if (origin == NULL)
    {
      origin = unwind_find_origin(__exidx_start, __exidx_end);
    }

  /* Main unwind table */

  if (addr >= (uintptr_t)_stext && addr < (uintptr_t)_etext)
    {
      ret = search_index(addr, __exidx_start, origin, __exidx_end);
    }
#ifdef CONFIG_BUILD_PROTECTED
  else
    {
      ret = search_index(addr, UEXIDX_START,
                         unwind_find_origin(UEXIDX_START, UEXIDX_END),
                         UEXIDX_END);
    }
#endif

  return ret;
}

nosanitize_address
static unsigned long unwind_get_byte(struct unwind_ctrl_s *ctrl)
{
  unsigned long ret;

  if (ctrl->entries <= 0)
    {
      return 0;
    }

  ret = (*ctrl->insn >> (ctrl->byte * 8)) & 0xff;

  if (ctrl->byte == 0)
    {
      ctrl->insn++;
      ctrl->entries--;
      ctrl->byte = 3;
    }
  else
    {
      ctrl->byte--;
    }

  return ret;
}

/****************************************************************************
 * Name: unwind_pop_register
 *
 * Description:
 *  Before popping a register check whether it is feasible or not
 *
 ****************************************************************************/

nosanitize_address
static int unwind_pop_register(struct unwind_ctrl_s *ctrl,
                               unsigned long **vsp, unsigned int reg)
{
  if (ctrl->check_each_pop)
    {
      if (*vsp >= (unsigned long *)ctrl->stack_top)
        {
          return -1;
        }
    }

  ctrl->vrs[reg] = *(*vsp);
  if (reg == LR)
    {
      ctrl->lr_addr = *vsp;
    }

  (*vsp)++;

  return 0;
}

/****************************************************************************
 * Name: unwind_pop_register
 *
 * Description:
 *  Helper functions to execute the instructions
 *
 ****************************************************************************/

nosanitize_address
static int unwind_exec_pop_subset_r4_to_r13(struct unwind_ctrl_s *ctrl,
                                            unsigned long mask)
{
  unsigned long *vsp = (unsigned long *)ctrl->vrs[SP];
  int load_sp;
  int reg = 4;

  load_sp = mask & (1 << (13 - 4));
  while (mask)
    {
      if ((mask & 1) && unwind_pop_register(ctrl, &vsp, reg))
        {
          return -1;
        }

      mask >>= 1;
      reg++;
    }

  if (!load_sp)
    {
      ctrl->vrs[SP] = (unsigned long)vsp;
    }

  return 0;
}

nosanitize_address
static int unwind_exec_pop_r4_to_rn(struct unwind_ctrl_s *ctrl,
                                    unsigned long content)
{
  unsigned long *vsp = (unsigned long *)ctrl->vrs[SP];
  int reg;

  /* Pop R4-R[4+bbb] */

  for (reg = 4; reg <= 4 + (content & 7); reg++)
    {
      if (unwind_pop_register(ctrl, &vsp, reg))
        {
          return -1;
        }
    }

  if ((content & 0x8) && unwind_pop_register(ctrl, &vsp, 14))
    {
      return -1;
    }

  ctrl->vrs[SP] = (unsigned long)vsp;

  return 0;
}

nosanitize_address
static int unwind_exec_pop_subset_r0_to_r3(struct unwind_ctrl_s *ctrl,
                                           unsigned long mask)
{
  unsigned long *vsp = (unsigned long *)ctrl->vrs[SP];
  int reg = 0;

  /* Pop R0-R3 according to mask */

  while (mask)
    {
      if ((mask & 1) && unwind_pop_register(ctrl, &vsp, reg))
        {
          return -1;
        }

      mask >>= 1;
      reg++;
    }

  ctrl->vrs[SP] = (unsigned long)vsp;

  return 0;
}

nosanitize_address
static unsigned long unwind_decode_uleb128(struct unwind_ctrl_s *ctrl)
{
  unsigned long bytes = 0;
  unsigned long insn;
  unsigned long result = 0;

  /* unwind_get_byte() will advance `ctrl` one instruction at a time, so
   * loop until we get an instruction byte where bit 7 is not set.
   *
   * Note: This decodes a maximum of 4 bytes to output 28 bits data where
   * max is 0xfffffff: that will cover a vsp increment of 1073742336, hence
   * it is sufficient for unwinding the stack.
   */

  do
    {
      insn = unwind_get_byte(ctrl);
      result |= (insn & 0x7f) << (bytes * 7);
      bytes++;
    }
  while (!!(insn & 0x80) && (bytes != sizeof(result)));

  return result;
}

/****************************************************************************
 * Name: unwind_pop_register
 *
 * Description:
 *  Execute the current unwind instruction
 *
 ****************************************************************************/

nosanitize_address
static int unwind_exec_content(struct unwind_ctrl_s *ctrl)
{
  unsigned long content = unwind_get_byte(ctrl);
  int ret = 0;

  if ((content & 0xc0) == 0x00)
    {
      ctrl->vrs[SP] += ((content & 0x3f) << 2) + 4;
    }
  else if ((content & 0xc0) == 0x40)
    {
      ctrl->vrs[SP] -= ((content & 0x3f) << 2) + 4;
    }
  else if ((content & 0xf0) == 0x80)
    {
      unsigned long mask;

      content = (content << 8) | unwind_get_byte(ctrl);
      mask = content & 0x0fff;
      ret = (mask == 0) ? -1 :
            unwind_exec_pop_subset_r4_to_r13(ctrl, mask);
    }
  else if ((content & 0xf0) == 0x90 &&
           (content & 0x0d) != 0x0d)
    {
      ctrl->vrs[SP] = ctrl->vrs[content & 0x0f];
    }
  else if ((content & 0xf0) == 0xa0)
    {
      ret = unwind_exec_pop_r4_to_rn(ctrl, content);
    }
  else if (content == 0xb0)
    {
      if (ctrl->vrs[PC] == 0)
        {
          ctrl->vrs[PC] = ctrl->vrs[LR];
        }

      /* No further processing */

      ctrl->entries = 0;
    }
  else if (content == 0xb1)
    {
      unsigned long mask = unwind_get_byte(ctrl);

      if (mask == 0 || mask & 0xf0)
        {
          ret = -1;
        }
      else
        {
          ret = unwind_exec_pop_subset_r0_to_r3(ctrl, mask);
        }
    }
  else if (content == 0xb2)
    {
      unsigned long uleb128 = unwind_decode_uleb128(ctrl);

      ctrl->vrs[SP] += 0x204 + (uleb128 << 2);
    }
  else if (content == 0xb3 || content == 0xc8 || content == 0xc9)
    {
      unsigned long reg_from;
      unsigned long reg_to;
      unsigned long mask;
      unsigned long *vsp = (unsigned long *)ctrl->vrs[SP];
      int i;

      mask = unwind_get_byte(ctrl);
      if (mask == 0)
        {
          return -1;
        }

      reg_from = (mask & 0xf0) >> 4;
      reg_to = reg_from + (mask & 0x0f);

      if (content == 0xc8)
        {
          reg_from += 16;
          reg_to += 16;
        }

      for (i = reg_from; i <= reg_to; i++)
        {
          vsp += 2;
        }

      if (content == 0xb3)
        {
          vsp++;
        }

      ctrl->vrs[SP] = (unsigned long)vsp;
    }
  else if ((content & 0xf8) == 0xb8 || (content & 0xf8) == 0xd0)
    {
      unsigned long reg_to;
      unsigned long mask = content & 0x07;
      unsigned long *vsp = (unsigned long *)ctrl->vrs[SP];
      int i;

      reg_to = 8 + mask;

      for (i = 8; i <= reg_to; i++)
        {
          vsp += 2;
        }

      if ((content & 0xf8) == 0xb8)
        {
          vsp++;
        }

      ctrl->vrs[SP] = (unsigned long)vsp;
    }
  else
    {
      ret = -1;
    }

  return ret;
}

nosanitize_address
int unwind_frame(struct unwind_frame_s *frame)
{
  const struct __EIT_entry *entry;
  struct unwind_ctrl_s ctrl;

  entry = unwind_find_entry(frame->pc);
  if (!entry || entry->content == 1)
    {
      return -1;
    }

  ctrl.vrs[FP] = frame->fp;
  ctrl.vrs[SP] = frame->sp;
  ctrl.vrs[LR] = frame->lr;
  ctrl.vrs[PC] = 0;
  ctrl.stack_top = frame->stack_top;
  ctrl.lr_addr = NULL;

  if (frame->pc == prel31_to_addr(&entry->fnoffset))
    {
      /* Unwinding is tricky when we're halfway through the prologue,
       * since the stack frame that the unwinder expects may not be
       * fully set up yet. However, one thing we do know for sure is
       * that if we are unwinding from the very first instruction of
       * a function, we are still effectively in the stack frame of
       * the caller, and the unwind info has no relevance yet.
       */

      if (frame->pc == frame->lr)
        {
          return -1;
        }

      frame->pc = frame->lr;

      return 0;
    }
  else if ((entry->content & 0x80000000) == 0)
    {
      /* Prel31 to the unwind table */

      ctrl.insn = (unsigned long *)prel31_to_addr(&entry->content);
    }
  else if ((entry->content & 0xff000000) == 0x80000000)
    {
      /* Only personality routine 0 supported in the index */

      ctrl.insn = &entry->content;
    }
  else
    {
      return -1;
    }

  /* Check the personality routine */

  if (((uintptr_t)ctrl.insn & 0x3) != 0)
    {
      return -1;
    }
  else if ((*ctrl.insn & 0xff000000) == 0x80000000)
    {
      ctrl.byte = 2;
      ctrl.entries = 1;
    }
  else if ((*ctrl.insn & 0xff000000) == 0x81000000)
    {
      ctrl.byte = 1;
      ctrl.entries = 1 + ((*ctrl.insn & 0x00ff0000) >> 16);
    }
  else
    {
      return -1;
    }

  ctrl.check_each_pop = 0;

  while (ctrl.entries > 0)
    {
      int urc;

      if ((ctrl.stack_top - ctrl.vrs[SP]) < sizeof(ctrl.vrs))
        {
          ctrl.check_each_pop = 1;
        }

      urc = unwind_exec_content(&ctrl);
      if (urc < 0)
        {
          return urc;
        }

      if (ctrl.vrs[SP] < frame->stack_base ||
          ctrl.vrs[SP] > ctrl.stack_top)
        {
          return -1;
        }
    }

  if (ctrl.vrs[PC] == 0)
    {
      ctrl.vrs[PC] = ctrl.vrs[LR];
    }

  /* Check for infinite loop */

  if (frame->pc == ctrl.vrs[PC] && frame->sp == ctrl.vrs[SP])
    {
      return -1;
    }

  frame->fp = ctrl.vrs[FP];
  frame->sp = ctrl.vrs[SP];
  frame->lr = ctrl.vrs[LR];
  frame->pc = ctrl.vrs[PC];
  frame->lr_addr = ctrl.lr_addr;

  return 0;
}

#ifdef CONFIG_ARCH_ARM_M
/****************************************************************************
 * Name: unwind_step_exc_frame
 *
 * Description:
 *  Detect and step across a Cortex-M hardware exception frame.
 *
 *  When an unwind step lands on an exception handler boundary, the LR
 *  is an EXC_RETURN magic value (bits[31:7] all 1) rather than a real
 *  return address.  The bytes immediately above the current SP are not
 *  a function frame but the hardware-stacked exception frame
 *  (R0,R1,R2,R3,R12,LR,PC,xPSR [+ FP context]).  Continuing to
 *  interpret it with .ARM.exidx unwind bytecode produces garbage and,
 *  in the worst case, infinite loops when the garbage happens to land
 *  on a valid function address.
 *
 *  This helper recognises that situation, manually pulls PC/LR from
 *  the exception frame, advances SP past it (including FP context and
 *  the optional 4-byte alignment padding signalled by xPSR bit 9), and
 *  hands the frame back to the regular unwinder so it can continue
 *  with the interrupted function.
 *
 *  Returns true if an exception frame was consumed.
 *
 ****************************************************************************/

static bool unwind_step_exc_frame(struct unwind_frame_s *frame)
{
  /* Word offsets within the hardware-stacked exception frame.  REG_R0
   * is the first stacked register, so subtracting REG_R0 from any
   * other REG_xxx (defined in arch/irq.h via the per-arch irq.h)
   * yields its offset in the exception frame.
   */

  unsigned long lr_off   = (REG_R14  - REG_R0) * 4;
  unsigned long pc_off   = (REG_R15  - REG_R0) * 4;
  unsigned long xpsr_off = (REG_XPSR - REG_R0) * 4;

  /* Basic frame: R0-R3, R12, LR, PC, xPSR (HW_INT_REGS words).
   * Extended frame: + S0-S15, FPSCR, reserved (HW_FPU_REGS more words).
   */

  unsigned long basic_size    = 4 * HW_INT_REGS;
  unsigned long extended_size = 4 * HW_XCPT_REGS;

  unsigned long sp = frame->sp;
  unsigned long xpsr;
  unsigned long size;

  if ((frame->lr & EXC_RETURN_HIGH_BITS) != EXC_RETURN_HIGH_BITS)
    {
      return false;
    }

  /* Make sure the basic exception frame fits inside the current stack. */

  if (sp < frame->stack_base ||
      sp + basic_size > frame->stack_top)
    {
      return false;
    }

  xpsr = *(unsigned long *)(sp + xpsr_off);

  /* STD_CONTEXT bit: 1 = basic frame, 0 = extended frame. */

  size = (frame->lr & EXC_RETURN_STD_CONTEXT) ? basic_size : extended_size;

  if (xpsr & ARM_XPSR_SPREALIGN)
    {
      size += 4;
    }

  if (sp + size > frame->stack_top)
    {
      return false;
    }

  frame->pc = *(unsigned long *)(sp + pc_off);
  frame->lr = *(unsigned long *)(sp + lr_off);
  frame->sp = sp + size;

  return true;
}
#endif

nosanitize_address
static int backtrace_unwind(struct unwind_frame_s *frame,
                            void **buffer, int size, int *skip)
{
  const struct __EIT_entry *entry;
  int cnt = 0;

  if (frame->pc && cnt < size && (*skip)-- <= 0)
    {
      buffer[cnt++] = (void *)((frame->pc & ~1) - 2);
    }

  while (cnt < size)
    {
#ifdef CONFIG_ARCH_ARM_M
      /* If the previous step left us with an EXC_RETURN magic value in
       * LR, the next bytes on the stack are a hardware exception frame
       * rather than a function frame.  Step across it so the unwinder
       * resumes inside the interrupted function.
       */

      if (unwind_step_exc_frame(frame))
        {
          if (frame->pc < 0x10)
            {
              break;
            }

          if ((*skip)-- <= 0)
            {
              unsigned long pc = (frame->pc & ~1) - 2;

              if (cnt > 0 && (void *)pc == buffer[cnt - 1])
                {
                  break;
                }

              buffer[cnt++] = (void *)pc;
              if (cnt >= size)
                {
                  break;
                }
            }

          /* Fall through to keep unwinding the interrupted function. */
        }
#endif

      if (unwind_frame(frame) < 0 || frame->pc < 0x10)
        {
          break;
        }

      entry = unwind_find_entry(frame->pc);
      if (entry == NULL || entry->content == 1)
        {
          break;
        }

      if ((*skip)-- <= 0)
        {
          frame->pc = (frame->pc & ~1) - 2;

          if (cnt > 0 && (void *)frame->pc == buffer[cnt - 1])
            {
              /* No progress: same PC as previous frame.  Bail out to
               * avoid an infinite loop when the unwind info repeatedly
               * resolves to the same address (e.g. corrupted stack
               * during a nested fault).
               */

              break;
            }

          buffer[cnt++] = (void *)frame->pc;
        }
    }

  return cnt > 0 ? cnt : 0;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: up_backtrace
 *
 * Description:
 *  up_backtrace()  returns  a backtrace for the TCB, in the array
 *  pointed to by buffer.  A backtrace is the series of currently active
 *  function calls for the program.  Each item in the array pointed to by
 *  buffer is of type void *, and is the return address from the
 *  corresponding stack frame.  The size argument specifies the maximum
 *  number of addresses that can be stored in buffer.   If  the backtrace is
 *  larger than size, then the addresses corresponding to the size most
 *  recent function calls are returned; to obtain the complete backtrace,
 *  make sure that buffer and size are large enough.
 *
 * Input Parameters:
 *   tcb    - Address of the task's TCB
 *   buffer - Return address from the corresponding stack frame
 *   size   - Maximum number of addresses that can be stored in buffer
 *   skip   - number of addresses to be skipped
 *
 * Returned Value:
 *   up_backtrace() returns the number of addresses returned in buffer
 *
 * Assumptions:
 *   Have to make sure tcb keep safe during function executing, it means
 *   1. Tcb have to be self or not-running.  In SMP case, the running task
 *      PC & SP cannot be backtrace, as whose get from tcb is not the newest.
 *   2. Tcb have to keep not be freed.  In task exiting case, have to
 *      make sure the tcb get from pid and up_backtrace in one critical
 *      section procedure.
 *
 ****************************************************************************/

nosanitize_address
int up_backtrace(struct tcb_s *tcb,
                 void **buffer, int size, int skip)
{
  struct tcb_s *rtcb = running_task();
  struct unwind_frame_s frame;
  int ret;

  if (size <= 0 || !buffer)
    {
      return 0;
    }

  if (tcb == NULL || tcb == rtcb)
    {
      tcb = rtcb;
      frame.fp = (unsigned long)__builtin_frame_address(0);
      frame.lr = (unsigned long)__builtin_return_address(0);
      frame.sp = frame.fp;
      frame.stack_base = (unsigned long)rtcb->stack_base_ptr;
      frame.stack_top = frame.stack_base + rtcb->adj_stack_size;

      /* Use up_getpc() to obtain a PC inside the function body rather
       * than the function entry address. Using &up_backtrace would
       * match the function start, causing unwind_frame() to take the
       * "first instruction" early-return path which skips the exidx
       * unwind and leaves frame->sp stale.
       */

      frame.pc = up_getpc();

      if (up_interrupt_context())
        {
#if CONFIG_ARCH_INTERRUPTSTACK > 7
          frame.stack_base = up_get_intstackbase(this_cpu());
          frame.stack_top = frame.stack_base + INTSTACK_SIZE;
#endif /* CONFIG_ARCH_INTERRUPTSTACK > 7 */

          ret = backtrace_unwind(&frame, buffer, size, &skip);
          if (ret < size)
            {
#ifdef CONFIG_ARCH_ARM_M
              if (frame.lr == EXC_RETURN_THREAD)
                {
                  uint32_t *stack_ptr = (uint32_t *)getpsp();

                  frame.sp = (uint32_t)stack_ptr + HW_XCPT_SIZE;
                  frame.pc = stack_ptr[EXC_PC];
                  frame.lr = stack_ptr[EXC_LR];
                }
              else
#endif
              if (running_regs())
                {
                  frame.fp = ((uint32_t *)running_regs())[REG_FP];
                  frame.sp = ((uint32_t *)running_regs())[REG_SP];
                  frame.pc = ((uint32_t *)running_regs())[REG_PC];
                  frame.lr = ((uint32_t *)running_regs())[REG_LR];
                }
              else
                {
                  return ret;
                }

              frame.stack_base = (unsigned long)rtcb->stack_base_ptr;
              frame.stack_top = frame.stack_base + rtcb->adj_stack_size;
              ret += backtrace_unwind(&frame, &buffer[ret],
                                      size - ret, &skip);
            }
        }
      else
        {
          ret = backtrace_unwind(&frame, buffer, size, &skip);
        }
    }
  else
    {
      uint32_t *regs = (uint32_t *)tcb->xcp.regs;

      if (regs == NULL)
        {
          return 0;
        }

      frame.fp = regs[REG_FP];
      frame.sp = regs[REG_SP];
      frame.lr = regs[REG_LR];
      frame.pc = regs[REG_PC];
      frame.stack_base = (unsigned long)tcb->stack_base_ptr;
      frame.stack_top = frame.stack_base + tcb->adj_stack_size;

      ret = backtrace_unwind(&frame, buffer, size, &skip);
    }

#ifdef CONFIG_LIB_SYSCALL
  for (int i = tcb->xcp.nsyscalls - 1; ret < size && i >= 0; i--)
    {
      frame.pc = tcb->xcp.syscall[i].sysreturn;
      frame.sp = tcb->xcp.syscall[i].sp;
      frame.fp = tcb->xcp.syscall[i].fp;
      frame.lr = tcb->xcp.syscall[i].lr;
      ret += backtrace_unwind(&frame, &buffer[ret], size - ret, &skip);
    }
#endif

  return ret;
}
