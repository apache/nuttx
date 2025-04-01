/****************************************************************************
 * arch/tricore/include/arch.h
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

/* This file should never be included directly but, rather,
 * only indirectly through nuttx/arch.h
 */

#ifndef __ARCH_TRICORE_INCLUDE_ARCH_H
#define __ARCH_TRICORE_INCLUDE_ARCH_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#ifndef __ASSEMBLY__
#  include <stdint.h>
#  include <stddef.h>
#endif

#include <arch/barriers.h>
#include <arch/csfr.h>
#ifdef CONFIG_ARCH_JUMP_LABEL
#  include <arch/jump_label.h>
#endif

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Initial PSW values */

#define TRICORE_PSW_IS      0xb80   /* CDE | GW | IS | supervisor */
#define TRICORE_PSW_DEFAULT 0x980   /* CDE | GW | supervisor */

/* Address <--> Context Save Areas */

#define tricore_csa2addr(csa) ((uintptr_t *)((((csa) & 0x000F0000) << 12) \
                                             | (((csa) & 0x0000FFFF) << 6)))
#define tricore_addr2csa(addr) ((uintptr_t)(((((uintptr_t)(addr)) & 0xF0000000) >> 12) \
                                            | (((uintptr_t)(addr) & 0x003FFFC0) >> 6)))

/* Read and write global address registers */

#ifdef CONFIG_TRICORE_TOOLCHAIN_TASKING
#  define read_sysreg(reg)                                                 \
    ({                                                                     \
      uint32_t __val;                                                      \
      __asm__ __volatile__("mov.d\t %0, "#reg"" : "=d" (__val)            \
                           :: "memory");                                   \
      __val;                                                               \
    })

#  define write_sysreg(__val, reg)                                         \
    ({                                                                     \
      __asm__ __volatile__("mov.a\t "#reg", %0" :: "d" (__val)             \
                           : "memory");                                    \
    })
#else
#  define read_sysreg(reg)                                                 \
    ({                                                                     \
      uint32_t __val;                                                      \
      __asm__ __volatile__("mov.d\t %0, %%"#reg"" : "=d" (__val)          \
                           :: "memory");                                   \
      __val;                                                               \
    })

#  define write_sysreg(__val, reg)                                         \
    ({                                                                     \
      __asm__ __volatile__("mov.a\t %%"#reg", %0" :: "d" (__val)          \
                           : "memory");                                    \
    })
#endif

/* TASKING mis-compiles output-only volatile mfcr asm; use its builtins. */

#ifdef CONFIG_TRICORE_TOOLCHAIN_TASKING
#  define tricore_mtcr(reg, val) __mtcr((reg), (int)(uintptr_t)(val))
#  define tricore_mfcr(reg)      (__mfcr(reg))
#else
#  define tricore_mtcr(reg, val)                                           \
    ({                                                                     \
      __asm__ __volatile__ ("mtcr %0,%1\n\t"::"i"(reg),"d"(val):"memory"); \
    })

#  define tricore_mfcr(reg)                                                \
    ({                                                                     \
      uint32_t __val;                                                      \
      __asm__ __volatile__ ("mfcr %0,%1": "=d" (__val) :"i"(reg):          \
                            "memory");                                     \
      __val;                                                               \
    })
#endif

/* Return from a handler that the trap or interrupt vector entered with
 * jli, to the vector code at A11.
 */

#ifdef CONFIG_TRICORE_TOOLCHAIN_TASKING
#  define tricore_jump_backto_link() \
     __asm__ __volatile__ ("ji a11" : : : "a11")
#else
#  define tricore_jump_backto_link() \
     __asm__ __volatile__ ("ji %a11")
#endif

#ifdef CONFIG_PERCPU_SECTION
#  define up_this_cpu_var(v) (v)
#endif

/****************************************************************************
 * Public Types
 ****************************************************************************/

#ifndef __ASSEMBLY__
#ifdef CONFIG_ARCH_ADDRENV
/* The task group resources are retained in a single structure, task_group_s
 * that is defined in the header file nuttx/include/nuttx/sched.h. The type
 * arch_addrenv_t must be defined by platform specific logic in
 * nuttx/arch/<architecture>/include/arch.h.
 *
 * These tables would hold the physical address of the level 2 page tables.
 * All would be initially NULL and would not be backed up with physical
 * memory until mappings in the level 2 page table are required.
 */

#ifdef CONFIG_ARCH_USE_MPU
struct arch_addrenv_s
{
  uintptr_t text;
  size_t    textsize;
  uintptr_t data;
  size_t    datasize;
  uintptr_t heap;
  size_t    heapsize;
};
#endif

typedef struct arch_addrenv_s arch_addrenv_t;
#endif
#endif /* __ASSEMBLY__ */

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__
#if defined(CONFIG_BUILD_FLAT) && defined(CONFIG_ARCH_ADDRENV)

/****************************************************************************
 * Name: up_addrenv_enter_kernel
 *
 * Description:
 *   Enter kernel address environment.
 *
 ****************************************************************************/

#define up_addrenv_enter_kernel() \
do \
  { \
    irqstate_t _flags = up_irq_save(); \
    mpu_control(false); \
    mpu_set_active_set(MPU_KSET); \
    mpu_control(true); \
    up_irq_restore(_flags); \
  } \
while (0)

/****************************************************************************
 * Name: up_addrenv_leave_kernel
 *
 * Description:
 *   Leave kernel address environment.
 *
 ****************************************************************************/

#define up_addrenv_leave_kernel() \
do \
  { \
    irqstate_t _flags = up_irq_save(); \
    struct tcb_s *tcb_ = nxsched_self(); \
    if (tcb_ && tcb_->group && tcb_->group->tg_addrenv_own != NULL && \
        tcb_->group->tg_addrenv_own->addrenv.data) \
      { \
        mpu_control(false); \
        mpu_set_active_set(MPU_APP_SET); \
        mpu_control(true); \
      } \
    up_irq_restore(_flags); \
  } \
while (0)

#endif

/****************************************************************************
 * Included Files
 ****************************************************************************/

/* Add mpu.h later to avoid circular dependency of percpu */

#include <arch/irq.h>
#include <arch/mpu.h>

#endif /* __ASSEMBLY__ */

#ifdef __cplusplus
extern "C"
{
#endif

#ifdef __cplusplus
}
#endif

#endif /* __ARCH_TRICORE_INCLUDE_ARCH_H */
