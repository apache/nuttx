/****************************************************************************
 * arch/risc-v/include/arch.h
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

#ifndef __ARCH_RISCV_INCLUDE_ARCH_H
#define __ARCH_RISCV_INCLUDE_ARCH_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#ifndef __ASSEMBLY__
#  include <stdint.h>
#  include <stddef.h>
#endif

#include <arch/barriers.h>
#include <arch/csr.h>
#ifdef CONFIG_ARCH_JUMP_LABEL
#  include <arch/jump_label.h>
#endif

/****************************************************************************
 * Pre-processor Prototypes
 ****************************************************************************/

#ifdef CONFIG_PIC

#define PIC_REG         x29
#define PIC_REG_STRING "x29"

#define up_getpicbase(ppicbase) \
do { \
  uintptr_t picbase; \
  __asm__ volatile \
  ( \
    "mv %0, " PIC_REG_STRING \
    : "=r"(picbase) \
    : \
    : \
  ); \
  *(uintptr_t *)ppicbase = picbase; \
} while (0)

#define up_setpicbase(picbase) \
do { \
  uintptr_t _picbase = (uintptr_t)picbase; \
  __asm__ volatile \
  ( \
    "mv " PIC_REG_STRING ", %0" \
    : \
    : "r"(_picbase) \
    : PIC_REG_STRING \
  ); \
} while (0)

#endif /* CONFIG_PIC */

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#if defined(CONFIG_PERCPU_SECTION) && !defined(__ASSEMBLY__)
#  if defined(CONFIG_BUILD_FLAT) || defined(__KERNEL__)
extern struct riscv_percpu_s g_percpu;

/* Cannot include arch/mode.h (arch/risc-v/include/mode.h) to use
 * CSR_SCRATCH directly due to circular inclusion:
 *   arch.h -> mode.h -> nuttx/irq.h -> arch/irq.h -> mode.h (guard)
 * Use CSR_SSCRATCH/CSR_MSCRATCH from arch/csr.h directly instead.
 */

#    ifdef CONFIG_ARCH_USE_S_MODE
#      define RISCV_PERCPU_SCRATCH CSR_SSCRATCH
#    else
#      define RISCV_PERCPU_SCRATCH CSR_MSCRATCH
#    endif
#    define up_this_cpu_var(v) \
       (*(typeof(v) *)((READ_CSR(RISCV_PERCPU_SCRATCH) - \
                        (uintptr_t)&g_percpu) + (uintptr_t)&(v)))
#  endif
#endif

/* The kernel keeps the end of the TLS info of a user thread in its tp
 * register, so user code finds the TLS info without a system call, whatever
 * stack it runs on.  With CONFIG_SCHED_THREAD_LOCAL this is also the thread
 * pointer: the thread local data starts there.  In a flat build this code
 * also runs in threads that do not have this tp.
 */

#if !defined(__ASSEMBLY__) && !defined(__KERNEL__) && \
    !defined(CONFIG_BUILD_FLAT)
#  define up_tls_info() \
    ({ \
      struct tls_info_s *__info; \
      __asm__ __volatile__("mv %0, tp" : "=r" (__info)); \
      __info - 1; \
    })
#endif

/* Provide the maximum amount of page table levels per MMU type */

#ifdef CONFIG_ARCH_MMU_TYPE_SV39
#  define ARCH_PGT_MAX_LEVELS (3)
#elif CONFIG_ARCH_MMU_TYPE_SV32
#  define ARCH_PGT_MAX_LEVELS (2)
#endif

/* Amount of static page tables allocated for an address environment */

#ifdef CONFIG_ARCH_ADDRENV
#  define ARCH_SPGTS          (ARCH_PGT_MAX_LEVELS - 1)
#endif

#ifdef CONFIG_ARCH_RV_ISA_ZIHINTPAUSE
#  define UP_WFE() __asm__ __volatile__ ("pause" ::: "memory")
#  define UP_SEV() __asm__ __volatile__ ("fence rw, rw" ::: "memory")
#endif

#define ARCH_TP_OFFSET        (0)
#define ARCH_TP_PADDING       (0)

/****************************************************************************
 * Public Types
 ****************************************************************************/

#ifdef CONFIG_ARCH_ADDRENV
#ifndef __ASSEMBLY__

/* A task group must have its L1 table in memory always, and the rest can
 * be dynamically committed to memory (and even swapped).
 *
 * In this implementation level tables except the final level N are always
 * kept in static memory, while the level N tables are always dynamically
 * allocated. There is one static page per level in `spgtables[]`.
 *
 * The implications ? They depend on the MMU type.
 *
 * For Sv32 this means that:
 * - A task can not have more than 4GB of memory allocated.
 * - The minimum amount of memory needed for page tables per task is 8K,
 *   which gives access to 4MB of memory. This is plenty for many tasks.
 *
 * For Sv39 this means that:
 * - A task can not have more than 1GB of memory allocated. This should be
 *   plenty enough...
 * - The minimum amount of memory needed for page tables per task is 12K,
 *   which gives access to 2MB of memory. This is plenty for many tasks.
 */

struct arch_addrenv_s
{
  /* Physical addresses of the static page tables (levels N-1) here, these
   * are allocated when a task is created.
   */

  uintptr_t spgtables[ARCH_SPGTS];

  /* The text, data, heap bases and heap size here */

  uintptr_t textvbase;
  uintptr_t datavbase;
  uintptr_t heapvbase;
  size_t    heapsize;

  /* The page directory root (satp) value */

  uintptr_t satp;
};

typedef struct arch_addrenv_s arch_addrenv_t;
#endif /* __ASSEMBLY__ */
#endif /* CONFIG_ARCH_ADDRENV */

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

#ifndef __ASSEMBLY__

/****************************************************************************
 * Name: up_phys_to_cpu / up_cpu_to_phys
 *
 * Description:
 *   Convert between the hart id and the logical CPU number.
 *
 ****************************************************************************/

#ifdef CONFIG_ARCH_CPUID_MAPPING
int up_phys_to_cpu(int hart);
int up_cpu_to_phys(int cpu);
#endif

#endif /* __ASSEMBLY__ */

#ifdef __cplusplus
}
#endif

#endif /* __ARCH_RISCV_INCLUDE_ARCH_H */
