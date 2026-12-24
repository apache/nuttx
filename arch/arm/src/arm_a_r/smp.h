/****************************************************************************
 * arch/arm/src/arm_a_r/smp.h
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

#ifndef __ARCH_ARM_SRC_ARM_A_R_SMP_H
#define __ARCH_ARM_SRC_ARM_A_R_SMP_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <nuttx/irq.h>

#ifndef CONFIG_UP

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* ARM requires at least a 4-byte stack alignment.  For use with EABI and
 * floating point, the stack must be aligned to 8-byte addresses.  We will
 * always use the EABI stack alignment
 */

#define SMP_STACK_SIZE  STACKFRAME_ALIGN_UP(CONFIG_IDLETHREAD_STACKSIZE)
#define SMP_STACK_WORDS (SMP_STACK_SIZE >> 2)

/****************************************************************************
 * Public Data
 ****************************************************************************/

#ifndef __ASSEMBLY__

#if CONFIG_NCPUS > 1
extern uint32_t g_cpu1_idlestack[SMP_STACK_WORDS];
#if CONFIG_NCPUS > 2
extern uint32_t g_cpu2_idlestack[SMP_STACK_WORDS];
#if CONFIG_NCPUS > 3
extern uint32_t g_cpu3_idlestack[SMP_STACK_WORDS];
#if CONFIG_NCPUS > 4
extern uint32_t g_cpu4_idlestack[SMP_STACK_WORDS];
#if CONFIG_NCPUS > 5
extern uint32_t g_cpu5_idlestack[SMP_STACK_WORDS];
#if CONFIG_NCPUS > 6
extern uint32_t g_cpu6_idlestack[SMP_STACK_WORDS];
#if CONFIG_NCPUS > 7
extern uint32_t g_cpu7_idlestack[SMP_STACK_WORDS];
#if CONFIG_NCPUS > 8
#  error This logic needs to extended for CONFIG_NCPUS > 8
#endif /* CONFIG_NCPUS > 8 */
#endif /* CONFIG_NCPUS > 7 */
#endif /* CONFIG_NCPUS > 6 */
#endif /* CONFIG_NCPUS > 5 */
#endif /* CONFIG_NCPUS > 4 */
#endif /* CONFIG_NCPUS > 3 */
#endif /* CONFIG_NCPUS > 2 */
#endif /* CONFIG_NCPUS > 1 */

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: __cpu[n]_start
 *
 * Description:
 *   Boot functions for each CPU (other than CPU0).  These functions set up
 *   the ARM operating mode, the initial stack, and configure co-processor
 *   registers.  At the end of the boot, arm_cpu_boot() is called.
 *
 *   These functions are provided by the common ARMv7-R logic.
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   Do not return.
 *
 ****************************************************************************/

void __start(void);

#if CONFIG_NCPUS > 1
void __cpu1_start(void);
#endif

#if CONFIG_NCPUS > 2
void __cpu2_start(void);
#endif

#if CONFIG_NCPUS > 3
void __cpu3_start(void);
#endif

#if CONFIG_NCPUS > 4
void __cpu4_start(void);
#endif

#if CONFIG_NCPUS > 5
void __cpu5_start(void);
#endif

#if CONFIG_NCPUS > 6
void __cpu6_start(void);
#endif

#if CONFIG_NCPUS > 7
void __cpu7_start(void);
#endif

#if CONFIG_NCPUS > 8
#  error This logic needs to extended for CONFIG_NCPUS > 8
#endif

/****************************************************************************
 * Name: arm_cpu_boot
 *
 * Description:
 *   Chip-specific secondary CPU initialization hook, called by
 *   arm_boot_secondary() after common setup (FPU, PERCPU, MPU, SMP)
 *   is complete. Implement chip-specific logic here such as GIC init,
 *   VBAR setup, etc. This function can return for the common SMP path
 *   to enter the IDLE task, or keep its platform-specific exit sequence.
 *
 * Input Parameters:
 *   cpu - The CPU index.  This is the same value that would be obtained by
 *      calling this_cpu();
 *
 * Returned Value:
 *   None.
 *
 ****************************************************************************/

void arm_cpu_boot(int cpu);

#endif /* __ASSEMBLY__ */
#endif /* !CONFIG_UP */
#endif /* __ARCH_ARM_SRC_ARM_A_R_SMP_H */
