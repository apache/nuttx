/****************************************************************************
 * include/nuttx/percpu.h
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

#ifndef __INCLUDE_NUTTX_PERCPU_H
#define __INCLUDE_NUTTX_PERCPU_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/compiler.h>
#include <stdbool.h>

#include <arch/arch.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifndef __ASSEMBLY__

/****************************************************************************
 * Name: up_cpu_index
 *
 * Description:
 *   Return the real core number regardless CONFIG_SMP setting
 *
 ****************************************************************************/

#ifndef CONFIG_ARCH_HAVE_MULTICPU
#  define up_cpu_index() 0
#endif /* CONFIG_ARCH_HAVE_MULTICPU */

/****************************************************************************
 * Name: up_phys_to_cpu / up_cpu_to_phys
 *
 * Description:
 *   Convert between the physical core number returned by up_cpu_index()
 *   and the logical CPU number returned by this_cpu().  With
 *   CONFIG_ARCH_CPUID_MAPPING, the architecture defines or prototypes
 *   them, so they may be inline or not.
 *
 ****************************************************************************/

#ifdef CONFIG_UP
#  define up_phys_to_cpu(phys)  (0)
#  define up_cpu_to_phys(cpu)   up_cpu_index()
#elif !defined(CONFIG_ARCH_CPUID_MAPPING)
#  define up_phys_to_cpu(phys)  (phys)
#  define up_cpu_to_phys(cpu)   (cpu)
#endif

/* These are macros to access the current CPU and the current task on a CPU.
 * These macros are intended to support a future SMP implementation.
 */

#ifndef CONFIG_UP
#  define this_cpu()                   up_phys_to_cpu(up_cpu_index())
#else
#  define this_cpu()                   (0)
#endif

#ifdef CONFIG_PERCPU_ARRAY
#  define DEFINE_PER_CPU(t, v)         t v[CONFIG_NCPUS]
#  define DEFINE_PER_CPU_INIT(t, v, i) \
     DEFINE_PER_CPU(t, v) = { [0 ... CONFIG_NCPUS - 1] = i }
#  define DEFINE_PER_CPU_BSS(t, v)     t v[CONFIG_NCPUS]
#  define DECLARE_PER_CPU(t, v)        extern t v[CONFIG_NCPUS]
#  define per_cpu_var_smp(v, c)        v[c]
#  define this_cpu_var(v)              v[this_cpu()]
#elif defined(CONFIG_PERCPU_SECTION)
#  define DEFINE_PER_CPU(t, v)         locate_data(".data..percpu") t v
#  define DEFINE_PER_CPU_INIT(t, v, i) DEFINE_PER_CPU(t, v) = i
#  define DEFINE_PER_CPU_BSS(t, v)     locate_data(".bss..percpu") t v
#  define DECLARE_PER_CPU(t, v)        extern t v

/* Compile time percpu .data & .bss size */

extern char _percpu_offset[];
#  define PERCPU_OFFSET                (size_t)_percpu_offset

/* For BMP case per_cpu_var is not supported */

#  define per_cpu_var_smp(v, c)        (*(FAR typeof(v) *)((uintptr_t)&(v) + PERCPU_OFFSET * (c)))
#  ifndef up_this_cpu_var
#    define this_cpu_var(v)              (*(FAR typeof(v) *)((uintptr_t)&(v) + PERCPU_OFFSET * this_cpu()))
#  else
#    define this_cpu_var(v)              up_this_cpu_var(v)
#endif
#endif

#ifdef CONFIG_SMP
#  define DEFINE_PER_CPU_SMP(t, v)     DEFINE_PER_CPU(t, v)
#  define DEFINE_PER_CPU_BSS_SMP(t, v) DEFINE_PER_CPU_BSS(t, v)
#  define DECLARE_PER_CPU_SMP(t, v)    DECLARE_PER_CPU(t, v)
#  define this_cpu_var_smp(v)          this_cpu_var(v)
#else
#  define DEFINE_PER_CPU_SMP(t, v)     t v[1]
#  define DEFINE_PER_CPU_BSS_SMP(t, v) t v[1]
#  define DECLARE_PER_CPU_SMP(t, v)    extern t v[1]
#  define this_cpu_var_smp(v)          v[0]
#endif

#ifdef CONFIG_BMP
#  define DEFINE_PER_CPU_BMP(t, v)     DEFINE_PER_CPU(t, v)
#  define DEFINE_PER_CPU_BMP_INIT(t, v, i) \
     DEFINE_PER_CPU_INIT(t, v, i)
#  define DEFINE_PER_CPU_BSS_BMP(t, v) DEFINE_PER_CPU_BSS(t, v)
#  define DECLARE_PER_CPU_BMP(t, v)    DECLARE_PER_CPU(t, v)
#  define this_cpu_var_bmp(v)          this_cpu_var(v)
#else
#  define DEFINE_PER_CPU_BMP(t, v)     t v
#  define DEFINE_PER_CPU_BMP_INIT(t, v, i) \
     t v = i
#  define DEFINE_PER_CPU_BSS_BMP(t, v) t v
#  define DECLARE_PER_CPU_BMP(t, v)    extern t v
#  define this_cpu_var_bmp(v)          v
#endif

#endif /* __ASSEMBLY__ */

#endif
