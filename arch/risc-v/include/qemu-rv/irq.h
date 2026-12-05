/****************************************************************************
 * arch/risc-v/include/qemu-rv/irq.h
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

#ifndef __ARCH_RISCV_INCLUDE_QEMU_RV_IRQ_H
#define __ARCH_RISCV_INCLUDE_QEMU_RV_IRQ_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* When IMSIC is enabled, NR_PLIC_IRQS covers the full identity space
 * (QEMU virt DTB riscv,num-ids=255, plus slot 0 unused = 256).
 * Otherwise use QEMU virt's 96 external IRQs.
 */

#ifdef CONFIG_ARCH_RV_HAVE_IMSIC
#  define NR_PLIC_IRQS     256
#else
#  define NR_PLIC_IRQS     96
#endif

#define NR_IRQS            (RISCV_IRQ_EXT + NR_PLIC_IRQS)

#endif /* __ARCH_RISCV_INCLUDE_QEMU_RV_IRQ_H */
