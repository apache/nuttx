/****************************************************************************
 * arch/mips/src/qemu/qemu_i8259.h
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

#ifndef __ARCH_MIPS_SRC_QEMU_QEMU_I8259_H
#define __ARCH_MIPS_SRC_QEMU_QEMU_I8259_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/* Program both cascaded PICs into 8086 mode with every ISA line masked
 * except the master cascade path to the slave.
 */

void qemu_i8259_initialize(void);

/* Unmask / mask one ISA line (0-15) at its PIC. */

void qemu_i8259_enable(int isairq);
void qemu_i8259_disable(int isairq);

/* Acknowledge and return the highest-priority pending ISA line (0-15),
 * or -1 if spurious.
 */

int qemu_i8259_poll(void);

/* Issue end-of-interrupt for one ISA line (both PICs for a slave line). */

void qemu_i8259_eoi(int isairq);

#endif /* __ARCH_MIPS_SRC_QEMU_QEMU_I8259_H */
