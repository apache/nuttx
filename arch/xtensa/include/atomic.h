/****************************************************************************
 * arch/xtensa/include/atomic.h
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

#ifndef __ARCH_XTENSA_INCLUDE_ATOMIC_H
#define __ARCH_XTENSA_INCLUDE_ATOMIC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

/* Included by <nuttx/atomic.h> when CONFIG_LIBC_ATOMIC_ARCH=y.  On Xtensa
 * that is selected by CONFIG_XTENSA_DISABLE_HW_ATOMICS, and the chip that
 * selects it supplies the atomic operations in <arch/chip/atomic.h>.
 */

#include <arch/chip/atomic.h>

#endif /* __ARCH_XTENSA_INCLUDE_ATOMIC_H */
