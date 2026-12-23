/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_hwsem.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_HWSEM_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_HWSEM_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>

#include <arch/chip/hwsem.h>

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef CONFIG_GD32H7_HWSEM

/****************************************************************************
 * Name: gd32h7_hwsem_trylock
 *
 * Description:
 *   Lock a semaphore for a process with the 2-step write lock: write LK,
 *   the master ID of the Cortex-M7 and the process ID, then read back.
 *
 * Returned Value:
 *   Zero (OK) when locked; -EBUSY when another process holds it; -EINVAL
 *   for a bad semaphore or a process ID of 0.
 *
 ****************************************************************************/

int gd32h7_hwsem_trylock(unsigned int sem, unsigned int pid);

/****************************************************************************
 * Name: gd32h7_hwsem_lock
 *
 * Description:
 *   As gd32h7_hwsem_trylock(), but wait for the release of the semaphore
 *   with the sequence of the user manual: two tries, then the release
 *   interrupt.  Not from an interrupt handler.
 *
 ****************************************************************************/

int gd32h7_hwsem_lock(unsigned int sem, unsigned int pid);

/****************************************************************************
 * Name: gd32h7_hwsem_readlock
 *
 * Description:
 *   Lock a semaphore with the 1-step read lock (process ID 0).
 *
 ****************************************************************************/

int gd32h7_hwsem_readlock(unsigned int sem);

/****************************************************************************
 * Name: gd32h7_hwsem_unlock
 *
 * Description:
 *   Release a semaphore held by the process (0 for a read lock).
 *
 * Returned Value:
 *   Zero (OK) when released; -EPERM when another process holds it.
 *
 ****************************************************************************/

int gd32h7_hwsem_unlock(unsigned int sem, unsigned int pid);

/****************************************************************************
 * Name: gd32h7_hwsem_state
 *
 * Description:
 *   Read the state of the semaphore state->sem.
 *
 ****************************************************************************/

int gd32h7_hwsem_state(struct hwsem_state_s *state);

/****************************************************************************
 * Name: gd32h7_hwsem_setkey and gd32h7_hwsem_getkey
 *
 * Description:
 *   Set and read the key of gd32h7_hwsem_unlockall().
 *
 ****************************************************************************/

void gd32h7_hwsem_setkey(uint16_t key);
uint16_t gd32h7_hwsem_getkey(void);

/****************************************************************************
 * Name: gd32h7_hwsem_unlockall
 *
 * Description:
 *   Release all the semaphores held by the Cortex-M7.
 *
 * Returned Value:
 *   Zero (OK) on success; -EPERM if the key does not match.
 *
 ****************************************************************************/

int gd32h7_hwsem_unlockall(uint16_t key);

/****************************************************************************
 * Name: gd32h7_hwsem_register
 *
 * Description:
 *   Register the hardware semaphores as a character device, e.g.
 *   /dev/hwsem, driven by the HWSEMIOC_* commands of <arch/chip/hwsem.h>.
 *
 ****************************************************************************/

int gd32h7_hwsem_register(const char *path);

#endif /* CONFIG_GD32H7_HWSEM */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_HWSEM_H */
