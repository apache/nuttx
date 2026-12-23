/****************************************************************************
 * arch/arm/include/gd32h7/hwsem.h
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

#ifndef __ARCH_ARM_INCLUDE_GD32H7_HWSEM_H
#define __ARCH_ARM_INCLUDE_GD32H7_HWSEM_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <stdbool.h>
#include <stdint.h>

#include <nuttx/fs/ioctl.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define _HWSEMIOCBASE         (0xa2)
#define _HWSEMIOCVALID(c)     (_IOC_TYPE(c) == _HWSEMIOCBASE)
#define _HWSEMIOC(nr)         _IO(_HWSEMIOCBASE, nr)
#define _HWSEMIOCR(nr, t)     _IOR(_HWSEMIOCBASE, nr, t)
#define _HWSEMIOCW(nr, t)     _IOW(_HWSEMIOCBASE, nr, t)
#define _HWSEMIOCWR(nr, t)    _IOWR(_HWSEMIOCBASE, nr, t)

/* Lock a semaphore for a process (2-step write lock: write, then read
 * back).  TRYLOCK fails with -EBUSY when the semaphore is taken; LOCK
 * waits for its release.  arg: const struct hwsem_lock_s *, pid 1 to 255.
 */

#define HWSEMIOC_TRYLOCK      _HWSEMIOCW(0x0001, struct hwsem_lock_s)
#define HWSEMIOC_LOCK         _HWSEMIOCW(0x0002, struct hwsem_lock_s)

/* Lock a semaphore by reading it (1-step read lock, process ID 0).
 * Fails with -EBUSY when another bus master or a write lock with a
 * non-zero process ID holds the semaphore.  A semaphore that this CPU
 * already holds with a read lock reads back as locked by the caller, so
 * a second read lock succeeds: the hardware cannot tell the processes
 * apart (user manual, HWSEM read lock).  arg: the semaphore.
 */

#define HWSEMIOC_READLOCK     _HWSEMIOCW(0x0003, int)

/* Release a semaphore locked by the process (pid 0 for a read lock).
 * Fails with -EPERM when another process holds it.
 * arg: const struct hwsem_lock_s *.
 */

#define HWSEMIOC_UNLOCK       _HWSEMIOCW(0x0004, struct hwsem_lock_s)

/* Read the state of a semaphore.  arg: struct hwsem_state_s *, with sem
 * set by the caller; the rest is filled in.
 */

#define HWSEMIOC_GETSTATE     _HWSEMIOCWR(0x0005, struct hwsem_state_s)

/* Set or read the key that unlocks all the semaphores.
 * arg: the key (SETKEY), uint16_t * (GETKEY).
 */

#define HWSEMIOC_SETKEY       _HWSEMIOCW(0x0006, int)
#define HWSEMIOC_GETKEY       _HWSEMIOCR(0x0007, uint16_t)

/* Release all the semaphores of the Cortex-M7 if the key matches the one
 * set, else fail with -EPERM.  arg: the key.
 */

#define HWSEMIOC_UNLOCKALL    _HWSEMIOCW(0x0008, int)

#define HWSEM_NSEMS           32

/****************************************************************************
 * Public Types
 ****************************************************************************/

struct hwsem_lock_s
{
  uint8_t sem;         /* Semaphore, 0 to HWSEM_NSEMS - 1 */
  uint8_t pid;         /* Process ID */
};

struct hwsem_state_s
{
  uint8_t sem;         /* Semaphore, set by the caller */
  bool    locked;      /* Locked */
  uint8_t mid;         /* Bus master that holds it (0xb: Cortex-M7) */
  uint8_t pid;         /* Process that holds it (0: read lock) */
};

#endif /* __ARCH_ARM_INCLUDE_GD32H7_HWSEM_H */
