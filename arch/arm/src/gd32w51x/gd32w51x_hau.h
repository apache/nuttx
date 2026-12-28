/****************************************************************************
 * arch/arm/src/gd32w51x/gd32w51x_hau.h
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

#ifndef __ARCH_ARM_SRC_GD32W51X_GD32W51X_HAU_H
#define __ARCH_ARM_SRC_GD32W51X_GD32W51X_HAU_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <nuttx/mutex.h>

#include "hardware/gd32w51x_hau.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define GD32_HAU_BLOCK_SIZE   64  /* Block of the four algorithms, bytes */
#define GD32_HAU_DIGEST_SIZE  32  /* Largest digest (SHA-256), bytes */
#define GD32_HAU_NCTXS        38  /* Context registers of the hash mode */

/* The HAU starts a block when the first word of the next one is written, so
 * the first piece of a message is one word longer than a block.
 */

#define GD32_HAU_FIRST_SIZE   (GD32_HAU_BLOCK_SIZE + 4)

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* A message in progress.  It can be copied to continue it twice. */

struct gd32_hau_s
{
  uint32_t ctl;                       /* HAU_CTL: algorithm */
  uint32_t ctxs[GD32_HAU_NCTXS];      /* State of the HAU, if started */
  uint8_t  buf[GD32_HAU_FIRST_SIZE];  /* Bytes not given to the HAU yet */
  uint8_t  buflen;                    /* Bytes in buf */
  bool     started;                   /* The HAU has taken a piece */
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Name: gd32_hau_mutex
 *
 * Description:
 *   Return the mutex of the HAU.  Who holds it owns the HAU and must turn
 *   its clock on and reset it before use: the clock is off when the mutex
 *   is free.  The Wi-Fi library uses the HAU under this mutex.
 *
 ****************************************************************************/

rmutex_t *gd32_hau_mutex(void);

/****************************************************************************
 * Name: gd32_hau_init / gd32_hau_update / gd32_hau_final
 *
 * Description:
 *   Hash a message, by polling.  The state of the message is in "hau" and
 *   not in the HAU, so any number of messages can be in progress.  These
 *   functions take the mutex of the HAU: call them from a task.
 *
 * Input Parameters:
 *   hau    - The message
 *   alg    - HAU_CTL_ALGM_MD5, _SHA1, _SHA224 or _SHA256
 *   data   - The next bytes of the message, with no alignment required
 *   len    - Number of bytes
 *   digest - Receives the digest: 16, 20, 28 or 32 bytes
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

void gd32_hau_init(struct gd32_hau_s *hau, uint32_t alg);
int gd32_hau_update(struct gd32_hau_s *hau, const void *data, size_t len);
int gd32_hau_final(struct gd32_hau_s *hau, uint8_t *digest);

/****************************************************************************
 * Name: gd32_hau_digestsize
 *
 * Description:
 *   Return the size of the digest of an algorithm, in bytes.
 *
 ****************************************************************************/

size_t gd32_hau_digestsize(uint32_t alg);

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_GD32W51X_GD32W51X_HAU_H */
