/****************************************************************************
 * arch/arm/src/gd32w51x/gd32w51x_cau.h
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

#ifndef __ARCH_ARM_SRC_GD32W51X_GD32W51X_CAU_H
#define __ARCH_ARM_SRC_GD32W51X_GD32W51X_CAU_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stddef.h>

#include <nuttx/mutex.h>

#include "hardware/gd32w51x_cau.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* AES block size in bytes */

#define GD32_AES_BLOCK_SIZE  16

/* AES chaining modes of gd32_aes_cypher().  These do not depend on
 * CONFIG_CRYPTO_AES, which is what defines the AES_MODE_* values of
 * include/nuttx/crypto/crypto.h.
 */

#define GD32_AES_MODE_ECB    0
#define GD32_AES_MODE_CBC    1
#define GD32_AES_MODE_CTR    2

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Name: gd32_cau_mutex
 *
 * Description:
 *   Return the mutex of the CAU.  Who holds it owns the CAU and must turn
 *   its clock on and reset it before use: the clock is off when the mutex
 *   is free.  The Wi-Fi library uses the CAU under this mutex.
 *
 ****************************************************************************/

rmutex_t *gd32_cau_mutex(void);

/****************************************************************************
 * Name: gd32_aes_cypher
 *
 * Description:
 *   Encrypt or decrypt a buffer with the CAU in AES-ECB, AES-CBC or AES-CTR
 *   mode, by polling (no DMA, no interrupt).  The CAU is shared: calls are
 *   serialized with a mutex, so this must be called from a task.
 *
 * Input Parameters:
 *   out     - Output buffer, size bytes.  May be the same as in.
 *   in      - Input buffer, size bytes.  No alignment is required.
 *   size    - Number of bytes.  A multiple of 16 in ECB and CBC modes; any
 *             value in CTR mode (a short last block is padded with zeros
 *             and the padding is discarded).
 *   iv      - 16-byte initialization vector (CBC) or initial counter block
 *             (CTR).  Not used in ECB mode.  The CAU only increments the
 *             32 least significant bits of the counter block.
 *   key     - The key, keysize bytes.
 *   keysize - 16, 24 or 32 (AES-128, AES-192, AES-256).
 *   mode    - GD32_AES_MODE_ECB, GD32_AES_MODE_CBC or GD32_AES_MODE_CTR.
 *   encrypt - true to encrypt, false to decrypt.
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure.
 *
 ****************************************************************************/

int gd32_aes_cypher(void *out, const void *in, size_t size,
                    const void *iv, const void *key, size_t keysize,
                    int mode, bool encrypt);

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_GD32W51X_GD32W51X_CAU_H */
