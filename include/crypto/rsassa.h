/****************************************************************************
 * include/crypto/rsassa.h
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

#ifndef __INCLUDE_CRYPTO_RSASSA_H
#define __INCLUDE_CRYPTO_RSASSA_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <crypto/cryptodev.h>

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* The RSA primitive of a key-operation driver, which the signature schemes
 * below wrap.  It runs the public operation (x^e mod n) or, with priv, the
 * private one (x^d mod n, through the CRT when the request carries dp) of
 * the key in krp: n in krp_param[1], e in [2], d in [3], p, q, dp, dq and
 * qp in [4] to [8].
 *
 * in[] holds inlen bytes of the integer in the byte order of the request
 * (CRYPTO_F_STD_ENCODING: big-endian, otherwise little-endian); bytes
 * beyond the modulus length must be zero.  The first outlen bytes of the
 * result, in the same order, go to out[], zero-filled past the modulus
 * length.  in and out may be the same buffer.
 *
 * Returns the length in bytes of the modulus, without its leading zero
 * bytes, or a negated errno value.
 */

typedef CODE int (*rsassa_prim_t)(FAR struct cryptkop *krp, bool priv,
                                  FAR const uint8_t *in, size_t inlen,
                                  FAR uint8_t *out, size_t outlen);

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/* The RSA signature key operations of cryptodev, with SHA-256 hashes, for
 * any driver that provides the RSA primitive.  They carry the parameter
 * layouts, byte orders and return codes of the operations: -EINVAL for a
 * malformed request, -EBADMSG for a signature that does not verify.
 *
 *   CRK_RSA_PKCS15_SIGN   0 = hash, 1 = n, 2 = e, 3 = d, 4 = p, 5 = q,
 *                         6 = dp, 7 = dq, 8 = qp, last = signature
 *   CRK_RSA_PKCS15_VERIFY 0 = signature, 1 = n, 2 = e, 3 = padding,
 *                         4 = hash
 *   CRK_RSA_PSS_SIGN      as CRK_RSA_PKCS15_SIGN, 0 = mHash
 *   CRK_RSA_PSS_VERIFY    0 = signature, 1 = n, 2 = e, 3 = mHash
 */

/****************************************************************************
 * Name: rsassa_pkcs15_sign
 *
 * Description:
 *   RSASSA-PKCS1-v1_5 signature (RFC 8017 8.2.1) of a SHA-256 hash.  The
 *   signature buffer must be as long as the modulus.
 *
 ****************************************************************************/

int rsassa_pkcs15_sign(FAR struct cryptkop *krp, rsassa_prim_t prim);

/****************************************************************************
 * Name: rsassa_pkcs15_verify
 *
 * Description:
 *   RSASSA-PKCS1-v1_5 verification (RFC 8017 8.2.2).  When the padding
 *   parameter is given and padding || hash spans the modulus, the caller
 *   supplied the whole encoded message; otherwise the EMSA-PKCS1-v1_5
 *   encoding of the SHA-256 hash is expected.
 *
 ****************************************************************************/

int rsassa_pkcs15_verify(FAR struct cryptkop *krp, rsassa_prim_t prim);

/****************************************************************************
 * Name: rsassa_pss_sign
 *
 * Description:
 *   RSASSA-PSS signature (RFC 8017 8.1.1) with SHA-256, MGF1 and a random
 *   32-byte salt from arc4random_buf().
 *
 ****************************************************************************/

int rsassa_pss_sign(FAR struct cryptkop *krp, rsassa_prim_t prim);

/****************************************************************************
 * Name: rsassa_pss_verify
 *
 * Description:
 *   RSASSA-PSS verification (RFC 8017 8.1.2) with SHA-256, MGF1 and a
 *   32-byte salt.
 *
 ****************************************************************************/

int rsassa_pss_verify(FAR struct cryptkop *krp, rsassa_prim_t prim);

#endif /* __INCLUDE_CRYPTO_RSASSA_H */
