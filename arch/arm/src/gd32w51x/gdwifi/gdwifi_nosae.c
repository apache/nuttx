/****************************************************************************
 * arch/arm/src/gd32w51x/gdwifi/gdwifi_nosae.c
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

/* The prebuilt library implements WPA3 (SAE) on top of these big number
 * and elliptic curve helpers, which the vendor demo builds on mbedTLS
 * (wifi/wpas_sae_crypto_mbedtls.c).  The port does not support WPA3 yet:
 * every helper fails, crypto_ec_init() first, so that an SAE handshake
 * stops right away instead of running on wrong numbers.  WPA2-PSK does not
 * use them; a WPA2/WPA3 transition network is joined with WPA2-PSK.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <stddef.h>
#include <stdint.h>

#include "wpas_sae_crypto.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

int crypto_bignum_add(const struct crypto_bignum *a,
                      const struct crypto_bignum *b, struct crypto_bignum *c)
{
  return -1;
}

int crypto_bignum_cmp(const struct crypto_bignum *a,
                      const struct crypto_bignum *b)
{
  return -1;
}

void crypto_bignum_deinit(struct crypto_bignum *n, int clear)
{
}

struct crypto_bignum *crypto_bignum_init(void)
{
  return NULL;
}

struct crypto_bignum *crypto_bignum_init_set(const uint8_t *buf, size_t len)
{
  return NULL;
}

int crypto_bignum_is_odd(const struct crypto_bignum *a)
{
  return -1;
}

int crypto_bignum_is_one(const struct crypto_bignum *a)
{
  return -1;
}

int crypto_bignum_is_zero(const struct crypto_bignum *a)
{
  return -1;
}

int crypto_bignum_legendre(const struct crypto_bignum *a,
                           const struct crypto_bignum *p)
{
  return -1;
}

int crypto_bignum_mod(const struct crypto_bignum *a,
                      const struct crypto_bignum *b, struct crypto_bignum *c)
{
  return -1;
}

int crypto_bignum_mulmod(const struct crypto_bignum *a,
                         const struct crypto_bignum *b,
                         const struct crypto_bignum *c,
                         struct crypto_bignum *d)
{
  return -1;
}

int crypto_bignum_rand(struct crypto_bignum *r,
                       const struct crypto_bignum *m)
{
  return -1;
}

int crypto_bignum_sub(const struct crypto_bignum *a,
                      const struct crypto_bignum *b, struct crypto_bignum *c)
{
  return -1;
}

int crypto_bignum_to_bin(const struct crypto_bignum *a, uint8_t *buf,
                         size_t buflen, size_t padlen)
{
  return -1;
}

void crypto_ec_deinit(struct crypto_ec *e)
{
}

const struct crypto_bignum *crypto_ec_get_order(struct crypto_ec *e)
{
  return NULL;
}

const struct crypto_bignum *crypto_ec_get_prime(struct crypto_ec *e)
{
  return NULL;
}

struct crypto_ec *crypto_ec_init(int group)
{
  return NULL;
}

size_t crypto_ec_order_len(struct crypto_ec *e)
{
  return 0;
}

int crypto_ec_point_add(struct crypto_ec *e, const struct crypto_ec_point *a,
                        const struct crypto_ec_point *b,
                        struct crypto_ec_point *c)
{
  return -1;
}

int crypto_ec_point_cmp(const struct crypto_ec *e,
                        const struct crypto_ec_point *a,
                        const struct crypto_ec_point *b)
{
  return -1;
}

struct crypto_bignum *
crypto_ec_point_compute_y_sqr(struct crypto_ec *e,
                              const struct crypto_bignum *x)
{
  return NULL;
}

void crypto_ec_point_deinit(struct crypto_ec_point *p, int clear)
{
}

struct crypto_ec_point *crypto_ec_point_from_bin(struct crypto_ec *e,
                                                 const uint8_t *val)
{
  return NULL;
}

struct crypto_ec_point *crypto_ec_point_init(struct crypto_ec *e)
{
  return NULL;
}

int crypto_ec_point_invert(struct crypto_ec *e, struct crypto_ec_point *p)
{
  return -1;
}

int crypto_ec_point_is_at_infinity(struct crypto_ec *e,
                                   const struct crypto_ec_point *p)
{
  return -1;
}

int crypto_ec_point_is_on_curve(struct crypto_ec *e,
                                const struct crypto_ec_point *p)
{
  return -1;
}

int crypto_ec_point_mul(struct crypto_ec *e, const struct crypto_ec_point *p,
                        const struct crypto_bignum *b,
                        struct crypto_ec_point *res)
{
  return -1;
}

int crypto_ec_point_solve_y_coord(struct crypto_ec *e,
                                  struct crypto_ec_point *p,
                                  const struct crypto_bignum *x, int y_bit)
{
  return -1;
}

int crypto_ec_point_to_bin(struct crypto_ec *e,
                           const struct crypto_ec_point *point, uint8_t *x,
                           uint8_t *y)
{
  return -1;
}

size_t crypto_ec_prime_len(struct crypto_ec *e)
{
  return 0;
}

size_t crypto_ec_prime_len_bits(struct crypto_ec *e)
{
  return 0;
}
