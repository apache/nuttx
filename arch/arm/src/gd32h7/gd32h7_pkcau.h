/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_pkcau.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_PKCAU_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_PKCAU_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef CONFIG_GD32H7_PKCAU

/****************************************************************************
 * Name: gd32_pkcau_register
 *
 * Description:
 *   Power the public key cryptographic acceleration unit (PKCAU) and
 *   register it with the crypto framework as a driver of key operations:
 *   CRK_MOD_EXP, CRK_MOD_EXP_CRT, CRK_RSA_PKCS15_SIGN/VERIFY and
 *   CRK_RSA_PSS_SIGN/VERIFY and, with CONFIG_GD32H7_PKCAU_ECC,
 *   CRK_ECDSA_SECP256R1_SIGN/VERIFY/GENKEY, CRK_ECDH_GEN_PUBLIC and
 *   CRK_ECDH_COMPUTE_SHARED.  Called from hwcr_init().
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int gd32_pkcau_register(void);

/****************************************************************************
 * Name: gd32_pkcau_mpi_register
 *
 * Description:
 *   Register the PKCAU as the lower half of the MPI driver at path, e.g.
 *   "/dev/mpi0".
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

#ifdef CONFIG_GD32H7_PKCAU_MPI
int gd32_pkcau_mpi_register(FAR const char *path);
#endif

/* Interface between the drivers on top of the unit (gd32h7_pkcau.c and
 * gd32h7_pkcau_mpi.c).  An operation runs with the lock held:
 * gd32_pkcau_begin(), the operands written, gd32_pkcau_run() with the
 * mode, the results read, then gd32_pkcau_end(), which clears the RAM of
 * the unit.  Offsets are from the base of the unit; operands are 32-bit
 * words, least significant first, each one followed by a zero word.
 */

int gd32_pkcau_initialize(void);
int gd32_pkcau_lock(void);
void gd32_pkcau_unlock(void);
int gd32_pkcau_begin(void);
void gd32_pkcau_write(uint32_t offset, uint32_t value);
uint32_t gd32_pkcau_read(uint32_t offset);
void gd32_pkcau_write_words(uint32_t offset, FAR const uint32_t *w,
                            size_t n, size_t nwords);
void gd32_pkcau_read_words(uint32_t offset, FAR uint32_t *w,
                           size_t nwords);
int gd32_pkcau_run(uint32_t mode);
void gd32_pkcau_end(bool failed);

#endif /* CONFIG_GD32H7_PKCAU */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_PKCAU_H */
