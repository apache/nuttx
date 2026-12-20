/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_pkcau.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_PKCAU_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_PKCAU_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Public key cryptographic acceleration unit (GD32H77x/78x only) */

/* Register offsets *********************************************************/

#define GD32H7_PKCAU_CTL_OFFSET     0x0000  /* Control */
#define GD32H7_PKCAU_STAT_OFFSET    0x0004  /* Status */
#define GD32H7_PKCAU_STATC_OFFSET   0x0008  /* Status clear */

/* Register addresses *******************************************************/

#define GD32H7_PKCAU_CTL    (GD32H7_PKCAU_BASE + GD32H7_PKCAU_CTL_OFFSET)
#define GD32H7_PKCAU_STAT   (GD32H7_PKCAU_BASE + GD32H7_PKCAU_STAT_OFFSET)
#define GD32H7_PKCAU_STATC  (GD32H7_PKCAU_BASE + GD32H7_PKCAU_STATC_OFFSET)

/* Register bit definitions *************************************************/

/* Control register */

#define PKCAU_CTL_PKCAUEN           (1 << 0)   /* Unit enable */
#define PKCAU_CTL_START             (1 << 1)   /* Start the operation */
#define PKCAU_CTL_MODESEL_SHIFT     (8)        /* Bits 8-13: Operation */
#define PKCAU_CTL_MODESEL_MASK      (0x3f << PKCAU_CTL_MODESEL_SHIFT)
#  define PKCAU_CTL_MODESEL(n)      ((uint32_t)(n) << PKCAU_CTL_MODESEL_SHIFT)
#define PKCAU_CTL_ENDIE             (1 << 17)  /* End of operation int. */
#define PKCAU_CTL_RAMERRIE          (1 << 19)  /* RAM error interrupt */
#define PKCAU_CTL_ADDRERRIE         (1 << 20)  /* Address error interrupt */

/* Operations (MODESEL) */

#define PKCAU_MODE_MOD_EXP          0    /* Montgomery parameter, then
                                          * modular exponentiation */
#define PKCAU_MODE_MONT_PARAM       1    /* Montgomery parameter only */
#define PKCAU_MODE_MOD_EXP_FAST     2    /* Modular exponentiation only */
#define PKCAU_MODE_CRT_EXP          7    /* RSA CRT exponentiation */
#define PKCAU_MODE_MOD_INV          8    /* Modular inversion */
#define PKCAU_MODE_ARITH_ADD        9    /* Arithmetic addition */
#define PKCAU_MODE_ARITH_SUB        10   /* Arithmetic subtraction */
#define PKCAU_MODE_ARITH_MUL        11   /* Arithmetic multiplication */
#define PKCAU_MODE_ARITH_CMP        12   /* Arithmetic comparison */
#define PKCAU_MODE_MOD_RED          13   /* Modular reduction */
#define PKCAU_MODE_MOD_ADD          14   /* Modular addition */
#define PKCAU_MODE_MOD_SUB          15   /* Modular subtraction */
#define PKCAU_MODE_MONT_MUL         16   /* Montgomery multiplication */
#define PKCAU_MODE_ECC_MUL          32   /* Montgomery parameter, then
                                          * ECC scalar multiplication */
#define PKCAU_MODE_ECC_MUL_FAST     34   /* ECC scalar multiplication only */
#define PKCAU_MODE_ECDSA_SIGN       36   /* ECDSA signature */
#define PKCAU_MODE_ECDSA_VERIFY     38   /* ECDSA verification */
#define PKCAU_MODE_POINT_CHECK      40   /* Point on the curve check */

/* Status and status clear registers */

#define PKCAU_STAT_BUSY             (1 << 16)  /* Busy (STAT only) */
#define PKCAU_STAT_ENDF             (1 << 17)  /* End of operation */
#define PKCAU_STAT_RAMERR           (1 << 19)  /* RAM error */
#define PKCAU_STAT_ADDRERR          (1 << 20)  /* Address error */
#define PKCAU_STAT_ALL              (PKCAU_STAT_ENDF | PKCAU_STAT_RAMERR | \
                                     PKCAU_STAT_ADDRERR)

/* PKCAU RAM ****************************************************************/

/* 3584 bytes from offset 0x400, 32-bit access only.  The operands go in
 * as 32-bit words, least significant word first, and each one is followed
 * by an extra zero word.  The unit takes up to 3136-bit operands for
 * RSA/DH and 640-bit ones for ECC.
 */

#define GD32H7_PKCAU_RAM_OFFSET     0x0400
#define GD32H7_PKCAU_RAM_SIZE       3584
#define GD32H7_PKCAU_RSA_MAX_BITS   3136
#define GD32H7_PKCAU_ECC_MAX_BITS   640

/* Offsets of the operands, from the base of the unit */

/* Modular exponentiation (PKCAU_MODE_MOD_EXP and _MOD_EXP_FAST) */

#define PKCAU_MODEXP_EBITS          0x0400  /* Exponent length in bits */
#define PKCAU_MODEXP_NBITS          0x0404  /* Modulus length in bits */
#define PKCAU_MODEXP_MONT           0x0594  /* R^2 mod n (fast mode) */
#define PKCAU_MODEXP_RESULT         0x0724  /* A^e mod n */
#define PKCAU_MODEXP_A              0x0a44  /* Base */
#define PKCAU_MODEXP_E              0x0bd0  /* Exponent */
#define PKCAU_MODEXP_N              0x0d5c  /* Modulus */

/* RSA CRT exponentiation (PKCAU_MODE_CRT_EXP) */

#define PKCAU_CRT_NBITS             0x0404  /* Modulus length in bits */
#define PKCAU_CRT_DP                0x065c  /* d mod (p - 1) */
#define PKCAU_CRT_RESULT            0x0724  /* A^d mod n */
#define PKCAU_CRT_QINV              0x07ec  /* q^-1 mod p */
#define PKCAU_CRT_P                 0x097c  /* Prime p */
#define PKCAU_CRT_DQ                0x0bd0  /* d mod (q - 1) */
#define PKCAU_CRT_Q                 0x0d5c  /* Prime q */
#define PKCAU_CRT_A                 0x0eec  /* Base */

/* Integer arithmetic (PKCAU_MODE_ARITH_ADD, _SUB, _MUL and _CMP) */

#define PKCAU_ARITH_NBITS           0x0404  /* Operand length in bits */
#define PKCAU_ARITH_A               0x08b4  /* Operand A */
#define PKCAU_ARITH_B               0x0a44  /* Operand B */
#define PKCAU_ARITH_RESULT          0x0bd0  /* Result */

/* Modular reduction (PKCAU_MODE_MOD_RED) */

#define PKCAU_MODRED_ABITS          0x0400  /* Operand length in bits */
#define PKCAU_MODRED_NBITS          0x0404  /* Modulus length in bits */
#define PKCAU_MODRED_A              0x08b4  /* Operand A */
#define PKCAU_MODRED_N              0x0a44  /* Modulus */
#define PKCAU_MODRED_RESULT         0x0bd0  /* A mod n */

/* Modular inversion (PKCAU_MODE_MOD_INV) */

#define PKCAU_MODINV_NBITS          0x0404  /* Modulus length in bits */
#define PKCAU_MODINV_A              0x08b4  /* Operand A */
#define PKCAU_MODINV_N              0x0a44  /* Modulus */
#define PKCAU_MODINV_RESULT         0x0bd0  /* A^-1 mod n */

/* ECC scalar multiplication (PKCAU_MODE_ECC_MUL and _ECC_MUL_FAST) */

#define PKCAU_ECCMUL_KBITS          0x0400  /* Scalar length in bits */
#define PKCAU_ECCMUL_PBITS          0x0404  /* Modulus length in bits */
#define PKCAU_ECCMUL_ASIGN          0x0408  /* Sign of coefficient a */
#define PKCAU_ECCMUL_A              0x040c  /* |a| */
#define PKCAU_ECCMUL_P              0x0460  /* Modulus p */
#define PKCAU_ECCMUL_MONT           0x04b4  /* R^2 mod p (fast mode) */
#define PKCAU_ECCMUL_K              0x0508  /* Scalar k */
#define PKCAU_ECCMUL_X              0x055c  /* Point x in, kP x out */
#define PKCAU_ECCMUL_Y              0x05b0  /* Point y in, kP y out */

/* Point on the curve check (PKCAU_MODE_POINT_CHECK) */

#define PKCAU_PTCHK_RESULT          0x0400  /* Result */
#define PKCAU_PTCHK_PBITS           0x0404  /* Modulus length in bits */
#define PKCAU_PTCHK_ASIGN           0x0408  /* Sign of coefficient a */
#define PKCAU_PTCHK_A               0x040c  /* |a| */
#define PKCAU_PTCHK_P               0x0460  /* Modulus p */
#define PKCAU_PTCHK_X               0x055c  /* Point x */
#define PKCAU_PTCHK_Y               0x05b0  /* Point y */
#define PKCAU_PTCHK_B               0x07fc  /* Coefficient b */

/* ECDSA signature (PKCAU_MODE_ECDSA_SIGN) */

#define PKCAU_SIGN_NBITS            0x0400  /* Order length in bits */
#define PKCAU_SIGN_PBITS            0x0404  /* Modulus length in bits */
#define PKCAU_SIGN_ASIGN            0x0408  /* Sign of coefficient a */
#define PKCAU_SIGN_A                0x040c  /* |a| */
#define PKCAU_SIGN_P                0x0460  /* Modulus p */
#define PKCAU_SIGN_K                0x0508  /* Nonce k */
#define PKCAU_SIGN_GX               0x055c  /* Base point x */
#define PKCAU_SIGN_GY               0x05b0  /* Base point y */
#define PKCAU_SIGN_R                0x0700  /* Signature r */
#define PKCAU_SIGN_S                0x0754  /* Signature s */
#define PKCAU_SIGN_Z                0x0de8  /* Hash */
#define PKCAU_SIGN_D                0x0e3c  /* Private key d */
#define PKCAU_SIGN_N                0x0e94  /* Order n */
#define PKCAU_SIGN_RESULT           0x0ee8  /* Result */
#define PKCAU_SIGN_KGX              0x103c  /* kG x (extended output) */
#define PKCAU_SIGN_KGY              0x1090  /* kG y (extended output) */

/* ECDSA verification (PKCAU_MODE_ECDSA_VERIFY) */

#define PKCAU_VERIFY_NBITS          0x0404  /* Order length in bits */
#define PKCAU_VERIFY_ASIGN          0x045c  /* Sign of coefficient a */
#define PKCAU_VERIFY_A              0x0460  /* |a| */
#define PKCAU_VERIFY_PBITS          0x04b4  /* Modulus length in bits */
#define PKCAU_VERIFY_P              0x04b8  /* Modulus p */
#define PKCAU_VERIFY_RESULT         0x05b0  /* Result */
#define PKCAU_VERIFY_GX             0x05e8  /* Base point x */
#define PKCAU_VERIFY_GY             0x063c  /* Base point y */
#define PKCAU_VERIFY_S              0x0a44  /* Signature s */
#define PKCAU_VERIFY_N              0x0d5c  /* Order n */
#define PKCAU_VERIFY_QX             0x0f40  /* Public key x */
#define PKCAU_VERIFY_QY             0x0f94  /* Public key y */
#define PKCAU_VERIFY_Z              0x0fe8  /* Hash */
#define PKCAU_VERIFY_R              0x1098  /* Signature r */

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_PKCAU_H */
