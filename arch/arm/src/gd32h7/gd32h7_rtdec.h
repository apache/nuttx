/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_rtdec.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_RTDEC_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_RTDEC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* RTDEC instances: RTDEC0 decrypts the OSPI0 window, RTDEC1 the OSPI1 one */

#define GD32H7_RTDEC0              0
#define GD32H7_RTDEC1              1

/* Areas per instance */

#define GD32H7_RTDEC_NAREAS        4

/* Size of the key in bytes and granule of an area in bytes */

#define GD32H7_RTDEC_KEYSIZE       16
#define GD32H7_RTDEC_GRANULE       4096

/* Lock flags of gd32h7_rtdec_lock() */

#define GD32H7_RTDEC_LOCK_KEY      (1 << 0)  /* Key and key CRC */
#define GD32H7_RTDEC_LOCK_CONFIG   (1 << 1)  /* Whole area, key included */

/* Error flags of gd32h7_rtdec_status() */

#define GD32H7_RTDEC_ERR_SEC       (1 << 0)  /* Illegal key or locked access */
#define GD32H7_RTDEC_ERR_MODE      (1 << 1)  /* Execute-only/never violation */
#define GD32H7_RTDEC_ERR_KEY       (1 << 2)  /* Key cleared by an abort event */

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* Which accesses of an area are decrypted */

enum gd32h7_rtdec_mode_e
{
  GD32H7_RTDEC_MODE_CODE = 0,  /* Instruction fetches only */
  GD32H7_RTDEC_MODE_DATA = 1,  /* Data reads only */
  GD32H7_RTDEC_MODE_BOTH = 2   /* All reads */
};

/* Description of an encrypted image in the OSPI memory-mapped window */

struct gd32h7_rtdec_area_s
{
  uintptr_t start;     /* AXI address of the first byte, 4 KiB aligned */
  size_t    size;      /* Size in bytes, a multiple of 4 KiB */
  uint32_t  nonce[2];  /* NONCE0 and NONCE1 */
  uint16_t  version;   /* Firmware version (ARE_FMVER) */
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef CONFIG_GD32H7_RTDEC

/****************************************************************************
 * Name: gd32h7_rtdec_setkey
 *
 * Description:
 *   Select the decryption mode of an area and load its 128-bit key.  The
 *   mode is written first because changing it clears the key.  The key is
 *   written KEY0 to KEY3 in little endian order, as the hardware needs to
 *   compute the key CRC, and the CRC it computes is compared with the
 *   expected one.  The key is never copied out of the caller's buffer
 *   except for one word at a time, and that word is cleared afterwards.
 *
 * Input Parameters:
 *   rtdec - GD32H7_RTDEC0 or GD32H7_RTDEC1
 *   area  - Area 0 to 3
 *   mode  - Accesses to decrypt
 *   key   - The 16 bytes of the key, owned by the caller
 *   crc   - Expected CRC of the key, see gd32h7_rtdec_keycrc_calc()
 *
 * Returned Value:
 *   Zero (OK) on success; -EIO if the CRC does not match; -EPERM if the
 *   key of the area is locked; another negated errno value on failure.
 *
 ****************************************************************************/

int gd32h7_rtdec_setkey(int rtdec, int area, enum gd32h7_rtdec_mode_e mode,
                        const uint8_t *key, uint8_t crc);

/****************************************************************************
 * Name: gd32h7_rtdec_keycrc
 *
 * Description:
 *   Return the CRC the hardware computed for the key of an area, or zero
 *   if no complete key was written.
 *
 ****************************************************************************/

int gd32h7_rtdec_keycrc(int rtdec, int area);

/****************************************************************************
 * Name: gd32h7_rtdec_keycrc_calc
 *
 * Description:
 *   Compute in software the CRC the hardware computes for a key, to check
 *   the key loaded by gd32h7_rtdec_setkey().  It is not a plain CRC-8 of
 *   the 16 bytes: each 32-bit word KEY0 to KEY3, in little endian order,
 *   goes through a CRC-8 (x^8 + x^2 + x + 1, MSB first) after an XOR with
 *   0xaa55aa55 (KEY0) or with a strobe and the CRC of the previous words,
 *   and each partial CRC is XORed with 0x55.  This is the algorithm of the
 *   OTFDEC of the STM32H7B3 (RM0455); the GD32 user manual only names the
 *   polynomial.  It matched the hardware on the GD32H779I-EVAL.
 *
 * Input Parameters:
 *   key - The 16 bytes of the key
 *
 * Returned Value:
 *   The CRC.
 *
 ****************************************************************************/

uint8_t gd32h7_rtdec_keycrc_calc(const uint8_t *key);

/****************************************************************************
 * Name: gd32h7_rtdec_config
 *
 * Description:
 *   Set the address range, the nonce and the firmware version of an area.
 *   The range must lie inside the memory-mapped window of the OSPI in
 *   front of the RTDEC.  The mode and the key are left untouched.
 *
 * Input Parameters:
 *   rtdec - GD32H7_RTDEC0 or GD32H7_RTDEC1
 *   area  - Area 0 to 3
 *   cfg   - Range, nonce and version of the encrypted image
 *
 * Returned Value:
 *   Zero (OK) on success; -EPERM if the configuration of the area is
 *   locked; another negated errno value on failure.
 *
 ****************************************************************************/

int gd32h7_rtdec_config(int rtdec, int area,
                        const struct gd32h7_rtdec_area_s *cfg);

/****************************************************************************
 * Name: gd32h7_rtdec_enable
 *
 * Description:
 *   Start or stop the decryption of an area.  The caches are invalidated
 *   over the area so that no line read before the change is used.
 *
 ****************************************************************************/

int gd32h7_rtdec_enable(int rtdec, int area, bool enable);

/****************************************************************************
 * Name: gd32h7_rtdec_lock
 *
 * Description:
 *   Lock the key (GD32H7_RTDEC_LOCK_KEY) or the whole configuration
 *   (GD32H7_RTDEC_LOCK_CONFIG) of an area until the next reset of the
 *   RTDEC.  The driver never calls this function itself.
 *
 ****************************************************************************/

int gd32h7_rtdec_lock(int rtdec, int area, unsigned int flags);

/****************************************************************************
 * Name: gd32h7_rtdec_status
 *
 * Description:
 *   Return in *errors the GD32H7_RTDEC_ERR_* flags seen by the interrupt
 *   handler since the last call, and clear them.  After a key error the
 *   RTDEC works again only after a system reset.
 *
 ****************************************************************************/

int gd32h7_rtdec_status(int rtdec, uint32_t *errors);

#endif /* CONFIG_GD32H7_RTDEC */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_RTDEC_H */
