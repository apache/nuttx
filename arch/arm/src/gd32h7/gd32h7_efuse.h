/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_efuse.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_EFUSE_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_EFUSE_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>

#include "hardware/gd32h73x_75x_efuse.h"

#ifdef CONFIG_GD32H7_EFUSE

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Bit address of the efuse device: bit b of the 32-bit efuse word w, which
 * is also the address of the bit in the efuse macro (the words are in
 * hardware/gd32h73x_75x_efuse.h, EFUSE_*_WORD).  A field of the user data,
 * for example, is
 *
 *   { GD32H7_EFUSE_BIT(EFUSE_USER_DATA_WORD, 0), 32 }
 */

#define GD32H7_EFUSE_WORD_BITS   32
#define GD32H7_EFUSE_BIT(w, b)   ((w) * GD32H7_EFUSE_WORD_BITS + (b))
#define GD32H7_EFUSE_TOTAL_BITS  (EFUSE_NWORDS * GD32H7_EFUSE_WORD_BITS)

#ifndef __ASSEMBLY__

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Name: gd32h7_efuse_read
 *
 * Description:
 *   Read the 32-bit efuse word "word" (0..EFUSE_NWORDS - 1).  The user
 *   control word is the value loaded at reset; the other parameters are
 *   read again from the efuse macro.
 *
 * Returned Value:
 *   Zero (OK) on success; -EINVAL for a word outside the efuse, -EACCES
 *   for the AES key, which cannot be read, and for the debug password
 *   while it is locked for secure JTAG or no debug; -EIO or -ETIMEDOUT
 *   when the read operation fails.
 *
 ****************************************************************************/

int gd32h7_efuse_read(unsigned int word, FAR uint32_t *value);

/****************************************************************************
 * Name: gd32h7_efuse_program
 *
 * Description:
 *   Program the words word..word + nwords - 1, all of one parameter, to
 *   the values in value[]: a bit goes from 0 to 1 and never back, so every
 *   bit that is 1 in the efuse must be 1 in value[] too.  The AES key is
 *   programmed whole, nwords = EFUSE_AES_KEY_NWORDS, and only once: it
 *   cannot be read.  Only the bits that the CONFIG_GD32H7_EFUSE_WRITE_*
 *   options allow are programmed; see their help in
 *   arch/arm/src/gd32h7/Kconfig.  The new user control bits take effect
 *   after a system reset, or a power reset for JTAGNSW and NDBG.
 *
 * Returned Value:
 *   Zero (OK) on success; -EPERM for a bit that the configuration does not
 *   allow, -EACCES for a parameter or half that its lock bit protects,
 *   -EINVAL for a bit that would go back to 0 or words outside one
 *   parameter, -EIO when the controller reports an error, the AES key CRC
 *   does not match, or a word reads back different, -ETIMEDOUT.
 *
 ****************************************************************************/

int gd32h7_efuse_program(unsigned int word, unsigned int nwords,
                         FAR const uint32_t *value);

/****************************************************************************
 * Name: gd32h7_efuse_aes_key_crc
 *
 * Description:
 *   The CRC-8 that the controller computed over the AES key: the key
 *   loaded from the efuse at reset, or the last key written to the
 *   EFUSE_AES_KEYx registers.  The key itself cannot be read.
 *
 ****************************************************************************/

uint8_t gd32h7_efuse_aes_key_crc(void);

/****************************************************************************
 * Name: gd32h7_efuse_initialize
 *
 * Description:
 *   Register the efuse as an efuse character device (EFUSEIOC_READ_FIELD,
 *   EFUSEIOC_WRITE_FIELD) at devpath, for example "/dev/efuse".  The bit
 *   address of a field is GD32H7_EFUSE_BIT(word, bit).
 *
 * Returned Value:
 *   Zero (OK) on success, -ENODEV if the device was not registered.
 *
 ****************************************************************************/

int gd32h7_efuse_initialize(FAR const char *devpath);

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* CONFIG_GD32H7_EFUSE */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_EFUSE_H */
