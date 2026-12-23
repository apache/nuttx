/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_otp.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_OTP_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_OTP_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>

#include "hardware/gd32h77x_78x_nvmc.h"

#ifdef CONFIG_GD32H7_OTP

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Bit address of the efuse device: bit b of the OTP word w (the layout of
 * the words is in hardware/gd32h77x_78x_nvmc.h, NVMC_OTP_*).  A word of
 * user data holds one byte of data in its bits 7..0 and their lock bits in
 * bits 15..8.  Byte n of the user data, for example, is
 *
 *   { GD32H7_OTP_BIT(NVMC_OTP_USER_WORD + n, 0), 8 }
 */

#define GD32H7_OTP_WORD_BITS     16
#define GD32H7_OTP_BIT(w, b)     ((w) * GD32H7_OTP_WORD_BITS + (b))
#define GD32H7_OTP_TOTAL_BITS    (NVMC_OTP_NWORDS * GD32H7_OTP_WORD_BITS)

#ifndef __ASSEMBLY__

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Name: gd32h7_otp_read
 *
 * Description:
 *   Read the 16-bit OTP word "word" (0..NVMC_OTP_NWORDS - 1).
 *
 * Returned Value:
 *   Zero (OK) on success; -EINVAL for a word outside the OTP, -EACCES for
 *   the debug password and the AES key (write only), -EIO when the OTP
 *   reports an uncorrectable error of the redundant copies.
 *
 ****************************************************************************/

int gd32h7_otp_read(unsigned int word, FAR uint16_t *value);

/****************************************************************************
 * Name: gd32h7_otp_write
 *
 * Description:
 *   Program the 16-bit OTP word "word" with value and read it back (except
 *   the write only words).  A bit that is not locked may be programmed
 *   again, to 1 or back to 0; a locked bit never changes (the OTP reports
 *   a program at lock error).  Only the words and bits that the
 *   CONFIG_GD32H7_OTP_WRITE_* options allow are programmed; see their help
 *   in arch/arm/src/gd32h7/Kconfig.  The VCORE undervoltage detector and
 *   the core power-down reset must be on (CONFIG_GD32H7_VCORE_UVD).
 *
 * Returned Value:
 *   Zero (OK) on success; -EPERM for a word or a bit that the configuration
 *   does not allow, -EINVAL for a word outside the OTP, -EIO when the OTP
 *   reports an error, the word reads back different or the VCORE monitor
 *   is off, -ETIMEDOUT.
 *
 ****************************************************************************/

int gd32h7_otp_write(unsigned int word, uint16_t value);

/****************************************************************************
 * Name: gd32h7_otp_initialize
 *
 * Description:
 *   Register the OTP as an efuse character device (EFUSEIOC_READ_FIELD,
 *   EFUSEIOC_WRITE_FIELD) at devpath, for example "/dev/otp".  The bit
 *   address of a field is GD32H7_OTP_BIT(word, bit).
 *
 * Returned Value:
 *   Zero (OK) on success, -ENODEV if the device was not registered.
 *
 ****************************************************************************/

int gd32h7_otp_initialize(FAR const char *devpath);

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* CONFIG_GD32H7_OTP */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_OTP_H */
