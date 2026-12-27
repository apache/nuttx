/****************************************************************************
 * arch/arm/src/n32h7/n32_bbsram.h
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

#ifndef __ARCH_ARM_SRC_N32H7_N32_BBSRAM_H
#define __ARCH_ARM_SRC_N32H7_N32_BBSRAM_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/fs/ioctl.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define N32_BBSRAM_SIZE 4096

#ifndef CONFIG_N32H7_BBSRAM_FILES
#  define CONFIG_N32H7_BBSRAM_FILES 5
#endif

#define N32_BBSRAM_GETDESC_IOCTL _DIOC(0x0010) /* Returns a bbsramd_s */

/****************************************************************************
 * Public Types
 ****************************************************************************/

#ifndef __ASSEMBLY__

enum bbsramdf_e
{
  BBSRAM_CRC_VALID = 1,        /* The crc is valid */
  BBSRAM_DIRTY     = 2,        /* The file was not closed */
};

struct bbsramd_s
{
  uint8_t flags;               /* The crc is valid and the file was closed */
  uint8_t fileno;              /* The minor number */
  uint16_t len;                /* Total Bytes in this file */
  struct timespec lastwrite;   /* Last write time */
};

/****************************************************************************
 * Public Data
 ****************************************************************************/

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: n32_bbsraminitialize
 *
 * Description:
 *   Present the backup SRAM as a set of files.
 *
 * Input Parameters:
 *   devpath - the path to instantiate the files; the file number is appended
 *   sizes   - array of file sizes, the last entry 0; -1 takes what is left
 *
 * Returned Value:
 *   Number of files created on success; Negated errno on failure.
 *
 ****************************************************************************/

int n32_bbsraminitialize(FAR char *devpath, FAR int *sizes);

/****************************************************************************
 * Name: n32_bbsram_savepanic
 *
 * Description:
 *   Saves a crash dump in the file of the backup SRAM that was armed for it.
 *   Only the first dump is kept and only while the file is empty, so a dump
 *   that was not read after the last reset is not overwritten.
 *
 * Input Parameters:
 *   fileno  - the file to write
 *   context - the dump
 *   length  - number of bytes pointed to by context
 *
 * Returned Value:
 *   Length saved or negated errno.
 *
 ****************************************************************************/

#ifdef CONFIG_N32H7_SAVE_CRASHDUMP
int n32_bbsram_savepanic(int fileno, FAR uint8_t *context, int length);
#endif

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_N32H7_N32_BBSRAM_H */
