/****************************************************************************
 * arch/arm/src/ra6m3/hardware/ra6m3_memorymap.h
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

#ifndef __ARCH_ARM_SRC_RA6M3_HARDWARE_RA6M3_MEMORYMAP_H
#define __ARCH_ARM_SRC_RA6M3_HARDWARE_RA6M3_MEMORYMAP_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Registers Base Addresses */

#define R_CAN0_BASE         0x40050000UL
#define R_CAN1_BASE         0x40051000UL
#define R_DATA_FLASH_BASE   0x40100000UL  /* Data flash 64 KiB */
#define R_DMAC0_BASE        0x40005000UL
#define R_DMAC1_BASE        0x40005040UL
#define R_DMAC2_BASE        0x40005080UL
#define R_DMAC3_BASE        0x400050C0UL
#define R_DMAC4_BASE        0x40005100UL
#define R_DMAC5_BASE        0x40005140UL
#define R_DMAC6_BASE        0x40005180UL
#define R_DMAC7_BASE        0x400051C0UL
#define R_DTC_BASE          0x40005400UL
#define R_ELC_BASE          0x40041000UL
#define R_ETHERC_EDMAC_BASE 0x40064000UL
#define R_FACI_HP_CMD_BASE  0x407E0000UL
#define R_FACI_HP_BASE      0x407FE000UL
#define R_FCACHE_BASE       0x4001C000UL  /* Flash cache control registers */
#define R_FLASH_BASE        0x00000000UL  /* Code flash 2 MiB */
#define R_GPT0_BASE         0x40078000UL
#define R_GPT1_BASE         0x40078100UL
#define R_GPT2_BASE         0x40078200UL
#define R_GPT3_BASE         0x40078300UL
#define R_GPT4_BASE         0x40078400UL
#define R_GPT5_BASE         0x40078500UL
#define R_GPT6_BASE         0x40078600UL
#define R_GPT7_BASE         0x40078700UL
#define R_GPT8_BASE         0x40078800UL
#define R_GPT9_BASE         0x40078900UL
#define R_GPT10_BASE        0x40078A00UL
#define R_GPT11_BASE        0x40078B00UL
#define R_GPT12_BASE        0x40078C00UL
#define R_GPT13_BASE        0x40078D00UL
#define R_ICU_BASE          0x40006000UL
#define R_MSTP_BASE         0x40047000UL  /* MSTPCRB at 0x40047000; MSTPCRA is in R_SYSTEM at 0x4001E01C */
#define R_PFS_BASE          0x40040800UL  /* 12 ports (P0-P11) implemented */
#define R_PMISC_BASE        0x40040D00UL
#define R_PORT0_BASE        0x40040000UL
#define R_PORT1_BASE        0x40040020UL
#define R_PORT2_BASE        0x40040040UL
#define R_PORT3_BASE        0x40040060UL
#define R_PORT4_BASE        0x40040080UL
#define R_PORT5_BASE        0x400400A0UL
#define R_PORT6_BASE        0x400400C0UL
#define R_PORT7_BASE        0x400400E0UL
#define R_PORT8_BASE        0x40040100UL
#define R_PORT9_BASE        0x40040120UL
#define R_PORT10_BASE       0x40040140UL
#define R_PORT11_BASE       0x40040160UL
#define R_QSPI_BASE         0x64000000UL
#define R_SCI0_BASE         0x40070000UL
#define R_SCI1_BASE         0x40070020UL
#define R_SCI2_BASE         0x40070040UL
#define R_SCI3_BASE         0x40070060UL
#define R_SCI4_BASE         0x40070080UL
#define R_SCI5_BASE         0x400700A0UL
#define R_SCI6_BASE         0x400700C0UL
#define R_SCI7_BASE         0x400700E0UL
#define R_SCI8_BASE         0x40070100UL
#define R_SCI9_BASE         0x40070120UL
#define R_SDHI0_BASE        0x40062000UL
#define R_SDHI1_BASE        0x40062400UL
#define R_SRAM_BASE         0x40002000UL  /* SRAM control registers */
#define R_SRAM0_BASE        0x1FFE0000UL  /* SRAM0 128 KiB */
#define R_SRAM1_BASE        0x20000000UL  /* SRAM1 512 KiB */
#define R_SYSTEM_BASE       0x4001E000UL
#define R_USB_FS0_BASE      0x40090000UL
#define R_USB_HS0_BASE      0x40060000UL

/****************************************************************************
 * Public Types
 ****************************************************************************/

#ifndef __ASSEMBLY__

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

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */

#endif /* __ARCH_ARM_SRC_RA6M3_HARDWARE_RA6M3_MEMORYMAP_H */
