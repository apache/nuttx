/****************************************************************************
 * drivers/audio/tlv320aic26.h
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

#ifndef __DRIVERS_AUDIO_TLV320AIC26_H
#define __DRIVERS_AUDIO_TLV320AIC26_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#ifdef CONFIG_AUDIO

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* SPI command word: R/W | PG3-PG0 | ADDR5-ADDR0 | 00000.  The register
 * identifiers below encode the page and address so that the command word
 * is simply (register << 5).
 */

#define AIC26_CMD_READ               (1 << 15)
#define AIC26_CMD_REG_SHIFT          (5)

#define AIC26_REG(p,a)               (((p) << 6) | (a))

/* Page 1: auxiliary control registers */

#define AIC26_RESET                  AIC26_REG(1, 0x04)

/* Page 2: audio control registers */

#define AIC26_AUDIO_CTL1             AIC26_REG(2, 0x00)
#define AIC26_ADC_GAIN               AIC26_REG(2, 0x01)
#define AIC26_DAC_GAIN               AIC26_REG(2, 0x02)
#define AIC26_POWER_CTL              AIC26_REG(2, 0x05)
#define AIC26_AUDIO_CTL3             AIC26_REG(2, 0x06)
#define AIC26_PLL1                   AIC26_REG(2, 0x1b)
#define AIC26_PLL2                   AIC26_REG(2, 0x1c)
#define AIC26_AUDIO_CTL5             AIC26_REG(2, 0x1e)

/* Reset Control (page 1, 0x04) */

#define AIC26_RESET_ALL              0xbb00

/* Audio Control 1 (page 2, 0x00) */

#define AIC26_ADCFS_SHIFT            (0)
#define AIC26_ADCFS_MASK             (7 << AIC26_ADCFS_SHIFT)
#define AIC26_ADCFS(n)               ((uint16_t)(n) << AIC26_ADCFS_SHIFT)
#define AIC26_DACFS_SHIFT            (3)
#define AIC26_DACFS_MASK             (7 << AIC26_DACFS_SHIFT)
#define AIC26_DACFS(n)               ((uint16_t)(n) << AIC26_DACFS_SHIFT)
#define AIC26_DATFM_SHIFT            (8)
#define AIC26_DATFM_MASK             (3 << AIC26_DATFM_SHIFT)
#define AIC26_DATFM_I2S              (0 << AIC26_DATFM_SHIFT)
#define AIC26_DATFM_DSP              (1 << AIC26_DATFM_SHIFT)
#define AIC26_DATFM_RJ               (2 << AIC26_DATFM_SHIFT)
#define AIC26_DATFM_LJ               (3 << AIC26_DATFM_SHIFT)
#define AIC26_WLEN_SHIFT             (10)
#define AIC26_WLEN_MASK              (3 << AIC26_WLEN_SHIFT)
#define AIC26_WLEN_16                (0 << AIC26_WLEN_SHIFT)
#define AIC26_WLEN_20                (1 << AIC26_WLEN_SHIFT)
#define AIC26_WLEN_24                (2 << AIC26_WLEN_SHIFT)
#define AIC26_WLEN_32                (3 << AIC26_WLEN_SHIFT)
#define AIC26_ADCIN_SHIFT            (12)
#define AIC26_ADCIN_MASK             (3 << AIC26_ADCIN_SHIFT)
#define AIC26_ADCIN(n)               ((uint16_t)(n) << AIC26_ADCIN_SHIFT)
#define AIC26_ADCHPF_SHIFT           (14)
#define AIC26_ADCHPF_MASK            (3 << AIC26_ADCHPF_SHIFT)
#define AIC26_ADCHPF_OFF             (0 << AIC26_ADCHPF_SHIFT)
#define AIC26_ADCHPF_0045FS          (1 << AIC26_ADCHPF_SHIFT)
#define AIC26_ADCHPF_0125FS          (2 << AIC26_ADCHPF_SHIFT)
#define AIC26_ADCHPF_025FS           (3 << AIC26_ADCHPF_SHIFT)

/* ADCFS/DACFS divider codes: Fs = Fsref / N */

#define AIC26_FSDIV_1                0
#define AIC26_FSDIV_1_5              1
#define AIC26_FSDIV_2                2
#define AIC26_FSDIV_3                3
#define AIC26_FSDIV_4                4
#define AIC26_FSDIV_5                5
#define AIC26_FSDIV_5_5              6
#define AIC26_FSDIV_6                7

/* CODEC ADC Gain Control (page 2, 0x01) */

#define AIC26_AGCEN                  (1 << 0)
#define AIC26_AGCTC_SHIFT            (1)
#define AIC26_AGCTC_MASK             (15 << AIC26_AGCTC_SHIFT)
#define AIC26_AGCTC_8_100            (0 << AIC26_AGCTC_SHIFT)
#define AIC26_AGCTG_SHIFT            (5)
#define AIC26_AGCTG_MASK             (7 << AIC26_AGCTG_SHIFT)
#define AIC26_AGCTG_M5P5             (0 << AIC26_AGCTG_SHIFT)
#define AIC26_AGCTG_M8               (1 << AIC26_AGCTG_SHIFT)
#define AIC26_AGCTG_M10              (2 << AIC26_AGCTG_SHIFT)
#define AIC26_AGCTG_M12              (3 << AIC26_AGCTG_SHIFT)
#define AIC26_AGCTG_M14              (4 << AIC26_AGCTG_SHIFT)
#define AIC26_AGCTG_M17              (5 << AIC26_AGCTG_SHIFT)
#define AIC26_AGCTG_M20              (6 << AIC26_AGCTG_SHIFT)
#define AIC26_AGCTG_M24              (7 << AIC26_AGCTG_SHIFT)
#define AIC26_ADPGA_SHIFT            (8)
#define AIC26_ADPGA_MASK             (0x7f << AIC26_ADPGA_SHIFT)
#define AIC26_ADPGA(n)               ((uint16_t)(n) << AIC26_ADPGA_SHIFT)
#define AIC26_ADMUT                  (1 << 15)

#define AIC26_PGA_MAX                0x77

/* CODEC DAC Gain Control (page 2, 0x02) */

#define AIC26_DARVL_SHIFT            (0)
#define AIC26_DARVL_MASK             (0x7f << AIC26_DARVL_SHIFT)
#define AIC26_DARVL(n)               ((uint16_t)(n) << AIC26_DARVL_SHIFT)
#define AIC26_DARMU                  (1 << 7)
#define AIC26_DALVL_SHIFT            (8)
#define AIC26_DALVL_MASK             (0x7f << AIC26_DALVL_SHIFT)
#define AIC26_DALVL(n)               ((uint16_t)(n) << AIC26_DALVL_SHIFT)
#define AIC26_DALMU                  (1 << 15)

#define AIC26_DAC_ATTEN_MAX          0x7f

/* CODEC Power Control (page 2, 0x05).  Bits 3, 2 and 14 are reserved and
 * must be written as zero.
 */

#define AIC26_DEEMPF                 (1 << 0)
#define AIC26_EFFCTL                 (1 << 1)
#define AIC26_VBIAS                  (1 << 4)
#define AIC26_ADWSF                  (1 << 5)
#define AIC26_DAPWDF                 (1 << 6)
#define AIC26_ADPWDF                 (1 << 7)
#define AIC26_VGPWDN                 (1 << 8)
#define AIC26_ADPWDN                 (1 << 9)
#define AIC26_DAPWDN                 (1 << 10)
#define AIC26_ASTPWF                 (1 << 11)
#define AIC26_DAODRC                 (1 << 12)
#define AIC26_ASTPWD                 (1 << 13)
#define AIC26_PWDNC                  (1 << 15)

/* Power Control reset value, ignoring the read-only flags */

#define AIC26_POWER_CTL_RSTMASK      (0xffff & ~(AIC26_ASTPWF | \
                                                 AIC26_ADPWDF | \
                                                 AIC26_DAPWDF))
#define AIC26_POWER_CTL_RSTVAL       (AIC26_PWDNC | AIC26_ASTPWD | \
                                      AIC26_DAPWDN | AIC26_ADPWDN | \
                                      AIC26_VGPWDN)

/* Audio Control 3 (page 2, 0x06) */

#define AIC26_CLPST                  (1 << 3)
#define AIC26_AGCNL_SHIFT            (4)
#define AIC26_AGCNL_MASK             (3 << AIC26_AGCNL_SHIFT)
#define AIC26_AGCNL_M60              (0 << AIC26_AGCNL_SHIFT)
#define AIC26_AGCNL_M70              (1 << AIC26_AGCNL_SHIFT)
#define AIC26_AGCNL_M80              (2 << AIC26_AGCNL_SHIFT)
#define AIC26_AGCNL_M90              (3 << AIC26_AGCNL_SHIFT)
#define AIC26_DAPK2PK_SHIFT          (9)
#define AIC26_DAPK2PK_MASK           (3 << AIC26_DAPK2PK_SHIFT)
#define AIC26_SLVMS                  (1 << 11)
#define AIC26_DAXFM                  (1 << 12)
#define AIC26_REFFS                  (1 << 13)
#define AIC26_DMSVOL_SHIFT           (14)
#define AIC26_DMSVOL_MASK            (3 << AIC26_DMSVOL_SHIFT)

/* PLL Programmability 1 (page 2, 0x1b).  Bits 0-1 must be written as zero. */

#define AIC26_JVAL_SHIFT             (2)
#define AIC26_JVAL_MASK              (0x3f << AIC26_JVAL_SHIFT)
#define AIC26_JVAL(n)                ((uint16_t)(n) << AIC26_JVAL_SHIFT)
#define AIC26_PVAL_SHIFT             (8)
#define AIC26_PVAL_MASK              (7 << AIC26_PVAL_SHIFT)
#define AIC26_PVAL(n)                ((uint16_t)((n) & 7) << AIC26_PVAL_SHIFT)
#define AIC26_QVAL_SHIFT             (11)
#define AIC26_QVAL_MASK              (15 << AIC26_QVAL_SHIFT)
#define AIC26_QVAL(n)                ((uint16_t)((n) & 15) << \
                                      AIC26_QVAL_SHIFT)
#define AIC26_PLLSEL                 (1 << 15)

/* PLL Programmability 2 (page 2, 0x1c).  Bits 0-1 must be written as zero. */

#define AIC26_DVAL_SHIFT             (2)
#define AIC26_DVAL_MASK              (0x3fff << AIC26_DVAL_SHIFT)
#define AIC26_DVAL(n)                ((uint16_t)(n) << AIC26_DVAL_SHIFT)

/* Audio Control 5 (page 2, 0x1e).  Bit 0 must not be written as one. */

#define AIC26_MAXAGCPGA_SHIFT        (9)
#define AIC26_MAXAGCPGA_MASK         (0x7f << AIC26_MAXAGCPGA_SHIFT)
#define AIC26_MAXAGCPGA(n)           ((uint16_t)(n) << AIC26_MAXAGCPGA_SHIFT)

#endif /* CONFIG_AUDIO */
#endif /* __DRIVERS_AUDIO_TLV320AIC26_H */
