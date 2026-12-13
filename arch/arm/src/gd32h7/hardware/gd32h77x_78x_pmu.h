/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h77x_78x_pmu.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H77X_78X_PMU_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H77X_78X_PMU_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "hardware/gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* PMU of the GD32H77x/78x line (gd32h77x_78x_pmu.h, V0.6.0).  There is
 * no LDO: CTL3 holds BYPASS and DVSEN, CTL2 the voltage detector filters.
 */

/* Register addresses */

#define GD32H7_PMU_CTL0           (GD32H7_PMU_BASE + 0x0000)
#define GD32H7_PMU_CS             (GD32H7_PMU_BASE + 0x0004)
#define GD32H7_PMU_CTL1           (GD32H7_PMU_BASE + 0x0008)
#define GD32H7_PMU_CTL2           (GD32H7_PMU_BASE + 0x000c)
#define GD32H7_PMU_CTL3           (GD32H7_PMU_BASE + 0x0010)
#define GD32H7_PMU_CTL4           (GD32H7_PMU_BASE + 0x0014)
#define GD32H7_PMU_PAR            (GD32H7_PMU_BASE + 0x0018)

/* CTL0 register */

#define PMU_CTL0_COREPOROFFOUT          (1 << 0)    /* CORE POR OFF output */
#define PMU_CTL0_STBMOD                 (1 << 1)    /* Standby mode */
#define PMU_CTL0_WURST                  (1 << 2)    /* Wakeup flag reset */
#define PMU_CTL0_STBRST                 (1 << 3)    /* Standby flag reset */
#define PMU_CTL0_LVDEN                  (1 << 4)
#define PMU_CTL0_LVDT_SHIFT             (5)
#define PMU_CTL0_LVDT_MASK              (0x7 << PMU_CTL0_LVDT_SHIFT)
#define PMU_CTL0_BKPWEN                 (1 << 8)
#define PMU_CTL0_COREPOROFFP            (1 << 9)
#define PMU_CTL0_COREPDREN              (1 << 10)
#define PMU_CTL0_SLDOVS_SHIFT           (14)
#define PMU_CTL0_SLDOVS_MASK            (0x3 << PMU_CTL0_SLDOVS_SHIFT)
#define PMU_CTL0_VAVDEN                 (1 << 16)
#define PMU_CTL0_VAVDVC_SHIFT           (17)
#define PMU_CTL0_VAVDVC_MASK            (0x3 << PMU_CTL0_VAVDVC_SHIFT)
#define PMU_CTL0_VOVDEN                 (1 << 19)
#define PMU_CTL0_VUVDEN                 (1 << 24)
#define PMU_CTL0_VOVDVC_SHIFT           (25)
#define PMU_CTL0_VOVDVC_MASK            (0x3 << PMU_CTL0_VOVDVC_SHIFT)
#define PMU_CTL0_VUVDVC_SHIFT           (27)
#define PMU_CTL0_VUVDVC_MASK            (0x3 << PMU_CTL0_VUVDVC_SHIFT)
#define PMU_CTL0_SRAM_MODE_SHIFT        (29)
#define PMU_CTL0_SRAM_MODE_MASK         (0x3 << PMU_CTL0_SRAM_MODE_SHIFT)
#define PMU_CTL0_SRAM_PRDYN             (1 << 31)

/* CS register */

#define PMU_CS_WUF                      (1 << 0)    /* Wakeup flag */
#define PMU_CS_STBF                     (1 << 1)    /* Standby flag */
#define PMU_CS_LVDF                     (1 << 2)
#define PMU_CS_UVDF                     (1 << 3)
#define PMU_CS_VUVDF0                   (1 << 5)
#define PMU_CS_VOVDF1                   (1 << 6)
#define PMU_CS_VUVDF1                   (1 << 7)
#define PMU_CS_WUPEN0                   (1 << 8)
#define PMU_CS_WUPEN1                   (1 << 9)
#define PMU_CS_WUPEN3                   (1 << 11)
#define PMU_CS_WUPEN5                   (1 << 13)
#define PMU_CS_VAVDF                    (1 << 16)
#define PMU_CS_VOVDF                    (1 << 20)

/* CTL1 register */

#define PMU_CTL1_BKPVSEN                (1 << 0)
#define PMU_CTL1_VBTMEN                 (1 << 4)
#define PMU_CTL1_BKPVSRF                (1 << 16)
#define PMU_CTL1_VBATLF                 (1 << 20)
#define PMU_CTL1_VBATHF                 (1 << 21)
#define PMU_CTL1_TEMPLF                 (1 << 22)
#define PMU_CTL1_TEMPHF                 (1 << 23)

/* CTL2 register */

#define PMU_CTL2_VOVDO_DNF_SHIFT        (0)
#define PMU_CTL2_VOVDO_DNF_MASK         (0xff << PMU_CTL2_VOVDO_DNF_SHIFT)
#define PMU_CTL2_VUVDO_DNF_SHIFT        (8)
#define PMU_CTL2_VUVDO_DNF_MASK         (0xff << PMU_CTL2_VUVDO_DNF_SHIFT)

/* CTL3 register */

#define PMU_CTL3_BYPASS                 (1 << 0)
#define PMU_CTL3_DVSEN                  (1 << 2)
#define PMU_CTL3_MIPI_RDY_FALL          (1 << 6)
#define PMU_CTL3_VCRSEL                 (1 << 8)
#define PMU_CTL3_VCEN                   (1 << 9)
#define PMU_CTL3_MIPI_PDR_LEV           (1 << 10)
#define PMU_CTL3_MIPI_PDR_EN            (1 << 11)
#define PMU_CTL3_MIPISW                 (1 << 17)   /* Powers off the MIPI */
#define PMU_CTL3_PKCAUSW                (1 << 18)   /* Powers off the PKCAU */
#define PMU_CTL3_ESCSW                  (1 << 19)   /* Powers off the ETHC */
#define PMU_CTL3_MIPIHTF                (1 << 20)
#define PMU_CTL3_MIPIHTEN               (1 << 21)
#define PMU_CTL3_PKCAUHTEN              (1 << 22)
#define PMU_CTL3_ESCHTEN                (1 << 23)
#define PMU_CTL3_VUSB33DEN              (1 << 24)
#define PMU_CTL3_USBSEN                 (1 << 25)   /* USB regulator enable */
#define PMU_CTL3_USB33RF                (1 << 26)
#define PMU_CTL3_MIPI_LDO_EN            (1 << 27)
#define PMU_CTL3_MIPI_LDO_BYP           (1 << 28)
#define PMU_CTL3_MIPI_LDO_RDY           (1 << 29)
#define PMU_CTL3_PKCAUHTF               (1 << 30)
#define PMU_CTL3_ESCHTF                 (1 << 31)

/* CTL4 register */

#define PMU_CTL4_VC_VOS_SHIFT           (10)
#define PMU_CTL4_VC_VOS_MASK            (0x3f << PMU_CTL4_VC_VOS_SHIFT)
#define PMU_CTL4_MIPI_VC_VOS_SHIFT      (26)
#define PMU_CTL4_MIPI_VC_VOS_MASK       (0x3f << PMU_CTL4_MIPI_VC_VOS_SHIFT)

/* PAR register */

#define PMU_PAR_PWR_CNT_SHIFT           (0)
#define PMU_PAR_PWR_CNT_MASK            (0xfff << PMU_PAR_PWR_CNT_SHIFT)
#define PMU_PAR_TSW_IRCCNT_SHIFT        (16)
#define PMU_PAR_TSW_IRCCNT_MASK         (0x1f << PMU_PAR_TSW_IRCCNT_SHIFT)

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H77X_78X_PMU_H */
