/****************************************************************************
 * arch/arm/src/efr32/hardware/efr32_iadc.h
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

#ifndef __ARCH_ARM_SRC_EFR32_HARDWARE_EFR32_IADC_H
#define __ARCH_ARM_SRC_EFR32_HARDWARE_EFR32_IADC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include "hardware/efr32_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Number of scan table entries and depth of each data FIFO */

#define EFR32_IADC_NSCAN                16
#define EFR32_IADC_FIFODEPTH            8

/* Register offsets *********************************************************/

#define EFR32_IADC_EN_OFFSET            0x0004  /* Module enable */
#define EFR32_IADC_CTRL_OFFSET          0x0008  /* Control */
#define EFR32_IADC_CMD_OFFSET           0x000c  /* Command */
#define EFR32_IADC_STATUS_OFFSET        0x0014  /* Status */
#define EFR32_IADC_MASKREQ_OFFSET       0x0018  /* Scan table mask request */
#define EFR32_IADC_IF_OFFSET            0x0024  /* Interrupt flags */
#define EFR32_IADC_IEN_OFFSET           0x0028  /* Interrupt enables */
#define EFR32_IADC_TRIGGER_OFFSET       0x002c  /* Trigger */
#define EFR32_IADC_CFG0_OFFSET          0x0048  /* Configuration group 0 */
#define EFR32_IADC_SCALE0_OFFSET        0x0050  /* Scaling group 0 */
#define EFR32_IADC_SCHED0_OFFSET        0x0054  /* Scheduling group 0 */
#define EFR32_IADC_SINGLEFIFOCFG_OFFSET 0x0070  /* Single FIFO configuration */
#define EFR32_IADC_SINGLEFIFODATA_OFFSET 0x0074 /* Single FIFO data (pops) */
#define EFR32_IADC_SINGLEFIFOSTAT_OFFSET 0x0078 /* Single FIFO status */
#define EFR32_IADC_SCANFIFOCFG_OFFSET   0x0080  /* Scan FIFO configuration */
#define EFR32_IADC_SCANFIFODATA_OFFSET  0x0084  /* Scan FIFO data (pops) */
#define EFR32_IADC_SCANFIFOSTAT_OFFSET  0x0088  /* Scan FIFO status */
#define EFR32_IADC_SINGLE_OFFSET        0x0098  /* Single queue input */

/* Scan table entry n (0-15) */

#define EFR32_IADC_SCAN_OFFSET(n)       (0x00a0 + 4 * (n))

/* Register bit definitions *************************************************/

/* Module enable */

#define IADC_EN_EN                      (1 << 0)  /* Enable */
#define IADC_EN_DISABLING               (1 << 1)  /* Disable in progress */

/* Control (write only while IADC_EN_EN is clear) */

#define IADC_CTRL_DBGHALT               (1 << 3)  /* Halt with the debugger */
#define IADC_CTRL_WARMUPMODE_SHIFT      (4)
#define IADC_CTRL_WARMUPMODE_MASK       (0x3 << IADC_CTRL_WARMUPMODE_SHIFT)
#  define IADC_CTRL_WARMUPMODE_NORMAL   (0x0 << IADC_CTRL_WARMUPMODE_SHIFT)
#  define IADC_CTRL_WARMUPMODE_STANDBY  (0x1 << IADC_CTRL_WARMUPMODE_SHIFT)
#  define IADC_CTRL_WARMUPMODE_KEEPWARM (0x2 << IADC_CTRL_WARMUPMODE_SHIFT)
#define IADC_CTRL_TIMEBASE_SHIFT        (16)      /* Cycles - 1 per 1 us */
#define IADC_CTRL_TIMEBASE_MASK         (0x7f << IADC_CTRL_TIMEBASE_SHIFT)
#  define IADC_CTRL_TIMEBASE(n)         ((uint32_t)(n) << IADC_CTRL_TIMEBASE_SHIFT)
#define IADC_CTRL_HSCLKRATE_SHIFT       (28)      /* Divider - 1 */
#define IADC_CTRL_HSCLKRATE_MASK        (0x7 << IADC_CTRL_HSCLKRATE_SHIFT)
#  define IADC_CTRL_HSCLKRATE(n)        ((uint32_t)(n) << IADC_CTRL_HSCLKRATE_SHIFT)

/* Command (write only while IADC_EN_EN is set) */

#define IADC_CMD_SINGLESTART            (1 << 0)
#define IADC_CMD_SINGLESTOP             (1 << 1)
#define IADC_CMD_SCANSTART              (1 << 3)
#define IADC_CMD_SCANSTOP               (1 << 4)
#define IADC_CMD_TIMEREN                (1 << 16)
#define IADC_CMD_TIMERDIS               (1 << 17)
#define IADC_CMD_SINGLEFIFOFLUSH        (1 << 24)
#define IADC_CMD_SCANFIFOFLUSH          (1 << 25)

/* Status */

#define IADC_STATUS_SINGLEQEN           (1 << 0)
#define IADC_STATUS_SINGLEQUEUEPENDING  (1 << 1)
#define IADC_STATUS_SCANQEN             (1 << 3)
#define IADC_STATUS_SCANQUEUEPENDING    (1 << 4)
#define IADC_STATUS_CONVERTING          (1 << 6)
#define IADC_STATUS_SINGLEFIFODV        (1 << 8)
#define IADC_STATUS_SCANFIFODV          (1 << 9)
#define IADC_STATUS_SINGLEFIFOFLUSHING  (1 << 14)
#define IADC_STATUS_SCANFIFOFLUSHING    (1 << 15)
#define IADC_STATUS_TIMERACTIVE         (1 << 16)
#define IADC_STATUS_SINGLEWRITEPENDING  (1 << 20)
#define IADC_STATUS_MASKREQWRITEPENDING (1 << 21)
#define IADC_STATUS_SYNCBUSY            (1 << 24)
#define IADC_STATUS_ADCWARM             (1 << 30)

/* Interrupt flags and enables */

#define IADC_INT_SINGLEFIFODVL          (1 << 0)
#define IADC_INT_SCANFIFODVL            (1 << 1)
#define IADC_INT_SINGLECMP              (1 << 2)
#define IADC_INT_SCANCMP                (1 << 3)
#define IADC_INT_SCANENTRYDONE          (1 << 7)
#define IADC_INT_SCANTABLEDONE          (1 << 8)
#define IADC_INT_SINGLEDONE             (1 << 9)
#define IADC_INT_POLARITYERR            (1 << 12)
#define IADC_INT_PORTALLOCERR           (1 << 13)
#define IADC_INT_SINGLEFIFOOF           (1 << 16)
#define IADC_INT_SCANFIFOOF             (1 << 17)
#define IADC_INT_SINGLEFIFOUF           (1 << 18)
#define IADC_INT_SCANFIFOUF             (1 << 19)
#define IADC_INT_EM23ABORTERROR         (1 << 31)
#define IADC_INT_ALL                    0x800f338f

/* Trigger (write only while IADC_EN_EN is clear) */

#define IADC_TRIGGER_SCANTRIGSEL_SHIFT  (0)
#define IADC_TRIGGER_SCANTRIGSEL_MASK   (0x7 << IADC_TRIGGER_SCANTRIGSEL_SHIFT)
#  define IADC_TRIGGER_SCANTRIGSEL_IMMEDIATE (0x0 << IADC_TRIGGER_SCANTRIGSEL_SHIFT)
#  define IADC_TRIGGER_SCANTRIGSEL_TIMER (0x1 << IADC_TRIGGER_SCANTRIGSEL_SHIFT)
#define IADC_TRIGGER_SCANTRIGACTION     (1 << 4)  /* Continuous scans */
#define IADC_TRIGGER_SINGLETRIGSEL_SHIFT (8)
#define IADC_TRIGGER_SINGLETRIGSEL_MASK (0x7 << IADC_TRIGGER_SINGLETRIGSEL_SHIFT)
#  define IADC_TRIGGER_SINGLETRIGSEL_IMMEDIATE (0x0 << IADC_TRIGGER_SINGLETRIGSEL_SHIFT)
#  define IADC_TRIGGER_SINGLETRIGSEL_TIMER (0x1 << IADC_TRIGGER_SINGLETRIGSEL_SHIFT)
#define IADC_TRIGGER_SINGLETRIGACTION   (1 << 12) /* Continuous singles */
#define IADC_TRIGGER_SINGLETAILGATE     (1 << 16)

/* Configuration group (write only while IADC_EN_EN is clear) */

#define IADC_CFG_ADCMODE_SHIFT          (0)
#define IADC_CFG_ADCMODE_MASK           (0x3 << IADC_CFG_ADCMODE_SHIFT)
#  define IADC_CFG_ADCMODE_NORMAL       (0x0 << IADC_CFG_ADCMODE_SHIFT)
#define IADC_CFG_OSRHS_SHIFT            (2)       /* OSR = 2 << OSRHS */
#define IADC_CFG_OSRHS_MASK             (0x7 << IADC_CFG_OSRHS_SHIFT)
#  define IADC_CFG_OSRHS(n)             ((uint32_t)(n) << IADC_CFG_OSRHS_SHIFT)
#define IADC_CFG_ANALOGGAIN_SHIFT       (12)
#define IADC_CFG_ANALOGGAIN_MASK        (0x7 << IADC_CFG_ANALOGGAIN_SHIFT)
#  define IADC_CFG_ANALOGGAIN_0P5       (0x1 << IADC_CFG_ANALOGGAIN_SHIFT)
#  define IADC_CFG_ANALOGGAIN_1         (0x2 << IADC_CFG_ANALOGGAIN_SHIFT)
#  define IADC_CFG_ANALOGGAIN_2         (0x3 << IADC_CFG_ANALOGGAIN_SHIFT)
#  define IADC_CFG_ANALOGGAIN_3         (0x4 << IADC_CFG_ANALOGGAIN_SHIFT)
#  define IADC_CFG_ANALOGGAIN_4         (0x5 << IADC_CFG_ANALOGGAIN_SHIFT)
#define IADC_CFG_REFSEL_SHIFT           (16)
#define IADC_CFG_REFSEL_MASK            (0x7 << IADC_CFG_REFSEL_SHIFT)
#  define IADC_CFG_REFSEL_VBGR          (0x0 << IADC_CFG_REFSEL_SHIFT) /* 1.21 V */
#  define IADC_CFG_REFSEL_VREF          (0x1 << IADC_CFG_REFSEL_SHIFT)
#  define IADC_CFG_REFSEL_VREF2P5       (0x2 << IADC_CFG_REFSEL_SHIFT)
#  define IADC_CFG_REFSEL_VDDX          (0x3 << IADC_CFG_REFSEL_SHIFT) /* AVDD */
#  define IADC_CFG_REFSEL_VDDX0P8BUF    (0x4 << IADC_CFG_REFSEL_SHIFT)
#define IADC_CFG_DIGAVG_SHIFT           (21)      /* Average 1 << DIGAVG */
#define IADC_CFG_DIGAVG_MASK            (0x7 << IADC_CFG_DIGAVG_SHIFT)
#define IADC_CFG_TWOSCOMPL_SHIFT        (28)
#define IADC_CFG_TWOSCOMPL_MASK         (0x3 << IADC_CFG_TWOSCOMPL_SHIFT)
#  define IADC_CFG_TWOSCOMPL_AUTO       (0x0 << IADC_CFG_TWOSCOMPL_SHIFT)
#  define IADC_CFG_TWOSCOMPL_UNIPOLAR   (0x1 << IADC_CFG_TWOSCOMPL_SHIFT)
#  define IADC_CFG_TWOSCOMPL_BIPOLAR    (0x2 << IADC_CFG_TWOSCOMPL_SHIFT)

/* Scaling group (write only while IADC_EN_EN is clear) */

#define IADC_SCALE_OFFSET_SHIFT         (0)       /* 18-bit two's complement */
#define IADC_SCALE_OFFSET_MASK          (0x3ffff << IADC_SCALE_OFFSET_SHIFT)
#define IADC_SCALE_GAIN13LSB_SHIFT      (18)
#define IADC_SCALE_GAIN13LSB_MASK       (0x1fff << IADC_SCALE_GAIN13LSB_SHIFT)
#define IADC_SCALE_GAIN3MSB             (1 << 31) /* Gain 1.00x-1.2499x */

/* Scheduling group (write only while IADC_EN_EN is clear) */

#define IADC_SCHED_PRESCALE_SHIFT       (0)       /* Divider - 1 */
#define IADC_SCHED_PRESCALE_MASK        (0x3ff << IADC_SCHED_PRESCALE_SHIFT)
#  define IADC_SCHED_PRESCALE(n)        ((uint32_t)(n) << IADC_SCHED_PRESCALE_SHIFT)

/* Single and scan FIFO configuration (write only while IADC_EN_EN is
 * clear)
 */

#define IADC_FIFOCFG_ALIGNMENT_SHIFT    (0)
#define IADC_FIFOCFG_ALIGNMENT_MASK     (0x7 << IADC_FIFOCFG_ALIGNMENT_SHIFT)
#  define IADC_FIFOCFG_ALIGNMENT_RIGHT12 (0x0 << IADC_FIFOCFG_ALIGNMENT_SHIFT)
#  define IADC_FIFOCFG_ALIGNMENT_RIGHT16 (0x1 << IADC_FIFOCFG_ALIGNMENT_SHIFT)
#  define IADC_FIFOCFG_ALIGNMENT_RIGHT20 (0x2 << IADC_FIFOCFG_ALIGNMENT_SHIFT)
#define IADC_FIFOCFG_SHOWID             (1 << 3)  /* Entry ID in bits 31:24 */
#define IADC_FIFOCFG_DVL_SHIFT          (4)       /* Entries - 1 */
#define IADC_FIFOCFG_DVL_MASK           (0x7 << IADC_FIFOCFG_DVL_SHIFT)
#  define IADC_FIFOCFG_DVL(n)           ((uint32_t)((n) - 1) << IADC_FIFOCFG_DVL_SHIFT)

/* FIFO data word with ALIGNMENT = RIGHT20 and SHOWID set */

#define IADC_FIFODATA_DATA_MASK         0x000fffff
#define IADC_FIFODATA_ID_SHIFT          (24)
#define IADC_FIFODATA_ID_MASK           (0xff << IADC_FIFODATA_ID_SHIFT)

/* FIFO status */

#define IADC_FIFOSTAT_FIFOREADCNT_MASK  0x0000000f

/* Single queue and scan entry input selection: the positive input in
 * bits 15:8 and the negative input in bits 7:0, each as a port (or input
 * group) in the upper 4 bits and a pin (or supply) in the lower 4 bits.
 * The scan entries are written only while IADC_EN_EN is clear, the single
 * queue only while it is set.
 */

#define IADC_INPUT_NEG_SHIFT            (0)
#define IADC_INPUT_NEG_MASK             (0xff << IADC_INPUT_NEG_SHIFT)
#define IADC_INPUT_POS_SHIFT            (8)
#define IADC_INPUT_POS_MASK             (0xff << IADC_INPUT_POS_SHIFT)
#define IADC_INPUT_CFG1                 (1 << 16) /* Use group 1 */
#define IADC_INPUT_CMP                  (1 << 17) /* Window compare */

#define IADC_PORT_GND                   0x0       /* Ground */
#define IADC_PORT_SUPPLY                0x1       /* Supply, see below */
#define IADC_PORT_PORTA                 0x8       /* GPIO port A (ABUS) */
#define IADC_PORT_PORTB                 0x9
#define IADC_PORT_PORTC                 0xa
#define IADC_PORT_PORTD                 0xb

/* Supplies, PORTPOS = SUPPLY (positive input only) */

#define IADC_SUPPLY_AVDD                0x0       /* AVDD / 4 */
#define IADC_SUPPLY_IOVDD               0x1       /* IOVDD / 4 */
#define IADC_SUPPLY_VSS                 0x2
#define IADC_SUPPLY_VSSAUX              0x3
#define IADC_SUPPLY_DVDD                0x4       /* DVDD / 4 */
#define IADC_SUPPLY_DECOUPLE            0x7

#endif /* __ARCH_ARM_SRC_EFR32_HARDWARE_EFR32_IADC_H */
