/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_lpdts.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_LPDTS_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_LPDTS_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Register offsets *********************************************************/

#define GD32H7_LPDTS_CFG_OFFSET    0x0000  /* Configuration */
#define GD32H7_LPDTS_SDATA_OFFSET  0x0008  /* Sensor T0 data */
#define GD32H7_LPDTS_RDATA_OFFSET  0x0010  /* Ramp data */
#define GD32H7_LPDTS_IT_OFFSET     0x0014  /* Interrupt thresholds */
#define GD32H7_LPDTS_DATA_OFFSET   0x001c  /* Temperature data */
#define GD32H7_LPDTS_STAT_OFFSET   0x0020  /* Status */
#define GD32H7_LPDTS_INTEN_OFFSET  0x0024  /* Interrupt enable */
#define GD32H7_LPDTS_INTC_OFFSET   0x0028  /* Interrupt flag clear */
#define GD32H7_LPDTS_OP_OFFSET     0x002c  /* Option */

/* Register addresses *******************************************************/

#define GD32H7_LPDTS_CFG   (GD32H7_LPDTS_BASE + GD32H7_LPDTS_CFG_OFFSET)
#define GD32H7_LPDTS_SDATA (GD32H7_LPDTS_BASE + GD32H7_LPDTS_SDATA_OFFSET)
#define GD32H7_LPDTS_RDATA (GD32H7_LPDTS_BASE + GD32H7_LPDTS_RDATA_OFFSET)
#define GD32H7_LPDTS_IT    (GD32H7_LPDTS_BASE + GD32H7_LPDTS_IT_OFFSET)
#define GD32H7_LPDTS_DATA  (GD32H7_LPDTS_BASE + GD32H7_LPDTS_DATA_OFFSET)
#define GD32H7_LPDTS_STAT  (GD32H7_LPDTS_BASE + GD32H7_LPDTS_STAT_OFFSET)
#define GD32H7_LPDTS_INTEN (GD32H7_LPDTS_BASE + GD32H7_LPDTS_INTEN_OFFSET)
#define GD32H7_LPDTS_INTC  (GD32H7_LPDTS_BASE + GD32H7_LPDTS_INTC_OFFSET)
#define GD32H7_LPDTS_OP    (GD32H7_LPDTS_BASE + GD32H7_LPDTS_OP_OFFSET)

/* Register bit definitions *************************************************/

/* Configuration register */

#define LPDTS_CFG_TSEN             (1 << 0)   /* Sensor enable */
#define LPDTS_CFG_TRGS             (1 << 4)   /* Software trigger */
#define LPDTS_CFG_ITSEL_SHIFT      (8)        /* Bits 8-11: Hardware trigger */
#define LPDTS_CFG_ITSEL_MASK       (15 << LPDTS_CFG_ITSEL_SHIFT)
#define LPDTS_CFG_SPT_SHIFT        (16)       /* Bits 16-19: Sampling time */
#define LPDTS_CFG_SPT_MASK         (15 << LPDTS_CFG_SPT_SHIFT)
#  define LPDTS_CFG_SPT(n)         ((uint32_t)(n) << LPDTS_CFG_SPT_SHIFT)
#define LPDTS_CFG_REFSEL           (1 << 20)  /* 0: PCLK, 1: LXTAL */

/* Sensor T0 data register: factory calibration */

#define LPDTS_SDATA_FREQ_SHIFT     (0)        /* Bits 0-15: Frequency at T0 */
#define LPDTS_SDATA_FREQ_MASK      (0xffff << LPDTS_SDATA_FREQ_SHIFT)
#define LPDTS_SDATA_VAL_SHIFT      (16)       /* Bits 16-17: T0 */
#define LPDTS_SDATA_VAL_MASK       (3 << LPDTS_SDATA_VAL_SHIFT)
#  define LPDTS_SDATA_VAL_25C      (0 << LPDTS_SDATA_VAL_SHIFT)
#  define LPDTS_SDATA_VAL_M40C     (1 << LPDTS_SDATA_VAL_SHIFT)

/* Ramp data register: factory calibration, in Hz per degree Celsius */

#define LPDTS_RDATA_RCVAL_MASK     (0xffff)

/* Temperature data register */

#define LPDTS_DATA_COVAL_MASK      (0xffff)   /* Counter value */

/* Status, interrupt enable and interrupt clear registers */

#define LPDTS_INT_EM               (1 << 0)   /* End of measurement */
#define LPDTS_INT_LT               (1 << 1)   /* Low threshold */
#define LPDTS_INT_HT               (1 << 2)   /* High threshold */
#define LPDTS_INT_EMA              (1 << 4)   /* Asynchronous end of meas. */
#define LPDTS_INT_LTA              (1 << 5)   /* Asynchronous low threshold */
#define LPDTS_INT_HTA              (1 << 6)   /* Asynchronous high thresh. */
#define LPDTS_INT_ALL              (0x77)
#define LPDTS_STAT_TSRF            (1 << 15)  /* Sensor ready */

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_LPDTS_H */
