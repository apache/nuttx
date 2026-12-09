/****************************************************************************
 * arch/arm/src/efr32/hardware/efr32_eusart.h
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

#ifndef __ARCH_ARM_SRC_EFR32_HARDWARE_EFR32_EUSART_H
#define __ARCH_ARM_SRC_EFR32_HARDWARE_EFR32_EUSART_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include "hardware/efr32_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Register offsets *********************************************************/

/* CFG0, CFG1, CFG2, FRAMECFG and TIMINGCFG may only be written while the
 * module is disabled (EN = 0); CMD only while it is enabled.
 */

#define EFR32_EUSART_EN_OFFSET        0x0004  /* Enable */
#define EFR32_EUSART_CFG0_OFFSET      0x0008  /* Configuration 0 */
#define EFR32_EUSART_CFG1_OFFSET      0x000c  /* Configuration 1 */
#define EFR32_EUSART_CFG2_OFFSET      0x0010  /* Configuration 2 */
#define EFR32_EUSART_FRAMECFG_OFFSET  0x0014  /* Frame format */
#define EFR32_EUSART_TIMINGCFG_OFFSET 0x0024  /* Timing */
#define EFR32_EUSART_CLKDIV_OFFSET    0x0030  /* Clock divider (async) */
#define EFR32_EUSART_CMD_OFFSET       0x0038  /* Command */
#define EFR32_EUSART_RXDATA_OFFSET    0x003c  /* RX data */
#define EFR32_EUSART_TXDATA_OFFSET    0x0044  /* TX data */
#define EFR32_EUSART_STATUS_OFFSET    0x0048  /* Status */
#define EFR32_EUSART_IF_OFFSET        0x004c  /* Interrupt flags */
#define EFR32_EUSART_IEN_OFFSET       0x0050  /* Interrupt enables */
#define EFR32_EUSART_SYNCBUSY_OFFSET  0x0054  /* Synchronization busy */

/* Register bit definitions *************************************************/

/* Enable */

#define EUSART_EN_EN                  (1 << 0)
#define EUSART_EN_DISABLING           (1 << 1)  /* Disable in progress */

/* Configuration 0 */

#define EUSART_CFG0_SYNC              (1 << 0)  /* Synchronous (SPI) mode */
#define EUSART_CFG0_LOOPBK            (1 << 1)  /* RX reads the TX pin */
#define EUSART_CFG0_OVS_SHIFT         (5)       /* Oversampling (async) */
#define EUSART_CFG0_OVS_MASK          (7 << EUSART_CFG0_OVS_SHIFT)
#  define EUSART_CFG0_OVS_X16         (0 << EUSART_CFG0_OVS_SHIFT)
#  define EUSART_CFG0_OVS_X8          (1 << EUSART_CFG0_OVS_SHIFT)
#  define EUSART_CFG0_OVS_X6          (2 << EUSART_CFG0_OVS_SHIFT)
#  define EUSART_CFG0_OVS_X4          (3 << EUSART_CFG0_OVS_SHIFT)
#define EUSART_CFG0_MSBF              (1 << 10) /* MSB first */
#define EUSART_CFG0_RXINV             (1 << 13)
#define EUSART_CFG0_TXINV             (1 << 14)

/* Configuration 1 */

#define EUSART_CFG1_TXFIW_SHIFT       (16)      /* TX FIFO watermark */
#define EUSART_CFG1_TXFIW_MASK        (0xf << EUSART_CFG1_TXFIW_SHIFT)
#  define EUSART_CFG1_TXFIW(n) \
     ((uint32_t)((n) - 1) << EUSART_CFG1_TXFIW_SHIFT)
#define EUSART_CFG1_RXFIW_SHIFT       (27)      /* RX FIFO watermark */
#define EUSART_CFG1_RXFIW_MASK        (0xf << EUSART_CFG1_RXFIW_SHIFT)
#  define EUSART_CFG1_RXFIW(n) \
     ((uint32_t)((n) - 1) << EUSART_CFG1_RXFIW_SHIFT)

/* Configuration 2 (synchronous mode) */

#define EUSART_CFG2_MASTER            (1 << 0)  /* Main (master) mode */
#define EUSART_CFG2_CLKPOL            (1 << 1)  /* SCLK idles high */
#define EUSART_CFG2_CLKPHA            (1 << 2)  /* Sample on trailing edge */
#define EUSART_CFG2_CSINV             (1 << 3)  /* CS active high */
#define EUSART_CFG2_AUTOTX            (1 << 4)
#define EUSART_CFG2_AUTOCS            (1 << 5)  /* Hardware CS (reset: 1) */
#define EUSART_CFG2_SDIV_SHIFT        (24)      /* f / (SDIV + 1) */
#define EUSART_CFG2_SDIV_MASK         (0xff << EUSART_CFG2_SDIV_SHIFT)
#  define EUSART_CFG2_SDIV(n) \
     ((uint32_t)(n) << EUSART_CFG2_SDIV_SHIFT)
#define EUSART_CFG2_SDIV_MAX          255

/* Frame format */

#define EUSART_FRAMECFG_DATABITS_SHIFT (0)     /* 7-16 data bits */
#define EUSART_FRAMECFG_DATABITS_MASK \
  (0xf << EUSART_FRAMECFG_DATABITS_SHIFT)
#  define EUSART_FRAMECFG_DATABITS(n) \
     ((uint32_t)((n) - 6) << EUSART_FRAMECFG_DATABITS_SHIFT)
#define EUSART_FRAMECFG_PARITY_SHIFT  (8)       /* Parity (async) */
#define EUSART_FRAMECFG_PARITY_MASK   (3 << EUSART_FRAMECFG_PARITY_SHIFT)
#  define EUSART_FRAMECFG_PARITY_NONE (0 << EUSART_FRAMECFG_PARITY_SHIFT)
#  define EUSART_FRAMECFG_PARITY_EVEN (2 << EUSART_FRAMECFG_PARITY_SHIFT)
#  define EUSART_FRAMECFG_PARITY_ODD  (3 << EUSART_FRAMECFG_PARITY_SHIFT)
#define EUSART_FRAMECFG_STOPBITS_SHIFT (12)    /* Stop bits (async) */
#define EUSART_FRAMECFG_STOPBITS_MASK \
  (3 << EUSART_FRAMECFG_STOPBITS_SHIFT)
#  define EUSART_FRAMECFG_STOPBITS_ONE \
     (1 << EUSART_FRAMECFG_STOPBITS_SHIFT)
#  define EUSART_FRAMECFG_STOPBITS_TWO \
     (3 << EUSART_FRAMECFG_STOPBITS_SHIFT)

/* Clock divider: br = f / (OVS * (1 + DIV / 32)), 5 fractional bits */

#define EUSART_CLKDIV_DIV_SHIFT       (3)
#define EUSART_CLKDIV_DIV_MASK        (0xfffff << EUSART_CLKDIV_DIV_SHIFT)
#  define EUSART_CLKDIV_DIV(n) \
     ((uint32_t)(n) << EUSART_CLKDIV_DIV_SHIFT)
#define EUSART_CLKDIV_DIV_MAX         0xfffff

/* RX data */

#define EUSART_RXDATA_MASK            0x1ff     /* Up to 9 data bits */

/* Command */

#define EUSART_CMD_RXEN               (1 << 0)
#define EUSART_CMD_RXDIS              (1 << 1)
#define EUSART_CMD_TXEN               (1 << 2)
#define EUSART_CMD_TXDIS              (1 << 3)
#define EUSART_CMD_RXBLOCKEN          (1 << 4)
#define EUSART_CMD_RXBLOCKDIS         (1 << 5)
#define EUSART_CMD_TXTRIEN            (1 << 6)
#define EUSART_CMD_TXTRIDIS           (1 << 7)
#define EUSART_CMD_CLEARTX            (1 << 8)  /* Empty the TX FIFO */

/* Status */

#define EUSART_STATUS_RXENS           (1 << 0)  /* Receiver enabled */
#define EUSART_STATUS_TXENS           (1 << 1)  /* Transmitter enabled */
#define EUSART_STATUS_TXC             (1 << 5)  /* All data shifted out */
#define EUSART_STATUS_TXFL            (1 << 6)  /* TX FIFO level (TXFIW) */
#define EUSART_STATUS_RXFL            (1 << 7)  /* RX FIFO level (RXFIW) */
#define EUSART_STATUS_RXFULL          (1 << 8)
#define EUSART_STATUS_RXIDLE          (1 << 12)
#define EUSART_STATUS_TXIDLE          (1 << 13)
#define EUSART_STATUS_TXFCNT_SHIFT    (16)      /* Words in TX FIFO */
#define EUSART_STATUS_TXFCNT_MASK     (0x1f << EUSART_STATUS_TXFCNT_SHIFT)
#define EUSART_STATUS_CLEARTXBUSY     (1 << 25) /* CLEARTX busy */

/* Interrupt flags and enables */

#define EUSART_INT_TXC                (1 << 0)
#define EUSART_INT_TXFL               (1 << 1)
#define EUSART_INT_RXFL               (1 << 2)
#define EUSART_INT_RXFULL             (1 << 3)
#define EUSART_INT_RXOF               (1 << 4)  /* RX FIFO overflow */
#define EUSART_INT_RXUF               (1 << 5)  /* RX FIFO underflow */
#define EUSART_INT_TXOF               (1 << 6)  /* TX FIFO overflow */
#define EUSART_INT_TXUF               (1 << 7)  /* TX FIFO underflow */
#define EUSART_INT_PERR               (1 << 8)  /* Parity error */
#define EUSART_INT_FERR               (1 << 9)  /* Framing error */
#define EUSART_INT_LOADERR            (1 << 11)
#define EUSART_INT_TXIDLE             (1 << 13)
#define EUSART_INT_RXTO               (1 << 25) /* RX timeout */
#define EUSART_INT_ALL                0x030d3fff

/* Synchronization busy */

#define EUSART_SYNCBUSY_RXEN          (1 << 3)
#define EUSART_SYNCBUSY_RXDIS         (1 << 4)
#define EUSART_SYNCBUSY_TXEN          (1 << 5)
#define EUSART_SYNCBUSY_TXDIS         (1 << 6)
#define EUSART_SYNCBUSY_MASK          0x00000fff

#endif /* __ARCH_ARM_SRC_EFR32_HARDWARE_EFR32_EUSART_H */
