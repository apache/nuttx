/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_sdio.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_SDIO_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_SDIO_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The GD32H7 SDIO has an internal DMA (IDMA) and a 16 x 32-bit FIFO.  There
 * are two instances: SDIO0 on AHB3 and SDIO1 on AHB2 (User Manual Rev1.8,
 * chapter 36).  The kernel clock CK_SDIO is PLL0Q or PLL1R, selected in
 * RCU_CFG4 (SDIO0) and RCU_CFG3 (SDIO1).
 */

/* Register offsets *********************************************************/

#define GD32H7_SDIO_PWRCTL_OFFSET       0x0000  /* Power control */
#define GD32H7_SDIO_CLKCTL_OFFSET       0x0004  /* Clock control */
#define GD32H7_SDIO_CMDAGMT_OFFSET      0x0008  /* Command argument */
#define GD32H7_SDIO_CMDCTL_OFFSET       0x000c  /* Command control */
#define GD32H7_SDIO_RSPCMDIDX_OFFSET    0x0010  /* Command index response */
#define GD32H7_SDIO_RESP0_OFFSET        0x0014  /* Response 0 */
#define GD32H7_SDIO_RESP1_OFFSET        0x0018  /* Response 1 */
#define GD32H7_SDIO_RESP2_OFFSET        0x001c  /* Response 2 */
#define GD32H7_SDIO_RESP3_OFFSET        0x0020  /* Response 3 */
#define GD32H7_SDIO_DATATO_OFFSET       0x0024  /* Data timeout */
#define GD32H7_SDIO_DATALEN_OFFSET      0x0028  /* Data length */
#define GD32H7_SDIO_DATACTL_OFFSET      0x002c  /* Data control */
#define GD32H7_SDIO_DATACNT_OFFSET      0x0030  /* Data counter */
#define GD32H7_SDIO_STAT_OFFSET         0x0034  /* Status */
#define GD32H7_SDIO_INTC_OFFSET         0x0038  /* Interrupt clear */
#define GD32H7_SDIO_INTEN_OFFSET        0x003c  /* Interrupt enable */
#define GD32H7_SDIO_ACKTO_OFFSET        0x0040  /* Boot ACK timeout */
#define GD32H7_SDIO_IDMACTL_OFFSET      0x0050  /* IDMA control */
#define GD32H7_SDIO_IDMASIZE_OFFSET     0x0054  /* IDMA buffer size */
#define GD32H7_SDIO_IDMAADDR0_OFFSET    0x0058  /* IDMA buffer 0 address */
#define GD32H7_SDIO_IDMAADDR1_OFFSET    0x005c  /* IDMA buffer 1 address */
#define GD32H7_SDIO_FIFO_OFFSET         0x0080  /* FIFO data */

/* Register bit definitions *************************************************/

/* PWRCTL */

#define SDIO_PWRCTL_PWRCTL_SHIFT        (0)
#define SDIO_PWRCTL_PWRCTL_MASK         (3 << SDIO_PWRCTL_PWRCTL_SHIFT)
#  define SDIO_PWRCTL_PWRCTL_OFF        (0 << SDIO_PWRCTL_PWRCTL_SHIFT)
#  define SDIO_PWRCTL_PWRCTL_CYCLE      (2 << SDIO_PWRCTL_PWRCTL_SHIFT)
#  define SDIO_PWRCTL_PWRCTL_ON         (3 << SDIO_PWRCTL_PWRCTL_SHIFT)
#define SDIO_PWRCTL_VSSTART             (1 << 2)  /* Voltage switch start */
#define SDIO_PWRCTL_VSEN                (1 << 3)  /* Voltage switch enable */
#define SDIO_PWRCTL_DIRPS               (1 << 4)  /* Direction polarity */

/* CLKCTL.  SDIO_CLK = CK_SDIO / (2 * DIV), or CK_SDIO when DIV is 0. */

#define SDIO_CLKCTL_DIV_SHIFT           (0)
#define SDIO_CLKCTL_DIV_MASK            (0x3ff << SDIO_CLKCTL_DIV_SHIFT)
#  define SDIO_CLKCTL_DIV(n)            ((n) << SDIO_CLKCTL_DIV_SHIFT)
#define SDIO_CLKCTL_CLKPWRSAV           (1 << 12) /* Clock off when idle */
#define SDIO_CLKCTL_BUSMODE_SHIFT       (14)
#define SDIO_CLKCTL_BUSMODE_MASK        (3 << SDIO_CLKCTL_BUSMODE_SHIFT)
#  define SDIO_CLKCTL_BUSMODE_1BIT      (0 << SDIO_CLKCTL_BUSMODE_SHIFT)
#  define SDIO_CLKCTL_BUSMODE_4BIT      (1 << SDIO_CLKCTL_BUSMODE_SHIFT)
#  define SDIO_CLKCTL_BUSMODE_8BIT      (2 << SDIO_CLKCTL_BUSMODE_SHIFT)
#define SDIO_CLKCTL_CLKEDGE             (1 << 16) /* Dephasing selection */
#define SDIO_CLKCTL_HWEN                (1 << 17) /* HW flow control */
#define SDIO_CLKCTL_DRSEL               (1 << 18) /* DDR */
#define SDIO_CLKCTL_BUSSP               (1 << 19) /* SDR50/DDR50/SDR104 */
#define SDIO_CLKCTL_RCLK_SHIFT          (20)      /* Receive clock */
#define SDIO_CLKCTL_RCLK_MASK           (3 << SDIO_CLKCTL_RCLK_SHIFT)

/* CMDCTL */

#define SDIO_CMDCTL_CMDIDX_SHIFT        (0)
#define SDIO_CMDCTL_CMDIDX_MASK         (0x3f << SDIO_CMDCTL_CMDIDX_SHIFT)
#define SDIO_CMDCTL_TREN                (1 << 6)  /* Data transfer command */
#define SDIO_CMDCTL_TRSTOP              (1 << 7)  /* Stop transfer command */
#define SDIO_CMDCTL_CMDRESP_SHIFT       (8)
#define SDIO_CMDCTL_CMDRESP_MASK        (3 << SDIO_CMDCTL_CMDRESP_SHIFT)
#  define SDIO_CMDCTL_CMDRESP_NONE      (0 << SDIO_CMDCTL_CMDRESP_SHIFT)
#  define SDIO_CMDCTL_CMDRESP_SHORT     (1 << SDIO_CMDCTL_CMDRESP_SHIFT)
#  define SDIO_CMDCTL_CMDRESP_NOCRC     (2 << SDIO_CMDCTL_CMDRESP_SHIFT)
#  define SDIO_CMDCTL_CMDRESP_LONG      (3 << SDIO_CMDCTL_CMDRESP_SHIFT)
#define SDIO_CMDCTL_INTWAIT             (1 << 10) /* Wait for interrupt */
#define SDIO_CMDCTL_WAITDEND            (1 << 11) /* Wait for data end */
#define SDIO_CMDCTL_CSMEN               (1 << 12) /* Command state machine */
#define SDIO_CMDCTL_HOLD                (1 << 13) /* Hold new data block */
#define SDIO_CMDCTL_BOOTMOD             (1 << 14) /* Alternative boot */
#define SDIO_CMDCTL_BOOTMODEN           (1 << 15) /* Boot procedure */
#define SDIO_CMDCTL_CMDSR               (1 << 16) /* Suspend or resume */

/* RSPCMDIDX */

#define SDIO_RSPCMDIDX_MASK             (0x3f)

/* DATALEN */

#define SDIO_DATALEN_MASK               (0x01ffffff)

/* DATACTL */

#define SDIO_DATACTL_DATAEN             (1 << 0)  /* Data transfer enable */
#define SDIO_DATACTL_DATADIR            (1 << 1)  /* 1: from the card */
#define SDIO_DATACTL_TRANSMOD_SHIFT     (2)
#define SDIO_DATACTL_TRANSMOD_MASK      (3 << SDIO_DATACTL_TRANSMOD_SHIFT)
#  define SDIO_DATACTL_TRANSMOD_BLOCK   (0 << SDIO_DATACTL_TRANSMOD_SHIFT)
#  define SDIO_DATACTL_TRANSMOD_BYTE    (1 << SDIO_DATACTL_TRANSMOD_SHIFT)
#  define SDIO_DATACTL_TRANSMOD_STREAM  (2 << SDIO_DATACTL_TRANSMOD_SHIFT)
#  define SDIO_DATACTL_TRANSMOD_CMD12   (3 << SDIO_DATACTL_TRANSMOD_SHIFT)
#define SDIO_DATACTL_BLKSZ_SHIFT        (4)       /* Block size 2^n bytes */
#define SDIO_DATACTL_BLKSZ_MASK         (15 << SDIO_DATACTL_BLKSZ_SHIFT)
#define SDIO_DATACTL_ACKEN              (1 << 12) /* Boot acknowledgment */
#define SDIO_DATACTL_FIFOREST           (1 << 13) /* Flush the FIFO */

/* STAT, INTC and INTEN share the bit positions of the flags */

#define SDIO_STAT_CCRCERR               (1 << 0)  /* Response CRC error */
#define SDIO_STAT_DTCRCERR              (1 << 1)  /* Data CRC error */
#define SDIO_STAT_CMDTMOUT              (1 << 2)  /* Response timeout */
#define SDIO_STAT_DTTMOUT               (1 << 3)  /* Data timeout */
#define SDIO_STAT_TXURE                 (1 << 4)  /* TX FIFO underrun */
#define SDIO_STAT_RXORE                 (1 << 5)  /* RX FIFO overrun */
#define SDIO_STAT_CMDRECV               (1 << 6)  /* Response received */
#define SDIO_STAT_CMDSEND               (1 << 7)  /* Command sent */
#define SDIO_STAT_DTEND                 (1 << 8)  /* Data end */
#define SDIO_STAT_DATHOLD               (1 << 9)  /* Data transfer hold */
#define SDIO_STAT_DTBLKEND              (1 << 10) /* Data block end */
#define SDIO_STAT_DATABOR               (1 << 11) /* Aborted by CMD12 */

/* The two lines have the path active flags swapped */

#ifdef CONFIG_GD32H7_GD32H77X_78X
#  define SDIO_STAT_DATSTA              (1 << 12) /* Data path active */
#  define SDIO_STAT_CMDSTA              (1 << 13) /* Command path active */
#else
#  define SDIO_STAT_CMDSTA              (1 << 12) /* Command path active */
#  define SDIO_STAT_DATSTA              (1 << 13) /* Data path active */
#endif

#define SDIO_STAT_TFH                   (1 << 14) /* TX FIFO half empty */
#define SDIO_STAT_RFH                   (1 << 15) /* RX FIFO half full */
#define SDIO_STAT_TFF                   (1 << 16) /* TX FIFO full */
#define SDIO_STAT_RFF                   (1 << 17) /* RX FIFO full */
#define SDIO_STAT_TFE                   (1 << 18) /* TX FIFO empty */
#define SDIO_STAT_RFE                   (1 << 19) /* RX FIFO empty */
#define SDIO_STAT_DAT0BSY               (1 << 20) /* DAT0 busy */
#define SDIO_STAT_DAT0BSYEND            (1 << 21) /* DAT0 busy end */
#define SDIO_STAT_SDIOINT               (1 << 22) /* SD I/O interrupt */
#define SDIO_STAT_ACKFAIL               (1 << 23) /* Boot ACK fail */
#define SDIO_STAT_ACKTO                 (1 << 24) /* Boot ACK timeout */
#define SDIO_STAT_VSEND                 (1 << 25) /* Voltage switch end */
#define SDIO_STAT_CLKSTOP               (1 << 26) /* Clock stopped */
#define SDIO_STAT_IDMAERR               (1 << 27) /* IDMA error */
#define SDIO_STAT_IDMAEND               (1 << 28) /* IDMA buffer end */

#define SDIO_INTC_CCRCERRC              (1 << 0)
#define SDIO_INTC_DTCRCERRC             (1 << 1)
#define SDIO_INTC_CMDTMOUTC             (1 << 2)
#define SDIO_INTC_DTTMOUTC              (1 << 3)
#define SDIO_INTC_TXUREC                (1 << 4)
#define SDIO_INTC_RXOREC                (1 << 5)
#define SDIO_INTC_CMDRECVC              (1 << 6)
#define SDIO_INTC_CMDSENDC              (1 << 7)
#define SDIO_INTC_DTENDC                (1 << 8)
#define SDIO_INTC_DATHOLDC              (1 << 9)
#define SDIO_INTC_DTBLKENDC             (1 << 10)
#define SDIO_INTC_DATABORC              (1 << 11)
#define SDIO_INTC_DAT0BSYENDC           (1 << 21)
#define SDIO_INTC_SDIOINTC              (1 << 22)
#define SDIO_INTC_ACKFAILC              (1 << 23)
#define SDIO_INTC_ACKTOC                (1 << 24)
#define SDIO_INTC_VSENDC                (1 << 25)
#define SDIO_INTC_CLKSTOPC              (1 << 26)
#define SDIO_INTC_IDMAERRC              (1 << 27)
#define SDIO_INTC_IDMAENDC              (1 << 28)

#define SDIO_INTC_ALLFLAGS              (0x1fe00fff)

#define SDIO_INTEN_CCRCERRIE            (1 << 0)
#define SDIO_INTEN_DTCRCERRIE           (1 << 1)
#define SDIO_INTEN_CMDTMOUTIE           (1 << 2)
#define SDIO_INTEN_DTTMOUTIE            (1 << 3)
#define SDIO_INTEN_TXUREIE              (1 << 4)
#define SDIO_INTEN_RXOREIE              (1 << 5)
#define SDIO_INTEN_CMDRECVIE            (1 << 6)
#define SDIO_INTEN_CMDSENDIE            (1 << 7)
#define SDIO_INTEN_DTENDIE              (1 << 8)
#define SDIO_INTEN_DATHOLDIE            (1 << 9)
#define SDIO_INTEN_DTBLKENDIE           (1 << 10)
#define SDIO_INTEN_DATABORIE            (1 << 11)
#define SDIO_INTEN_TFHIE                (1 << 14)
#define SDIO_INTEN_RFHIE                (1 << 15)
#define SDIO_INTEN_RFFIE                (1 << 17)
#define SDIO_INTEN_TFEIE                (1 << 18)
#define SDIO_INTEN_DAT0BSYENDIE         (1 << 21)
#define SDIO_INTEN_SDIOINTIE            (1 << 22)
#define SDIO_INTEN_ACKFAILIE            (1 << 23)
#define SDIO_INTEN_ACKTOIE              (1 << 24)
#define SDIO_INTEN_VSENDIE              (1 << 25)
#define SDIO_INTEN_CLKSTOPIE            (1 << 26)
#define SDIO_INTEN_IDMAERRIE            (1 << 27)
#define SDIO_INTEN_IDMAENDIE            (1 << 28)

/* IDMACTL */

#define SDIO_IDMACTL_IDMAEN             (1 << 0)  /* IDMA enable */
#define SDIO_IDMACTL_BUFMOD             (1 << 1)  /* Double buffer mode */
#define SDIO_IDMACTL_BUFSEL             (1 << 2)  /* Double buffer select */

/* IDMASIZE: buffer size in units of 8 words (double buffer mode only) */

#define SDIO_IDMASIZE_SHIFT             (5)
#define SDIO_IDMASIZE_MASK              (0xff << SDIO_IDMASIZE_SHIFT)

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_SDIO_H */
