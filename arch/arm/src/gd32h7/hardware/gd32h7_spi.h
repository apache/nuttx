/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_spi.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_SPI_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_SPI_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The GD32H7 SPI has a 16 x 32-bit FIFO per direction and the register
 * layout of the STM32H7 SPI.  There are six instances: SPI1 and SPI2 on
 * APB1, SPI0, SPI3, SPI4 and SPI5 on APB2 (User Manual Rev1.8, chapter 27).
 * The kernel clock of each instance is selected in RCU_CFG5.
 */

/* Register offsets *********************************************************/

#define GD32H7_SPI_CTL0_OFFSET     0x0000  /* Control register 0 */
#define GD32H7_SPI_CTL1_OFFSET     0x0004  /* Control register 1 */
#define GD32H7_SPI_CFG0_OFFSET     0x0008  /* Configuration register 0 */
#define GD32H7_SPI_CFG1_OFFSET     0x000c  /* Configuration register 1 */
#define GD32H7_SPI_INT_OFFSET      0x0010  /* Interrupt enable register */
#define GD32H7_SPI_STAT_OFFSET     0x0014  /* Status register */
#define GD32H7_SPI_STATC_OFFSET    0x0018  /* Status clear register */
#define GD32H7_SPI_TDATA_OFFSET    0x0020  /* Transmit data register */
#define GD32H7_SPI_RDATA_OFFSET    0x0030  /* Receive data register */
#define GD32H7_SPI_CRCPOLY_OFFSET  0x0040  /* CRC polynomial register */
#define GD32H7_SPI_TCRC_OFFSET     0x0044  /* Transmit CRC register */
#define GD32H7_SPI_RCRC_OFFSET     0x0048  /* Receive CRC register */
#define GD32H7_SPI_URDATA_OFFSET   0x004c  /* Underrun data register */
#define GD32H7_SPI_I2SCTL_OFFSET   0x0050  /* I2S control register */
#define GD32H7_SPI_QCTL_OFFSET     0x0080  /* Quad-SPI control (SPI3/4) */
#define GD32H7_SPI_RXDLYCK_OFFSET  0x00fc  /* Receive clock delay register */

/* Register bit definitions *************************************************/

/* Control register 0 */

#define SPI_CTL0_SPIEN             (1 << 0)   /* SPI enable */
#define SPI_CTL0_MASP              (1 << 8)   /* Master auto suspend in RX */
#define SPI_CTL0_MSTART            (1 << 9)   /* Master start transfer */
#define SPI_CTL0_MSPDR             (1 << 10)  /* Master suspend request */
#define SPI_CTL0_NSSI              (1 << 12)  /* Internal NSS input level */
#define SPI_CTL0_CRCFS             (1 << 13)  /* Full scale CRC polynomial */
#define SPI_CTL0_RXCRCI            (1 << 14)  /* Receive CRC init pattern */
#define SPI_CTL0_TXCRCI            (1 << 15)  /* Transmit CRC init pattern */
#define SPI_CTL0_IOAFEN            (1 << 16)  /* IO AF configuration lock */

/* Control register 1 */

#define SPI_CTL1_TXSIZE_SHIFT      (0)        /* Frames to transfer, 0: endless */
#define SPI_CTL1_TXSIZE_MASK       (0xffff << SPI_CTL1_TXSIZE_SHIFT)
#define SPI_CTL1_TXSER_SHIFT       (16)       /* TXSIZE reload value */
#define SPI_CTL1_TXSER_MASK        (0xffff << SPI_CTL1_TXSER_SHIFT)

/* Configuration register 0 (write protected while SPIEN is set, except
 * for DMATEN and DMAREN).
 */

#define SPI_CFG0_DZ_SHIFT          (0)        /* Data frame size minus one */
#define SPI_CFG0_DZ_MASK           (0x1f << SPI_CFG0_DZ_SHIFT)
#  define SPI_CFG0_DZ(n)           ((uint32_t)((n) - 1) << SPI_CFG0_DZ_SHIFT)
#define SPI_CFG0_FIFOLVL_SHIFT     (5)        /* Frames per packet minus one */
#define SPI_CFG0_FIFOLVL_MASK      (0xf << SPI_CFG0_FIFOLVL_SHIFT)
#define SPI_CFG0_TXUROP_SHIFT      (9)        /* Slave underrun operation */
#define SPI_CFG0_TXUROP_MASK       (3 << SPI_CFG0_TXUROP_SHIFT)
#define SPI_CFG0_TXURDT_SHIFT      (11)       /* Slave underrun detection */
#define SPI_CFG0_TXURDT_MASK       (3 << SPI_CFG0_TXURDT_SHIFT)
#define SPI_CFG0_DMAREN            (1 << 14)  /* Receive DMA enable */
#define SPI_CFG0_DMATEN            (1 << 15)  /* Transmit DMA enable */
#define SPI_CFG0_CRCSZ_SHIFT       (16)       /* CRC size */
#define SPI_CFG0_CRCSZ_MASK        (0x1f << SPI_CFG0_CRCSZ_SHIFT)
#define SPI_CFG0_CRCEN             (1 << 22)  /* CRC calculation enable */
#define SPI_CFG0_BYTEN             (1 << 23)  /* FIFO accessed by byte */
#define SPI_CFG0_WORDEN            (1 << 24)  /* FIFO accessed by word */
#define SPI_CFG0_PSC_SHIFT         (28)       /* Master clock prescaler */
#define SPI_CFG0_PSC_MASK          (7 << SPI_CFG0_PSC_SHIFT)
#  define SPI_CFG0_PSC(n)          ((uint32_t)(n) << SPI_CFG0_PSC_SHIFT)

/* Configuration register 1 (write protected while SPIEN is set) */

#define SPI_CFG1_MSSD_SHIFT        (0)        /* Master NSS to data delay */
#define SPI_CFG1_MSSD_MASK         (0xf << SPI_CFG1_MSSD_SHIFT)
#define SPI_CFG1_MDFD_SHIFT        (4)        /* Master inter-frame delay */
#define SPI_CFG1_MDFD_MASK         (0xf << SPI_CFG1_MDFD_SHIFT)
#define SPI_CFG1_SWPMIO            (1 << 15)  /* Swap MOSI and MISO */
#define SPI_CFG1_RO                (1 << 16)  /* Receive only */
#define SPI_CFG1_BDOEN             (1 << 17)  /* Bidirectional output */
#define SPI_CFG1_BDEN              (1 << 18)  /* Bidirectional enable */
#define SPI_CFG1_TMOD              (1 << 21)  /* TI mode */
#define SPI_CFG1_MSTMOD            (1 << 22)  /* Master mode */
#define SPI_CFG1_LF                (1 << 23)  /* LSB first */
#define SPI_CFG1_CKPH              (1 << 24)  /* Clock phase */
#define SPI_CFG1_CKPL              (1 << 25)  /* Clock polarity */
#define SPI_CFG1_NSSIM             (1 << 26)  /* NSS managed by NSSI */
#define SPI_CFG1_NSSIOPL           (1 << 28)  /* NSS polarity */
#define SPI_CFG1_NSSDRV            (1 << 29)  /* NSS output enable */
#define SPI_CFG1_NSSCTL            (1 << 30)  /* NSS pulse between frames */
#define SPI_CFG1_AFCTL             (1 << 31)  /* Keep the pins driven while
                                               * the SPI is disabled */

/* Interrupt enable register */

#define SPI_INT_RPIE               (1 << 0)   /* RP interrupt */
#define SPI_INT_TPIE               (1 << 1)   /* TP interrupt */
#define SPI_INT_DPIE               (1 << 2)   /* DP interrupt */
#define SPI_INT_ESTCIE             (1 << 3)   /* End of transfer interrupt */
#define SPI_INT_TXFIE              (1 << 4)   /* TXSIZE filled interrupt */
#define SPI_INT_TXUREIE            (1 << 5)   /* Underrun error interrupt */
#define SPI_INT_RXOREIE            (1 << 6)   /* Overrun error interrupt */
#define SPI_INT_CRCERIE            (1 << 7)   /* CRC error interrupt */
#define SPI_INT_FEIE               (1 << 8)   /* TI frame error interrupt */
#define SPI_INT_CONFEIE            (1 << 9)   /* Configuration error int. */
#define SPI_INT_TXSERFIE           (1 << 10)  /* TXSER reload interrupt */

/* Status register */

#define SPI_STAT_RP                (1 << 0)   /* RxFIFO holds a packet */
#define SPI_STAT_TP                (1 << 1)   /* TxFIFO has room for a packet */
#define SPI_STAT_DP                (1 << 2)   /* Duplex packet */
#define SPI_STAT_ET                (1 << 3)   /* End of transfer */
#define SPI_STAT_TXF               (1 << 4)   /* TXSIZE frames written */
#define SPI_STAT_TXURERR           (1 << 5)   /* Underrun error */
#define SPI_STAT_RXORERR           (1 << 6)   /* Overrun error */
#define SPI_STAT_CRCERR            (1 << 7)   /* CRC error */
#define SPI_STAT_FERR              (1 << 8)   /* TI frame error */
#define SPI_STAT_CONFERR           (1 << 9)   /* Configuration error */
#define SPI_STAT_TXSERF            (1 << 10)  /* TXSER reloaded */
#define SPI_STAT_SPD               (1 << 11)  /* Suspended */
#define SPI_STAT_TC                (1 << 12)  /* TxFIFO transmission done */
#define SPI_STAT_RPLVL_SHIFT       (13)       /* RxFIFO packing level */
#define SPI_STAT_RPLVL_MASK        (3 << SPI_STAT_RPLVL_SHIFT)
#define SPI_STAT_RWNE              (1 << 15)  /* RxFIFO word not empty */
#define SPI_STAT_CTXSIZE_SHIFT     (16)       /* Frames left in TXSIZE */
#define SPI_STAT_CTXSIZE_MASK      (0xffff << SPI_STAT_CTXSIZE_SHIFT)

/* Status clear register */

#define SPI_STATC_ETC              (1 << 3)   /* Clear ET */
#define SPI_STATC_TXFC             (1 << 4)   /* Clear TXF */
#define SPI_STATC_TXURERRC         (1 << 5)   /* Clear TXURERR */
#define SPI_STATC_RXORERRC         (1 << 6)   /* Clear RXORERR */
#define SPI_STATC_CRCERRC          (1 << 7)   /* Clear CRCERR */
#define SPI_STATC_FERRC            (1 << 8)   /* Clear FERR */
#define SPI_STATC_CONFERRC         (1 << 9)   /* Clear CONFERR */
#define SPI_STATC_TXSERFC          (1 << 10)  /* Clear TXSERF */
#define SPI_STATC_SPDC             (1 << 11)  /* Clear SPD */
#define SPI_STATC_ALL              (0xff8)

/* I2S control register (written while I2SEN is clear, except I2SEN) */

#define SPI_I2SCTL_CHLEN           (1 << 0)   /* Channel length: 32 bits */
#define SPI_I2SCTL_DTLEN_SHIFT     (1)        /* Data length */
#define SPI_I2SCTL_DTLEN_MASK      (3 << SPI_I2SCTL_DTLEN_SHIFT)
#  define SPI_I2SCTL_DTLEN_16BIT   (0 << SPI_I2SCTL_DTLEN_SHIFT)
#  define SPI_I2SCTL_DTLEN_24BIT   (1 << SPI_I2SCTL_DTLEN_SHIFT)
#  define SPI_I2SCTL_DTLEN_32BIT   (2 << SPI_I2SCTL_DTLEN_SHIFT)
#define SPI_I2SCTL_CKPL            (1 << 3)   /* CK idle high */
#define SPI_I2SCTL_I2SSTD_SHIFT    (4)        /* Audio standard */
#define SPI_I2SCTL_I2SSTD_MASK     (3 << SPI_I2SCTL_I2SSTD_SHIFT)
#  define SPI_I2SCTL_I2SSTD_PHILIPS (0 << SPI_I2SCTL_I2SSTD_SHIFT)
#  define SPI_I2SCTL_I2SSTD_MSB    (1 << SPI_I2SCTL_I2SSTD_SHIFT)
#  define SPI_I2SCTL_I2SSTD_LSB    (2 << SPI_I2SCTL_I2SSTD_SHIFT)
#  define SPI_I2SCTL_I2SSTD_PCM    (3 << SPI_I2SCTL_I2SSTD_SHIFT)
#define SPI_I2SCTL_PCMSMOD         (1 << 7)   /* PCM long frame sync */
#define SPI_I2SCTL_I2SOPMOD_SHIFT  (8)        /* Operation mode */
#define SPI_I2SCTL_I2SOPMOD_MASK   (3 << SPI_I2SCTL_I2SOPMOD_SHIFT)
#  define SPI_I2SCTL_I2SOPMOD_SLAVETX  (0 << SPI_I2SCTL_I2SOPMOD_SHIFT)
#  define SPI_I2SCTL_I2SOPMOD_SLAVERX  (1 << SPI_I2SCTL_I2SOPMOD_SHIFT)
#  define SPI_I2SCTL_I2SOPMOD_MASTERTX (2 << SPI_I2SCTL_I2SOPMOD_SHIFT)
#  define SPI_I2SCTL_I2SOPMOD_MASTERRX (3 << SPI_I2SCTL_I2SOPMOD_SHIFT)
#define SPI_I2SCTL_I2SEN           (1 << 10)  /* I2S enable */
#define SPI_I2SCTL_I2SSEL          (1 << 11)  /* I2S mode selection */
#define SPI_I2SCTL_DIV_SHIFT       (16)       /* Prescaler, DIV * 2 + OF */
#define SPI_I2SCTL_DIV_MASK        (0xff << SPI_I2SCTL_DIV_SHIFT)
#  define SPI_I2SCTL_DIV(n)        ((uint32_t)(n) << SPI_I2SCTL_DIV_SHIFT)
#define SPI_I2SCTL_OF              (1 << 24)  /* Odd factor of the prescaler */
#define SPI_I2SCTL_MCKOEN          (1 << 25)  /* I2S_MCK output enable */
#define SPI_I2SCTL_I2SCH           (1 << 31)  /* Channel side (read only) */

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_SPI_H */
