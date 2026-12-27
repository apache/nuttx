/****************************************************************************
 * arch/arm/src/n32h7/hardware/n32h76x_spi.h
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

#ifndef __ARCH_ARM_SRC_N32H7_HARDWARE_N32H76X_SPI_H
#define __ARCH_ARM_SRC_N32H7_HARDWARE_N32H76X_SPI_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include "chip.h"
#include "hardware/n32h7_memorymap.h"

#if defined(CONFIG_N32H7_N32H76X)

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The N32H76x SPI registers.  Every register is 16 bits wide and is
 * followed by 16 reserved bits, so consecutive registers are 4 bytes apart.
 * Bit names are those of the N32H7xx user manual, chapter "SPI".
 */

/* Register Offsets *********************************************************/

#define N32_SPI_CTRL1_OFFSET       0x0000  /* Control register 1 */
#define N32_SPI_CTRL2_OFFSET       0x0004  /* Control register 2 */
#define N32_SPI_STS_OFFSET         0x0008  /* Status register */
#define N32_SPI_DAT_OFFSET         0x000c  /* Data register */
#define N32_SPI_CRCTDAT_OFFSET     0x0010  /* Transmit CRC register */
#define N32_SPI_CRCRDAT_OFFSET     0x0014  /* Receive CRC register */
#define N32_SPI_CRCPOLY_OFFSET     0x0018  /* CRC polynomial register */
#define N32_SPI_I2SCFGR_OFFSET     0x001c  /* I2S configuration register */
#define N32_SPI_I2SPREDIV_OFFSET   0x0020  /* I2S linear prescaler register */
#define N32_SPI_RXFIFO_OFFSET      0x0024  /* Receive FIFO data register */
#define N32_SPI_FIFONUM_OFFSET     0x0028  /* FIFO threshold register */
#define N32_SPI_FIFOCNT_OFFSET     0x0030  /* FIFO level register */
#define N32_SPI_TRANSNUM_OFFSET    0x0034  /* Transfer count register */
#define N32_SPI_CR3_OFFSET         0x0038  /* Receive sample delay register */

/* Register Addresses *******************************************************/
#define N32_SPI_CTRL1(b)           ((b) + N32_SPI_CTRL1_OFFSET)
#define N32_SPI_CTRL2(b)           ((b) + N32_SPI_CTRL2_OFFSET)
#define N32_SPI_STS(b)             ((b) + N32_SPI_STS_OFFSET)
#define N32_SPI_DAT(b)             ((b) + N32_SPI_DAT_OFFSET)
#define N32_SPI_CRCTDAT(b)         ((b) + N32_SPI_CRCTDAT_OFFSET)
#define N32_SPI_CRCRDAT(b)         ((b) + N32_SPI_CRCRDAT_OFFSET)
#define N32_SPI_CRCPOLY(b)         ((b) + N32_SPI_CRCPOLY_OFFSET)
#define N32_SPI_I2SCFGR(b)         ((b) + N32_SPI_I2SCFGR_OFFSET)
#define N32_SPI_I2SPREDIV(b)       ((b) + N32_SPI_I2SPREDIV_OFFSET)
#define N32_SPI_RXFIFO(b)          ((b) + N32_SPI_RXFIFO_OFFSET)
#define N32_SPI_FIFONUM(b)         ((b) + N32_SPI_FIFONUM_OFFSET)
#define N32_SPI_FIFOCNT(b)         ((b) + N32_SPI_FIFOCNT_OFFSET)
#define N32_SPI_TRANSNUM(b)        ((b) + N32_SPI_TRANSNUM_OFFSET)
#define N32_SPI_CR3(b)             ((b) + N32_SPI_CR3_OFFSET)

/* Register Bit Definitions *************************************************/

/* Control register 1.  BR, CLKPOL, CLKPHA, DATFF, LSBFF, MSEL, SSMEN and
 * SSEL must only be changed while the SPI is disabled (SPI_CTRL2.SPIEN=0).
 */

#define SPI_CTRL1_BIDIRMODE        (1 << 15)  /* Bit 15: Single-line bidirectional mode */
#define SPI_CTRL1_BIDIROEN         (1 << 14)  /* Bit 14: Bidirectional mode: output enable */
#define SPI_CTRL1_RONLY            (1 << 13)  /* Bit 13: Receive only */
#define SPI_CTRL1_SSMEN            (1 << 12)  /* Bit 12: NSS managed in software */
#define SPI_CTRL1_SSEL             (1 << 11)  /* Bit 11: Internal NSS level, 1 in master mode */
#define SPI_CTRL1_SSOEN            (1 << 10)  /* Bit 10: NSS output enable */
#define SPI_CTRL1_CRCNEXT          (1 << 9)   /* Bit 9: Send the CRC next */
#define SPI_CTRL1_DATFF            (1 << 8)   /* Bit 8: 16-bit (1) or 8-bit (0) frames */
#define SPI_CTRL1_LSBFF            (1 << 7)   /* Bit 7: LSB first */
#define SPI_CTRL1_MSEL             (1 << 6)   /* Bit 6: Master (1) or slave (0) */
#define SPI_CTRL1_CLKPHA           (1 << 5)   /* Bit 5: Sample on the second edge */
#define SPI_CTRL1_CLKPOL           (1 << 4)   /* Bit 4: Clock idle high */
#define SPI_CTRL1_BR_SHIFT         (0)        /* Bits 0-2: Baud rate */
#define SPI_CTRL1_BR_MASK          (7 << SPI_CTRL1_BR_SHIFT)
#define SPI_CTRL1_BR(n)            ((n) << SPI_CTRL1_BR_SHIFT)  /* fPCLK / 2^(n+1) */

/* Control register 2 */

#define SPI_CTRL2_FIFOCLR          (1 << 9)   /* Bit 9: Clear the FIFOs */
#define SPI_CTRL2_FIFOEN           (1 << 8)   /* Bit 8: FIFO mode */
#define SPI_CTRL2_ERRINTEN         (1 << 6)   /* Bit 6: Error interrupt enable */
#define SPI_CTRL2_RNEINTEN         (1 << 5)   /* Bit 5: Receive interrupt enable */
#define SPI_CTRL2_TEINTEN          (1 << 4)   /* Bit 4: Transmit interrupt enable */
#define SPI_CTRL2_CRCEN            (1 << 3)   /* Bit 3: CRC calculation enable */
#define SPI_CTRL2_TDMAEN           (1 << 2)   /* Bit 2: Transmit DMA enable */
#define SPI_CTRL2_RDMAEN           (1 << 1)   /* Bit 1: Receive DMA enable */
#define SPI_CTRL2_SPIEN            (1 << 0)   /* Bit 0: SPI enable */

/* Status register.  The FIFO flags are only meaningful in FIFO mode. */

#define SPI_STS_TE                (1 << 0)   /* Bit 0: Transmit buffer empty */
#define SPI_STS_RNE               (1 << 1)   /* Bit 1: Receive buffer not empty */
#define SPI_STS_BUSY              (1 << 2)   /* Bit 2: Transfer in progress */
#define SPI_STS_CRCERR            (1 << 3)   /* Bit 3: CRC error */
#define SPI_STS_MODERR            (1 << 4)   /* Bit 4: Master mode error */
#define SPI_STS_OVER              (1 << 5)   /* Bit 5: Overrun */
#define SPI_STS_UNDER             (1 << 6)   /* Bit 6: Underrun */
#define SPI_STS_CHSIDE            (1 << 7)   /* Bit 7: Channel side (I2S) */
#define SPI_STS_TXFIFHE           (1 << 8)   /* Bit 8: TX FIFO half empty */
#define SPI_STS_RXFIFHF           (1 << 9)   /* Bit 9: RX FIFO half full */
#define SPI_STS_TXFIFFU           (1 << 10)  /* Bit 10: TX FIFO full */
#define SPI_STS_RXFIFFU           (1 << 11)  /* Bit 11: RX FIFO full */
#define SPI_STS_RXTSCP            (1 << 12)  /* Bit 12: Receive-only transfer complete */

/* FIFO threshold register: the level at which the half-empty TX and the
 * half-full RX flags are raised.  Not used by this driver.
 */

#define SPI_FIFONUM_RXFBSNUM_SHIFT (4)       /* Bits 4-6: RX FIFO half-full threshold */
#define SPI_FIFONUM_RXFBSNUM_MASK  (7 << SPI_FIFONUM_RXFBSNUM_SHIFT)
#define SPI_FIFONUM_TXFBSNUM_SHIFT (0)       /* Bits 0-2: TX FIFO half-empty threshold */
#define SPI_FIFONUM_TXFBSNUM_MASK  (7 << SPI_FIFONUM_TXFBSNUM_SHIFT)

/* FIFO level register: the number of words in each FIFO */

#define SPI_FIFOCNT_RXFIFCNT_SHIFT (4)       /* Bits 4-7: Words in the RX FIFO */
#define SPI_FIFOCNT_RXFIFCNT_MASK  (0xf << SPI_FIFOCNT_RXFIFCNT_SHIFT)
#define SPI_FIFOCNT_TXFIFCNT_SHIFT (0)       /* Bits 0-3: Words in the TX FIFO */
#define SPI_FIFOCNT_TXFIFCNT_MASK  (0xf << SPI_FIFOCNT_TXFIFCNT_SHIFT)

/* Receive sample delay register: the MISO sampling clock is delayed by
 * DELAYTIME half APB clock periods (master full-duplex and receive-only
 * modes only).
 */

#define SPI_CR3_DELAYTIME_SHIFT    (0)       /* Bits 0-3: Sampling delay */
#define SPI_CR3_DELAYTIME_MASK     (0xf << SPI_CR3_DELAYTIME_SHIFT)

#endif /* CONFIG_N32H7_N32H76X */
#endif /* __ARCH_ARM_SRC_N32H7_HARDWARE_N32H76X_SPI_H */
