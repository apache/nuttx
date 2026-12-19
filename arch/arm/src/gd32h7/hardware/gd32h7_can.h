/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_can.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_CAN_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_CAN_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The GD32H73x/75x CAN controller has the register layout and the mailbox
 * semantics of the NXP FlexCAN, under other names.  The FlexCAN name of a
 * register or bit is given in the comments where it differs.  Differences
 * from FlexCAN that matter to a driver:
 *
 * - CAN_CTL1 has no bit timing fields: the nominal bit time is only in
 *   CAN_BT (FlexCAN CBT, without the BTF bit).
 * - There are 32 mailboxes at most (no IMASK2/IFLAG2) and one RAM block:
 *   CAN_FDCTL.MDSZ sets the payload of every mailbox, so with 64-byte
 *   payloads only 7 mailboxes fit in the 512 bytes of mailbox RAM.
 * - CAN_CTL0.MSZ counts memory in units of 4 words (one mailbox with an
 *   8-byte payload), not in mailboxes.
 *
 * There are three instances, all on APB2: CAN0, CAN1 and CAN2 (0x4001a000,
 * 0x4001b000, 0x4001c000).
 */

/* Register offsets *********************************************************/

#define GD32H7_CAN_CTL0_OFFSET       0x0000  /* Control 0 (MCR) */
#define GD32H7_CAN_CTL1_OFFSET       0x0004  /* Control 1 (CTRL1) */
#define GD32H7_CAN_TIMER_OFFSET      0x0008  /* Timer (TIMER) */
#define GD32H7_CAN_RMPUBF_OFFSET     0x0010  /* Rx mailbox public filter
                                              * (RXMGMASK) */
#define GD32H7_CAN_ERR0_OFFSET       0x001c  /* Error 0 (ECR) */
#define GD32H7_CAN_ERR1_OFFSET       0x0020  /* Error 1 (ESR1) */
#define GD32H7_CAN_INTEN_OFFSET      0x0028  /* Interrupt enable (IMASK1) */
#define GD32H7_CAN_STAT_OFFSET       0x0030  /* Status (IFLAG1) */
#define GD32H7_CAN_CTL2_OFFSET       0x0034  /* Control 2 (CTRL2) */
#define GD32H7_CAN_CRCC_OFFSET       0x0044  /* CRC for classical frames
                                              * (CRCR) */
#define GD32H7_CAN_RFIFOPUBF_OFFSET  0x0048  /* Rx FIFO public filter
                                              * (RXFGMASK) */
#define GD32H7_CAN_RFIFOIFMN_OFFSET  0x004c  /* Rx FIFO ID filter matching
                                              * number (RXFIR) */
#define GD32H7_CAN_BT_OFFSET         0x0050  /* Bit timing (CBT) */
#define GD32H7_CAN_MB_OFFSET         0x0080  /* Mailbox RAM */
#define GD32H7_CAN_MB_END            0x0280  /* End of the mailbox RAM */

/* Rx FIFO/mailbox private filter x (RXIMRx), x = 0..31 */

#define GD32H7_CAN_RFIFOMPF_OFFSET(x) (0x0880 + ((x) << 2))

#define GD32H7_CAN_PN_CTL0_OFFSET    0x0b00  /* Pretended Networking
                                              * control 0 */
#define GD32H7_CAN_FDCTL_OFFSET      0x0c00  /* FD control (FDCTRL) */
#define GD32H7_CAN_FDBT_OFFSET       0x0c04  /* FD bit timing (FDCBT) */
#define GD32H7_CAN_CRCCFD_OFFSET     0x0c08  /* CRC for classical and FD
                                              * frames (FDCRC) */

/* Register addresses *******************************************************/

#define GD32H7_CAN_CTL0(b)           ((b) + GD32H7_CAN_CTL0_OFFSET)
#define GD32H7_CAN_CTL1(b)           ((b) + GD32H7_CAN_CTL1_OFFSET)
#define GD32H7_CAN_TIMER(b)          ((b) + GD32H7_CAN_TIMER_OFFSET)
#define GD32H7_CAN_RMPUBF(b)         ((b) + GD32H7_CAN_RMPUBF_OFFSET)
#define GD32H7_CAN_ERR0(b)           ((b) + GD32H7_CAN_ERR0_OFFSET)
#define GD32H7_CAN_ERR1(b)           ((b) + GD32H7_CAN_ERR1_OFFSET)
#define GD32H7_CAN_INTEN(b)          ((b) + GD32H7_CAN_INTEN_OFFSET)
#define GD32H7_CAN_STAT(b)           ((b) + GD32H7_CAN_STAT_OFFSET)
#define GD32H7_CAN_CTL2(b)           ((b) + GD32H7_CAN_CTL2_OFFSET)
#define GD32H7_CAN_CRCC(b)           ((b) + GD32H7_CAN_CRCC_OFFSET)
#define GD32H7_CAN_RFIFOPUBF(b)      ((b) + GD32H7_CAN_RFIFOPUBF_OFFSET)
#define GD32H7_CAN_RFIFOIFMN(b)      ((b) + GD32H7_CAN_RFIFOIFMN_OFFSET)
#define GD32H7_CAN_BT(b)             ((b) + GD32H7_CAN_BT_OFFSET)
#define GD32H7_CAN_MB(b)             ((b) + GD32H7_CAN_MB_OFFSET)
#define GD32H7_CAN_RFIFOMPF(b,x)     ((b) + GD32H7_CAN_RFIFOMPF_OFFSET(x))
#define GD32H7_CAN_FDCTL(b)          ((b) + GD32H7_CAN_FDCTL_OFFSET)
#define GD32H7_CAN_FDBT(b)           ((b) + GD32H7_CAN_FDBT_OFFSET)
#define GD32H7_CAN_CRCCFD(b)         ((b) + GD32H7_CAN_CRCCFD_OFFSET)

/* Register bit definitions *************************************************/

/* Control register 0 (MCR).  Reset value 0x5900000f: the controller leaves
 * reset in Inactive mode (INAMOD, HALT, NRDY and INAS set).  SWRST resets
 * every bit except CANDIS, NRDY, INAS and LPS.
 */

#define CAN_CTL0_MSZ_SHIFT           (0)        /* Bits 0-4: Memory size,
                                                 * units of 4 words, minus
                                                 * one (MAXMB) */
#define CAN_CTL0_MSZ_MASK            (0x1f << CAN_CTL0_MSZ_SHIFT)
#  define CAN_CTL0_MSZ(n)            ((((n) - 1) << CAN_CTL0_MSZ_SHIFT) & \
                                      CAN_CTL0_MSZ_MASK)
#define CAN_CTL0_FS_SHIFT            (8)        /* Bits 8-9: Rx FIFO filter
                                                 * format (IDAM) */
#define CAN_CTL0_FS_MASK             (3 << CAN_CTL0_FS_SHIFT)
#define CAN_CTL0_FDEN                (1 << 11)  /* CAN FD enable (FDEN) */
#define CAN_CTL0_MST                 (1 << 12)  /* Mailbox stop
                                                 * transmission (AEN) */
#define CAN_CTL0_LAPRIOEN            (1 << 13)  /* Local arbitration
                                                 * priority (LPRIOEN) */
#define CAN_CTL0_PNMOD               (1 << 14)  /* Pretended Networking
                                                 * mode selection */
#define CAN_CTL0_DMAEN               (1 << 15)  /* Rx FIFO DMA (DMA) */
#define CAN_CTL0_RPFQEN              (1 << 16)  /* Rx private filters and
                                                 * mailbox queue (IRMQ) */
#define CAN_CTL0_SRDIS               (1 << 17)  /* Self reception disable
                                                 * (SRXDIS) */
#define CAN_CTL0_PNS                 (1 << 18)  /* Pretended Networking
                                                 * state */
#define CAN_CTL0_PNEN                (1 << 19)  /* Pretended Networking
                                                 * enable */
#define CAN_CTL0_LPS                 (1 << 20)  /* Low power state
                                                 * (LPMACK) */
#define CAN_CTL0_WERREN              (1 << 21)  /* Error warning enable
                                                 * (WRNEN) */
#define CAN_CTL0_INAS                (1 << 24)  /* Inactive mode state
                                                 * (FRZACK) */
#define CAN_CTL0_SWRST               (1 << 25)  /* Software reset
                                                 * (SOFTRST) */
#define CAN_CTL0_NRDY                (1 << 27)  /* Not ready (NOTRDY) */
#define CAN_CTL0_HALT                (1 << 28)  /* Halt (HALT) */
#define CAN_CTL0_RFEN                (1 << 29)  /* Rx FIFO enable (RFEN) */
#define CAN_CTL0_INAMOD              (1 << 30)  /* Inactive mode enable
                                                 * (FRZ) */
#define CAN_CTL0_CANDIS              (1 << 31)  /* CAN disable (MDIS) */

/* Control register 1 (CTRL1, low half only).  Bits 3, 4, 5, 7 and 12 are
 * written in Inactive mode only.  SWRST does not reset this register.
 */

#define CAN_CTL1_MMOD                (1 << 3)   /* Monitor mode (LOM) */
#define CAN_CTL1_MTO                 (1 << 4)   /* Lowest number mailbox
                                                 * first (LBUF) */
#define CAN_CTL1_TSYNC               (1 << 5)   /* Time synchronization
                                                 * (TSYN) */
#define CAN_CTL1_ABORDIS             (1 << 6)   /* No automatic bus off
                                                 * recovery (BOFFREC) */
#define CAN_CTL1_BSPMOD              (1 << 7)   /* Three samples per bit
                                                 * (SMP) */
#define CAN_CTL1_RWERRIE             (1 << 10)  /* Rx error warning int
                                                 * (RWRNMSK) */
#define CAN_CTL1_TWERRIE             (1 << 11)  /* Tx error warning int
                                                 * (TWRNMSK) */
#define CAN_CTL1_LSCMOD              (1 << 12)  /* Loopback and silent
                                                 * mode (LPB) */
#define CAN_CTL1_ERRSIE              (1 << 14)  /* Error summary int
                                                 * (ERRMSK) */
#define CAN_CTL1_BOIE                (1 << 15)  /* Bus off int (BOFFMSK) */

/* Timer register */

#define CAN_TIMER_CNT_MASK           (0xffff)   /* Bits 0-15: Counter */

/* Error register 0 (ECR).  Writable in Inactive mode only. */

#define CAN_ERR0_TECNT_SHIFT         (0)        /* Bits 0-7: Tx error count
                                                 * (TXERRCNT) */
#define CAN_ERR0_TECNT_MASK          (0xff << CAN_ERR0_TECNT_SHIFT)
#define CAN_ERR0_RECNT_SHIFT         (8)        /* Bits 8-15: Rx error count
                                                 * (RXERRCNT) */
#define CAN_ERR0_RECNT_MASK          (0xff << CAN_ERR0_RECNT_SHIFT)
#define CAN_ERR0_TEFCNT_SHIFT        (16)       /* Bits 16-23: Tx error
                                                 * count, FD data phase */
#define CAN_ERR0_TEFCNT_MASK         (0xff << CAN_ERR0_TEFCNT_SHIFT)
#define CAN_ERR0_REFCNT_SHIFT        (24)       /* Bits 24-31: Rx error
                                                 * count, FD data phase */
#define CAN_ERR0_REFCNT_MASK         (0xff << CAN_ERR0_REFCNT_SHIFT)

/* Error register 1 (ESR1).  The error type flags (bits 10-15 and 26-31)
 * clear when the register is read; the event flags BOF, ERRSF, RWERRIF,
 * TWERRIF, BORF, ERRFSF and ERROVR clear when written with one.
 */

#define CAN_ERR1_ERRSF               (1 << 1)   /* Error summary (ERRINT) */
#define CAN_ERR1_BOF                 (1 << 2)   /* Bus off (BOFFINT) */
#define CAN_ERR1_RS                  (1 << 3)   /* Receiving (RX) */
#define CAN_ERR1_ERRSI_SHIFT         (4)        /* Bits 4-5: Error state
                                                 * (FLTCONF), 1x is bus
                                                 * off */
#define CAN_ERR1_ERRSI_MASK          (3 << CAN_ERR1_ERRSI_SHIFT)
#  define CAN_ERR1_ERRSI_ACTIVE      (0 << CAN_ERR1_ERRSI_SHIFT)
#  define CAN_ERR1_ERRSI_PASSIVE     (1 << CAN_ERR1_ERRSI_SHIFT)
#  define CAN_ERR1_ERRSI_BUSOFF      (2 << CAN_ERR1_ERRSI_SHIFT)
#define CAN_ERR1_TS                  (1 << 6)   /* Transmitting (TX) */
#define CAN_ERR1_IDLEF               (1 << 7)   /* Bus idle (IDLE) */
#define CAN_ERR1_RWERRF              (1 << 8)   /* Rx error count >= 96 */
#define CAN_ERR1_TWERRF              (1 << 9)   /* Tx error count >= 96 */
#define CAN_ERR1_STFERR              (1 << 10)  /* Stuff error (STFERR) */
#define CAN_ERR1_FMERR               (1 << 11)  /* Form error (FRMERR) */
#define CAN_ERR1_CRCERR              (1 << 12)  /* CRC error (CRCERR) */
#define CAN_ERR1_ACKERR              (1 << 13)  /* ACK error (ACKERR) */
#define CAN_ERR1_BDERR               (1 << 14)  /* Bit dominant error
                                                 * (BIT0ERR) */
#define CAN_ERR1_BRERR               (1 << 15)  /* Bit recessive error
                                                 * (BIT1ERR) */
#define CAN_ERR1_RWERRIF             (1 << 16)  /* Rx warning event
                                                 * (RWRNINT) */
#define CAN_ERR1_TWERRIF             (1 << 17)  /* Tx warning event
                                                 * (TWRNINT) */
#define CAN_ERR1_SYN                 (1 << 18)  /* Synchronized (SYNCH) */
#define CAN_ERR1_BORF                (1 << 19)  /* Bus off recovery
                                                 * (BOFFDONEINT) */
#define CAN_ERR1_ERRFSF              (1 << 20)  /* Error summary, FD data
                                                 * phase (ERRINT_FAST) */
#define CAN_ERR1_ERROVR              (1 << 21)  /* Error overrun (ERROVR) */
#define CAN_ERR1_STFFERR             (1 << 26)  /* Stuff error, FD data
                                                 * phase (STFERR_FAST) */
#define CAN_ERR1_FMFERR              (1 << 27)  /* Form error, FD data
                                                 * phase (FRMERR_FAST) */
#define CAN_ERR1_CRCFERR             (1 << 28)  /* CRC error, FD data
                                                 * phase (CRCERR_FAST) */
#define CAN_ERR1_BDFERR              (1 << 30)  /* Bit dominant error, FD
                                                 * data phase */
#define CAN_ERR1_BRFERR              (1 << 31)  /* Bit recessive error, FD
                                                 * data phase */

/* Interrupt enable register (IMASK1) and status register (IFLAG1): one bit
 * per mailbox, MIEx and MSx.  The MSx bits clear when written with one.
 */

#define CAN_STAT_MS(n)               (1u << (n))

/* Control register 2 (CTRL2).  All bits but ERRFSIE and BORIE are written
 * in Inactive mode only.  SWRST does not reset this register.
 */

#define CAN_CTL2_EFDIS               (1 << 11)  /* Edge filtering disable
                                                 * (EDFLTDIS) */
#define CAN_CTL2_ISO                 (1 << 12)  /* ISO CAN FD
                                                 * (ISOCANFDEN) */
#define CAN_CTL2_PREEN               (1 << 14)  /* Protocol exception
                                                 * (PREXCEN) */
#define CAN_CTL2_ITSRC               (1 << 15)  /* Timer source (TIMER_SRC) */
#define CAN_CTL2_IDERTR_RMF          (1 << 16)  /* IDE and RTR filtered
                                                 * (EACEN) */
#define CAN_CTL2_RRFRMS              (1 << 17)  /* Store remote requests
                                                 * (RRS) */
#define CAN_CTL2_RFO                 (1 << 18)  /* Mailboxes filtered
                                                 * first (MRP) */
#define CAN_CTL2_ASD_SHIFT           (19)       /* Bits 19-23: Arbitration
                                                 * start delay (TASD) */
#define CAN_CTL2_ASD_MASK            (0x1f << CAN_CTL2_ASD_SHIFT)
#define CAN_CTL2_RFFN_SHIFT          (24)       /* Bits 24-27: Rx FIFO
                                                 * filter number (RFFN) */
#define CAN_CTL2_RFFN_MASK           (0xf << CAN_CTL2_RFFN_SHIFT)
#define CAN_CTL2_BORIE               (1 << 30)  /* Bus off recovery int
                                                 * (BOFFDONEMSK) */
#define CAN_CTL2_ERRFSIE             (1 << 31)  /* Error summary int, FD
                                                 * data phase
                                                 * (ERRMSK_FAST) */

/* Bit timing register (CBT, without BTF).  Each field holds its value minus
 * one.  Written in Inactive mode only; SWRST does not reset it.
 */

#define CAN_BT_PBS2_SHIFT            (0)        /* Bits 0-4: Phase buffer
                                                 * segment 2 (EPSEG2) */
#define CAN_BT_PBS2_MASK             (0x1f << CAN_BT_PBS2_SHIFT)
#  define CAN_BT_PBS2(n)             ((((n) - 1) << CAN_BT_PBS2_SHIFT) & \
                                      CAN_BT_PBS2_MASK)
#define CAN_BT_PBS1_SHIFT            (5)        /* Bits 5-9: Phase buffer
                                                 * segment 1 (EPSEG1) */
#define CAN_BT_PBS1_MASK             (0x1f << CAN_BT_PBS1_SHIFT)
#  define CAN_BT_PBS1(n)             ((((n) - 1) << CAN_BT_PBS1_SHIFT) & \
                                      CAN_BT_PBS1_MASK)
#define CAN_BT_PTS_SHIFT             (10)       /* Bits 10-15: Propagation
                                                 * segment (EPROPSEG) */
#define CAN_BT_PTS_MASK              (0x3f << CAN_BT_PTS_SHIFT)
#  define CAN_BT_PTS(n)              ((((n) - 1) << CAN_BT_PTS_SHIFT) & \
                                      CAN_BT_PTS_MASK)
#define CAN_BT_SJW_SHIFT             (16)       /* Bits 16-20: Jump width
                                                 * (ERJW) */
#define CAN_BT_SJW_MASK              (0x1f << CAN_BT_SJW_SHIFT)
#  define CAN_BT_SJW(n)              ((((n) - 1) << CAN_BT_SJW_SHIFT) & \
                                      CAN_BT_SJW_MASK)
#define CAN_BT_BAUDPSC_SHIFT         (21)       /* Bits 21-30: Prescaler
                                                 * (EPRESDIV) */
#define CAN_BT_BAUDPSC_MASK          (0x3ff << CAN_BT_BAUDPSC_SHIFT)
#  define CAN_BT_BAUDPSC(n)          ((((n) - 1) << CAN_BT_BAUDPSC_SHIFT) & \
                                      CAN_BT_BAUDPSC_MASK)

/* FD control register (FDCTRL).  Reset value 0x80000101.  There is a
 * single mailbox data size field (FlexCAN has one per RAM block): 8, 16,
 * 32 or 64 bytes give 32, 21, 12 or 7 mailboxes.  MDSZ, TDCEN and TDCO
 * are written in Inactive mode only; SWRST does not reset this register.
 */

#define CAN_FDCTL_TDCV_SHIFT         (0)        /* Bits 0-5 (0-7 on the
                                                 * H77x/78x): Measured delay
                                                 * plus offset (TDCVAL) */
#define CAN_FDCTL_TDCO_SHIFT         (8)        /* Bits 8-12: Delay
                                                 * compensation offset, in
                                                 * CANCLK periods (TDCOFF) */
#ifdef CONFIG_GD32H7_GD32H73X_75X
#  define CAN_FDCTL_TDCV_MASK        (0x3f << CAN_FDCTL_TDCV_SHIFT)
#  define CAN_FDCTL_TDCO_MAX         31
#  define CAN_FDCTL_TDCO_MASK        (0x1f << CAN_FDCTL_TDCO_SHIFT)
#  define CAN_FDCTL_TDCO(n)          (((n) << CAN_FDCTL_TDCO_SHIFT) & \
                                      CAN_FDCTL_TDCO_MASK)
#else
#  define CAN_FDCTL_TDCV_MASK        (0xff << CAN_FDCTL_TDCV_SHIFT)
#  define CAN_FDCTL_TDCO_MAX         127
#  define CAN_FDCTL_TDCOH_SHIFT      (18)       /* Bits 18-19: Bits 5 and 6
                                                 * of the offset */
#  define CAN_FDCTL_TDCO_MASK        ((0x1f << CAN_FDCTL_TDCO_SHIFT) | \
                                      (3 << CAN_FDCTL_TDCOH_SHIFT))
#  define CAN_FDCTL_TDCO(n)          ((((n) & 0x1f) << CAN_FDCTL_TDCO_SHIFT) | \
                                      ((((n) >> 5) & 3) << \
                                       CAN_FDCTL_TDCOH_SHIFT))
#endif
#define CAN_FDCTL_TDCS               (1 << 14)  /* Delay out of range
                                                 * (TDCFAIL) */
#define CAN_FDCTL_TDCEN              (1 << 15)  /* Delay compensation
                                                 * enable (TDCEN) */
#define CAN_FDCTL_MDSZ_SHIFT         (16)       /* Bits 16-17: Mailbox data
                                                 * size (MBDSR0) */
#define CAN_FDCTL_MDSZ_MASK          (3 << CAN_FDCTL_MDSZ_SHIFT)
#  define CAN_FDCTL_MDSZ_8           (0 << CAN_FDCTL_MDSZ_SHIFT)
#  define CAN_FDCTL_MDSZ_16          (1 << CAN_FDCTL_MDSZ_SHIFT)
#  define CAN_FDCTL_MDSZ_32          (2 << CAN_FDCTL_MDSZ_SHIFT)
#  define CAN_FDCTL_MDSZ_64          (3 << CAN_FDCTL_MDSZ_SHIFT)
#define CAN_FDCTL_BRSEN              (1 << 31)  /* Bit rate switch enable
                                                 * (FDRATE) */

/* FD bit timing register (FDCBT).  DPTS holds its value as is; the other
 * fields hold their value minus one.  Written in Inactive mode only.  The
 * segments are wider on the GD32H77x/78x, at the same positions.
 */

#ifdef CONFIG_GD32H7_GD32H73X_75X
#  define CAN_FDBT_DPBS_MAX          8          /* DPBS1 and DPBS2, 3 bits */
#  define CAN_FDBT_DPTS_MAX          31         /* DPTS, 5 bits */
#  define CAN_FDBT_DSJW_MAX          8          /* DSJW, 3 bits */
#else
#  define CAN_FDBT_DPBS_MAX          32         /* DPBS1 and DPBS2, 5 bits */
#  define CAN_FDBT_DPTS_MAX          63         /* DPTS, 6 bits */
#  define CAN_FDBT_DSJW_MAX          16         /* DSJW, 4 bits */
#endif

#define CAN_FDBT_DPBS2_SHIFT         (0)        /* Bits 0-2 (0-4): Phase
                                                 * buffer segment 2
                                                 * (FPSEG2) */
#define CAN_FDBT_DPBS2_MASK          ((CAN_FDBT_DPBS_MAX - 1) << \
                                      CAN_FDBT_DPBS2_SHIFT)
#  define CAN_FDBT_DPBS2(n)          ((((n) - 1) << CAN_FDBT_DPBS2_SHIFT) & \
                                      CAN_FDBT_DPBS2_MASK)
#define CAN_FDBT_DPBS1_SHIFT         (5)        /* Bits 5-7 (5-9): Phase
                                                 * buffer segment 1
                                                 * (FPSEG1) */
#define CAN_FDBT_DPBS1_MASK          ((CAN_FDBT_DPBS_MAX - 1) << \
                                      CAN_FDBT_DPBS1_SHIFT)
#  define CAN_FDBT_DPBS1(n)          ((((n) - 1) << CAN_FDBT_DPBS1_SHIFT) & \
                                      CAN_FDBT_DPBS1_MASK)
#define CAN_FDBT_DPTS_SHIFT          (10)       /* Bits 10-14 (10-15):
                                                 * Propagation segment
                                                 * (FPROPSEG) */
#define CAN_FDBT_DPTS_MASK           (CAN_FDBT_DPTS_MAX << \
                                      CAN_FDBT_DPTS_SHIFT)
#  define CAN_FDBT_DPTS(n)           (((n) << CAN_FDBT_DPTS_SHIFT) & \
                                      CAN_FDBT_DPTS_MASK)
#define CAN_FDBT_DSJW_SHIFT          (16)       /* Bits 16-18 (16-19): Jump
                                                 * width (FRJW) */
#define CAN_FDBT_DSJW_MASK           ((CAN_FDBT_DSJW_MAX - 1) << \
                                      CAN_FDBT_DSJW_SHIFT)
#  define CAN_FDBT_DSJW(n)           ((((n) - 1) << CAN_FDBT_DSJW_SHIFT) & \
                                      CAN_FDBT_DSJW_MASK)
#define CAN_FDBT_DBAUDPSC_SHIFT      (20)       /* Bits 20-29: Prescaler
                                                 * (FPRESDIV) */
#define CAN_FDBT_DBAUDPSC_MASK       (0x3ff << CAN_FDBT_DBAUDPSC_SHIFT)
#  define CAN_FDBT_DBAUDPSC(n)       ((((n) - 1) << CAN_FDBT_DBAUDPSC_SHIFT) & \
                                      CAN_FDBT_DBAUDPSC_MASK)

/* Mailbox descriptor *******************************************************/

/* Word 0 (MDES0, FlexCAN C/S) */

#define CAN_MDES0_TIMESTAMP_SHIFT    (0)        /* Bits 0-15: Time stamp */
#define CAN_MDES0_TIMESTAMP_MASK     (0xffff << CAN_MDES0_TIMESTAMP_SHIFT)
#define CAN_MDES0_DLC_SHIFT          (16)       /* Bits 16-19: DLC */
#define CAN_MDES0_DLC_MASK           (0xf << CAN_MDES0_DLC_SHIFT)
#  define CAN_MDES0_DLC(n)           (((n) << CAN_MDES0_DLC_SHIFT) & \
                                      CAN_MDES0_DLC_MASK)
#define CAN_MDES0_RTR                (1 << 20)  /* Remote request */
#define CAN_MDES0_IDE                (1 << 21)  /* Extended identifier */
#define CAN_MDES0_SRR                (1 << 22)  /* Substitute remote
                                                 * request, set for an
                                                 * extended Tx frame */
#define CAN_MDES0_CODE_SHIFT         (24)       /* Bits 24-27: CODE */
#define CAN_MDES0_CODE_MASK          (0xf << CAN_MDES0_CODE_SHIFT)
#  define CAN_MDES0_CODE(n)          (((n) << CAN_MDES0_CODE_SHIFT) & \
                                      CAN_MDES0_CODE_MASK)
#define CAN_MDES0_ESI                (1 << 29)  /* Error state indicator */
#define CAN_MDES0_BRS                (1 << 30)  /* Bit rate switch */
#define CAN_MDES0_FDF                (1 << 31)  /* FD format (EDL) */

/* Rx mailbox CODE values */

#define CAN_MB_RX_INACTIVE           0x0
#define CAN_MB_RX_FULL               0x2
#define CAN_MB_RX_EMPTY              0x4
#define CAN_MB_RX_OVERRUN            0x6
#define CAN_MB_RX_RANSWER            0xa
#define CAN_MB_RX_BUSY               0x1        /* CODE bit 0: being
                                                 * updated by a shift-in */

/* Tx mailbox CODE values */

#define CAN_MB_TX_INACTIVE           0x8
#define CAN_MB_TX_ABORT              0x9
#define CAN_MB_TX_DATA               0xc        /* Data or remote frame */
#define CAN_MB_TX_TANSWER            0xe

/* Word 1 (MDES1, FlexCAN ID) */

#define CAN_MDES1_ID_EXD_SHIFT       (0)        /* Bits 0-28: Extended ID */
#define CAN_MDES1_ID_EXD_MASK        (0x1fffffff << CAN_MDES1_ID_EXD_SHIFT)
#define CAN_MDES1_ID_STD_SHIFT       (18)       /* Bits 18-28: Standard ID */
#define CAN_MDES1_ID_STD_MASK        (0x7ff << CAN_MDES1_ID_STD_SHIFT)
#define CAN_MDES1_PRIO_SHIFT         (29)       /* Bits 29-31: Local
                                                 * priority */
#define CAN_MDES1_PRIO_MASK          (7 << CAN_MDES1_PRIO_SHIFT)

/* Data words (MDES2..): byte 0 of each word is in bits 24-31 */

#define CAN_MDES_DATA_OFFSET         8          /* First data word */

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_CAN_H */
