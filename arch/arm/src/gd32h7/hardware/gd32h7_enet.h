/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_enet.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_ENET_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_ENET_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The ENET0 and ENET1 MACs have the same registers.  The names of the
 * registers and of the bits follow the GD32H7 firmware library
 * (gd32h7xx_enet.h, gd32h77x_78x_enet.h).  Only the registers used by the
 * driver are listed.
 */

/* Register offsets *********************************************************/

/* MAC registers */

#define GD32H7_ENET_MAC_CFG_OFFSET      0x0000  /* Configuration */
#define GD32H7_ENET_MAC_FRMF_OFFSET     0x0004  /* Frame filter */
#define GD32H7_ENET_MAC_HLH_OFFSET      0x0008  /* Hash list high */
#define GD32H7_ENET_MAC_HLL_OFFSET      0x000c  /* Hash list low */
#define GD32H7_ENET_MAC_PHY_CTL_OFFSET  0x0010  /* PHY control */
#define GD32H7_ENET_MAC_PHY_DATA_OFFSET 0x0014  /* PHY data */
#define GD32H7_ENET_MAC_FCTL_OFFSET     0x0018  /* Flow control */
#define GD32H7_ENET_MAC_VLT_OFFSET      0x001c  /* VLAN tag */
#define GD32H7_ENET_MAC_INTF_OFFSET     0x0038  /* Interrupt flag */
#define GD32H7_ENET_MAC_INTMSK_OFFSET   0x003c  /* Interrupt mask */
#define GD32H7_ENET_MAC_ADDR0H_OFFSET   0x0040  /* Address 0 high */
#define GD32H7_ENET_MAC_ADDR0L_OFFSET   0x0044  /* Address 0 low */

/* MSC (counters) registers */

#define GD32H7_ENET_MSC_CTL_OFFSET      0x0100  /* MSC control */
#define GD32H7_ENET_MSC_RINTMSK_OFFSET  0x010c  /* RX interrupt mask */
#define GD32H7_ENET_MSC_TINTMSK_OFFSET  0x0110  /* TX interrupt mask */

/* PTP registers */

#define GD32H7_ENET_PTP_TSCTL_OFFSET    0x0700  /* Time stamp control */

/* DMA registers */

#define GD32H7_ENET_DMA_BCTL_OFFSET     0x1000  /* Bus control */
#define GD32H7_ENET_DMA_TPEN_OFFSET     0x1004  /* TX poll enable */
#define GD32H7_ENET_DMA_RPEN_OFFSET     0x1008  /* RX poll enable */
#define GD32H7_ENET_DMA_RDTADDR_OFFSET  0x100c  /* RX descriptor table */
#define GD32H7_ENET_DMA_TDTADDR_OFFSET  0x1010  /* TX descriptor table */
#define GD32H7_ENET_DMA_STAT_OFFSET     0x1014  /* Status */
#define GD32H7_ENET_DMA_CTL_OFFSET      0x1018  /* Control */
#define GD32H7_ENET_DMA_INTEN_OFFSET    0x101c  /* Interrupt enable */
#define GD32H7_ENET_DMA_MFBOCNT_OFFSET  0x1020  /* Missed frames */
#define GD32H7_ENET_DMA_CTDADDR_OFFSET  0x1048  /* Current TX descriptor */
#define GD32H7_ENET_DMA_CRDADDR_OFFSET  0x104c  /* Current RX descriptor */

/* Register bit definitions *************************************************/

/* MAC configuration register (MAC_CFG) */

#define ENET_MAC_CFG_REN               (1 << 2)  /* Receiver enable */
#define ENET_MAC_CFG_TEN               (1 << 3)  /* Transmitter enable */
#define ENET_MAC_CFG_DFC               (1 << 4)  /* Deferral check */
#define ENET_MAC_CFG_BOL_SHIFT         (5)       /* Bits 5-6: Back-off
                                                  * limit */
#define ENET_MAC_CFG_BOL_MASK          (3 << ENET_MAC_CFG_BOL_SHIFT)
#  define ENET_MAC_CFG_BOL_10          (0 << ENET_MAC_CFG_BOL_SHIFT)
#  define ENET_MAC_CFG_BOL_8           (1 << ENET_MAC_CFG_BOL_SHIFT)
#  define ENET_MAC_CFG_BOL_4           (2 << ENET_MAC_CFG_BOL_SHIFT)
#  define ENET_MAC_CFG_BOL_1           (3 << ENET_MAC_CFG_BOL_SHIFT)
#define ENET_MAC_CFG_APCD              (1 << 7)  /* Automatic pad/CRC
                                                  * drop */
#define ENET_MAC_CFG_RTD               (1 << 9)  /* Retry disable */
#define ENET_MAC_CFG_IPFCO             (1 << 10) /* IP checksum offload */
#define ENET_MAC_CFG_DPM               (1 << 11) /* Duplex mode */
#define ENET_MAC_CFG_LBM               (1 << 12) /* Loopback mode */
#define ENET_MAC_CFG_ROD               (1 << 13) /* Receive own disable */
#define ENET_MAC_CFG_SPD               (1 << 14) /* Fast Ethernet speed */
#define ENET_MAC_CFG_CSD               (1 << 16) /* Carrier sense
                                                  * disable */
#define ENET_MAC_CFG_IGBS_SHIFT        (17)      /* Bits 17-19: Interframe
                                                  * gap */
#define ENET_MAC_CFG_IGBS_MASK         (7 << ENET_MAC_CFG_IGBS_SHIFT)
#  define ENET_MAC_CFG_IGBS(n)         ((((96 - (n)) / 8) & 7) << \
                                        ENET_MAC_CFG_IGBS_SHIFT)
#define ENET_MAC_CFG_JBD               (1 << 22) /* Jabber disable */
#define ENET_MAC_CFG_WDD               (1 << 23) /* Watchdog disable */
#define ENET_MAC_CFG_TFCD              (1 << 25) /* Type frame CRC drop */

/* MAC frame filter register (MAC_FRMF) */

#define ENET_MAC_FRMF_PM               (1 << 0)  /* Promiscuous mode */
#define ENET_MAC_FRMF_HUF              (1 << 1)  /* Hash unicast filter */
#define ENET_MAC_FRMF_HMF              (1 << 2)  /* Hash multicast
                                                  * filter */
#define ENET_MAC_FRMF_DAIFLT           (1 << 3)  /* Destination address
                                                  * inverse filtering */
#define ENET_MAC_FRMF_MFD              (1 << 4)  /* Multicast filter
                                                  * disable */
#define ENET_MAC_FRMF_BFRMD            (1 << 5)  /* Broadcast frame
                                                  * disable */
#define ENET_MAC_FRMF_PCFRM_SHIFT      (6)       /* Bits 6-7: Pass control
                                                  * frames */
#define ENET_MAC_FRMF_PCFRM_MASK       (3 << ENET_MAC_FRMF_PCFRM_SHIFT)
#  define ENET_MAC_FRMF_PCFRM_NONE     (0 << ENET_MAC_FRMF_PCFRM_SHIFT)
#  define ENET_MAC_FRMF_PCFRM_PAUSE    (1 << ENET_MAC_FRMF_PCFRM_SHIFT)
#  define ENET_MAC_FRMF_PCFRM_ALL      (2 << ENET_MAC_FRMF_PCFRM_SHIFT)
#  define ENET_MAC_FRMF_PCFRM_FILTERED (3 << ENET_MAC_FRMF_PCFRM_SHIFT)
#define ENET_MAC_FRMF_SAIFLT           (1 << 8)  /* Source address inverse
                                                  * filtering */
#define ENET_MAC_FRMF_SAFLT            (1 << 9)  /* Source address
                                                  * filter */
#define ENET_MAC_FRMF_HPFLT            (1 << 10) /* Hash or perfect
                                                  * filter */
#define ENET_MAC_FRMF_FAR              (1 << 31) /* Frames all receive */

/* MAC PHY control register (MAC_PHY_CTL) */

#define ENET_MAC_PHY_CTL_PB            (1 << 0)  /* PHY busy */
#define ENET_MAC_PHY_CTL_PW            (1 << 1)  /* PHY write */
#define ENET_MAC_PHY_CTL_CLR_SHIFT     (2)       /* Bits 2-4: MDC clock
                                                  * range */
#define ENET_MAC_PHY_CTL_CLR_MASK      (7 << ENET_MAC_PHY_CTL_CLR_SHIFT)
#  define ENET_MAC_PHY_CTL_CLR_DIV42   (0 << ENET_MAC_PHY_CTL_CLR_SHIFT)
#  define ENET_MAC_PHY_CTL_CLR_DIV62   (1 << ENET_MAC_PHY_CTL_CLR_SHIFT)
#  define ENET_MAC_PHY_CTL_CLR_DIV16   (2 << ENET_MAC_PHY_CTL_CLR_SHIFT)
#  define ENET_MAC_PHY_CTL_CLR_DIV26   (3 << ENET_MAC_PHY_CTL_CLR_SHIFT)
#  define ENET_MAC_PHY_CTL_CLR_DIV102  (4 << ENET_MAC_PHY_CTL_CLR_SHIFT)
#  define ENET_MAC_PHY_CTL_CLR_DIV124  (5 << ENET_MAC_PHY_CTL_CLR_SHIFT)
#  define ENET_MAC_PHY_CTL_CLR_DIV142  (6 << ENET_MAC_PHY_CTL_CLR_SHIFT)
#  define ENET_MAC_PHY_CTL_CLR_DIV162  (7 << ENET_MAC_PHY_CTL_CLR_SHIFT)
#define ENET_MAC_PHY_CTL_PR_SHIFT      (6)       /* Bits 6-10: PHY
                                                  * register */
#define ENET_MAC_PHY_CTL_PR_MASK       (31 << ENET_MAC_PHY_CTL_PR_SHIFT)
#define ENET_MAC_PHY_CTL_PA_SHIFT      (11)      /* Bits 11-15: PHY
                                                  * address */
#define ENET_MAC_PHY_CTL_PA_MASK       (31 << ENET_MAC_PHY_CTL_PA_SHIFT)

/* MAC PHY data register (MAC_PHY_DATA) */

#define ENET_MAC_PHY_DATA_MASK         (0xffff)

/* MAC flow control register (MAC_FCTL) */

#define ENET_MAC_FCTL_FLCBBKPA         (1 << 0)  /* Flow control busy /
                                                  * back pressure */
#define ENET_MAC_FCTL_TFCEN            (1 << 1)  /* TX flow control */
#define ENET_MAC_FCTL_RFCEN            (1 << 2)  /* RX flow control */
#define ENET_MAC_FCTL_UPFDT            (1 << 3)  /* Unicast pause frame
                                                  * detect */
#define ENET_MAC_FCTL_PLTS_SHIFT       (4)       /* Bits 4-5: Pause low
                                                  * threshold */
#define ENET_MAC_FCTL_PLTS_MASK        (3 << ENET_MAC_FCTL_PLTS_SHIFT)
#  define ENET_MAC_FCTL_PLTS_MINUS4    (0 << ENET_MAC_FCTL_PLTS_SHIFT)
#  define ENET_MAC_FCTL_PLTS_MINUS28   (1 << ENET_MAC_FCTL_PLTS_SHIFT)
#  define ENET_MAC_FCTL_PLTS_MINUS144  (2 << ENET_MAC_FCTL_PLTS_SHIFT)
#  define ENET_MAC_FCTL_PLTS_MINUS256  (3 << ENET_MAC_FCTL_PLTS_SHIFT)
#define ENET_MAC_FCTL_DZQP             (1 << 7)  /* Disable zero-quanta
                                                  * pause */
#define ENET_MAC_FCTL_PTM_SHIFT        (16)      /* Bits 16-31: Pause
                                                  * time */
#define ENET_MAC_FCTL_PTM_MASK         (0xffff << ENET_MAC_FCTL_PTM_SHIFT)

/* MAC interrupt mask register (MAC_INTMSK) */

#define ENET_MAC_INTMSK_WUMIM          (1 << 3)  /* WUM interrupt mask */
#define ENET_MAC_INTMSK_TMSTIM         (1 << 9)  /* Time stamp trigger
                                                  * interrupt mask */
#define ENET_MAC_INTMSK_ALL            (ENET_MAC_INTMSK_WUMIM | \
                                        ENET_MAC_INTMSK_TMSTIM)

/* MAC address 0 high register (MAC_ADDR0H) */

#define ENET_MAC_ADDR0H_MO             (1 << 31) /* Always 1 */

/* MSC control register (MSC_CTL) */

#define ENET_MSC_CTL_CTR               (1 << 0)  /* Counter reset */

/* MSC interrupt mask registers (MSC_RINTMSK, MSC_TINTMSK) */

#define ENET_MSC_RINTMSK_ALL           ((1 << 5) | (1 << 6) | (1 << 17))
#define ENET_MSC_TINTMSK_ALL           ((1 << 14) | (1 << 15) | (1 << 21))

/* DMA bus control register (DMA_BCTL) */

#define ENET_DMA_BCTL_SWR              (1 << 0)  /* Software reset */
#define ENET_DMA_BCTL_DAB              (1 << 1)  /* DMA arbitration */
#define ENET_DMA_BCTL_DPSL_SHIFT       (2)       /* Bits 2-6: Descriptor
                                                  * skip length */
#define ENET_DMA_BCTL_DPSL_MASK        (31 << ENET_DMA_BCTL_DPSL_SHIFT)
#  define ENET_DMA_BCTL_DPSL(n)        ((uint32_t)(n) << \
                                        ENET_DMA_BCTL_DPSL_SHIFT)
#define ENET_DMA_BCTL_DFM              (1 << 7)  /* Enhanced descriptor
                                                  * format */
#define ENET_DMA_BCTL_PGBL_SHIFT       (8)       /* Bits 8-13: Burst
                                                  * length */
#define ENET_DMA_BCTL_PGBL_MASK        (0x3f << ENET_DMA_BCTL_PGBL_SHIFT)
#  define ENET_DMA_BCTL_PGBL(n)        ((uint32_t)(n) << \
                                        ENET_DMA_BCTL_PGBL_SHIFT)
#define ENET_DMA_BCTL_RTPR_SHIFT       (14)      /* Bits 14-15: RX:TX
                                                  * priority ratio */
#define ENET_DMA_BCTL_RTPR_MASK        (3 << ENET_DMA_BCTL_RTPR_SHIFT)
#  define ENET_DMA_BCTL_RTPR_1TO1      (0 << ENET_DMA_BCTL_RTPR_SHIFT)
#  define ENET_DMA_BCTL_RTPR_2TO1      (1 << ENET_DMA_BCTL_RTPR_SHIFT)
#  define ENET_DMA_BCTL_RTPR_3TO1      (2 << ENET_DMA_BCTL_RTPR_SHIFT)
#  define ENET_DMA_BCTL_RTPR_4TO1      (3 << ENET_DMA_BCTL_RTPR_SHIFT)
#define ENET_DMA_BCTL_FB               (1 << 16) /* Fixed burst */
#define ENET_DMA_BCTL_RXDP_SHIFT       (17)      /* Bits 17-22: RX DMA
                                                  * burst length */
#define ENET_DMA_BCTL_RXDP_MASK        (0x3f << ENET_DMA_BCTL_RXDP_SHIFT)
#  define ENET_DMA_BCTL_RXDP(n)        ((uint32_t)(n) << \
                                        ENET_DMA_BCTL_RXDP_SHIFT)
#define ENET_DMA_BCTL_UIP              (1 << 23) /* Use independent
                                                  * burst lengths */
#define ENET_DMA_BCTL_FPBL             (1 << 24) /* Four times burst
                                                  * length */
#define ENET_DMA_BCTL_AA               (1 << 25) /* Address-aligned */
#define ENET_DMA_BCTL_MB               (1 << 26) /* Mixed burst */

/* DMA status register (DMA_STAT).  The interrupt enable bits of DMA_INTEN
 * are at the same positions as the status bits 0 to 16 of DMA_STAT.
 */

#define ENET_DMA_STAT_TS               (1 << 0)  /* Transmit */
#define ENET_DMA_STAT_TPS              (1 << 1)  /* TX process stopped */
#define ENET_DMA_STAT_TBU              (1 << 2)  /* TX buffer
                                                  * unavailable */
#define ENET_DMA_STAT_TJT              (1 << 3)  /* TX jabber timeout */
#define ENET_DMA_STAT_RO               (1 << 4)  /* RX overflow */
#define ENET_DMA_STAT_TU               (1 << 5)  /* TX underflow */
#define ENET_DMA_STAT_RS               (1 << 6)  /* Receive */
#define ENET_DMA_STAT_RBU              (1 << 7)  /* RX buffer
                                                  * unavailable */
#define ENET_DMA_STAT_RPS              (1 << 8)  /* RX process stopped */
#define ENET_DMA_STAT_RWT              (1 << 9)  /* RX watchdog timeout */
#define ENET_DMA_STAT_ET               (1 << 10) /* Early transmit */
#define ENET_DMA_STAT_FBE              (1 << 13) /* Fatal bus error */
#define ENET_DMA_STAT_ER               (1 << 14) /* Early receive */
#define ENET_DMA_STAT_AI               (1 << 15) /* Abnormal summary */
#define ENET_DMA_STAT_NI               (1 << 16) /* Normal summary */
#define ENET_DMA_STAT_EB_SHIFT         (23)      /* Bits 23-25: Error
                                                  * bits */
#define ENET_DMA_STAT_EB_MASK          (7 << ENET_DMA_STAT_EB_SHIFT)

/* DMA control register (DMA_CTL) */

#define ENET_DMA_CTL_SRE               (1 << 1)  /* Start/stop receive */
#define ENET_DMA_CTL_OSF               (1 << 2)  /* Operate on second
                                                  * frame */
#define ENET_DMA_CTL_RTHC_SHIFT        (3)       /* Bits 3-4: RX threshold
                                                  * control */
#define ENET_DMA_CTL_RTHC_MASK         (3 << ENET_DMA_CTL_RTHC_SHIFT)
#  define ENET_DMA_CTL_RTHC_64         (0 << ENET_DMA_CTL_RTHC_SHIFT)
#  define ENET_DMA_CTL_RTHC_32         (1 << ENET_DMA_CTL_RTHC_SHIFT)
#  define ENET_DMA_CTL_RTHC_96         (2 << ENET_DMA_CTL_RTHC_SHIFT)
#  define ENET_DMA_CTL_RTHC_128        (3 << ENET_DMA_CTL_RTHC_SHIFT)
#define ENET_DMA_CTL_FUF               (1 << 6)  /* Forward undersized
                                                  * good frames */
#define ENET_DMA_CTL_FERF              (1 << 7)  /* Forward error
                                                  * frames */
#define ENET_DMA_CTL_STE               (1 << 13) /* Start/stop transmit */
#define ENET_DMA_CTL_TTHC_SHIFT        (14)      /* Bits 14-16: TX
                                                  * threshold control */
#define ENET_DMA_CTL_TTHC_MASK         (7 << ENET_DMA_CTL_TTHC_SHIFT)
#  define ENET_DMA_CTL_TTHC_64         (0 << ENET_DMA_CTL_TTHC_SHIFT)
#  define ENET_DMA_CTL_TTHC_128        (1 << ENET_DMA_CTL_TTHC_SHIFT)
#  define ENET_DMA_CTL_TTHC_192        (2 << ENET_DMA_CTL_TTHC_SHIFT)
#  define ENET_DMA_CTL_TTHC_256        (3 << ENET_DMA_CTL_TTHC_SHIFT)
#  define ENET_DMA_CTL_TTHC_40         (4 << ENET_DMA_CTL_TTHC_SHIFT)
#  define ENET_DMA_CTL_TTHC_32         (5 << ENET_DMA_CTL_TTHC_SHIFT)
#  define ENET_DMA_CTL_TTHC_24         (6 << ENET_DMA_CTL_TTHC_SHIFT)
#  define ENET_DMA_CTL_TTHC_16         (7 << ENET_DMA_CTL_TTHC_SHIFT)
#define ENET_DMA_CTL_FTF               (1 << 20) /* Flush TX FIFO */
#define ENET_DMA_CTL_TSFD              (1 << 21) /* TX store and
                                                  * forward */
#define ENET_DMA_CTL_DAFRF             (1 << 24) /* Disable flushing of
                                                  * received frames */
#define ENET_DMA_CTL_RSFD              (1 << 25) /* RX store and
                                                  * forward */
#define ENET_DMA_CTL_DTCERFD           (1 << 26) /* Do not drop TCP/IP
                                                  * checksum errors */

/* DMA interrupt enable register (DMA_INTEN) */

#define ENET_DMA_INTEN_TIE             (1 << 0)  /* Transmit */
#define ENET_DMA_INTEN_TPSIE           (1 << 1)  /* TX process stopped */
#define ENET_DMA_INTEN_TBUIE           (1 << 2)  /* TX buffer
                                                  * unavailable */
#define ENET_DMA_INTEN_TJTIE           (1 << 3)  /* TX jabber timeout */
#define ENET_DMA_INTEN_ROIE            (1 << 4)  /* RX overflow */
#define ENET_DMA_INTEN_TUIE            (1 << 5)  /* TX underflow */
#define ENET_DMA_INTEN_RIE             (1 << 6)  /* Receive */
#define ENET_DMA_INTEN_RBUIE           (1 << 7)  /* RX buffer
                                                  * unavailable */
#define ENET_DMA_INTEN_RPSIE           (1 << 8)  /* RX process stopped */
#define ENET_DMA_INTEN_RWTIE           (1 << 9)  /* RX watchdog timeout */
#define ENET_DMA_INTEN_ETIE            (1 << 10) /* Early transmit */
#define ENET_DMA_INTEN_FBEIE           (1 << 13) /* Fatal bus error */
#define ENET_DMA_INTEN_ERIE            (1 << 14) /* Early receive */
#define ENET_DMA_INTEN_AIE             (1 << 15) /* Abnormal summary */
#define ENET_DMA_INTEN_NIE             (1 << 16) /* Normal summary */

/* DMA descriptors **********************************************************/

/* TX descriptor word 0 (TDES0) */

#define ENET_TDES0_DB                  (1 << 0)  /* Deferred */
#define ENET_TDES0_UFE                 (1 << 1)  /* Underflow error */
#define ENET_TDES0_EXD                 (1 << 2)  /* Excessive deferral */
#define ENET_TDES0_COCNT_SHIFT         (3)       /* Bits 3-6: Collision
                                                  * count */
#define ENET_TDES0_COCNT_MASK          (15 << ENET_TDES0_COCNT_SHIFT)
#define ENET_TDES0_VFRM                (1 << 7)  /* VLAN frame */
#define ENET_TDES0_ECO                 (1 << 8)  /* Excessive collision */
#define ENET_TDES0_LCO                 (1 << 9)  /* Late collision */
#define ENET_TDES0_NCA                 (1 << 10) /* No carrier */
#define ENET_TDES0_LCA                 (1 << 11) /* Loss of carrier */
#define ENET_TDES0_IPPE                (1 << 12) /* IP payload error */
#define ENET_TDES0_FRMF                (1 << 13) /* Frame flushed */
#define ENET_TDES0_JT                  (1 << 14) /* Jabber timeout */
#define ENET_TDES0_ES                  (1 << 15) /* Error summary */
#define ENET_TDES0_IPHE                (1 << 16) /* IP header error */
#define ENET_TDES0_TTMSS               (1 << 17) /* Time stamp status */
#define ENET_TDES0_TCHM                (1 << 20) /* Second address
                                                  * chained */
#define ENET_TDES0_TERM                (1 << 21) /* End of ring */
#define ENET_TDES0_CM_SHIFT            (22)      /* Bits 22-23: Checksum
                                                  * mode */
#define ENET_TDES0_CM_MASK             (3 << ENET_TDES0_CM_SHIFT)
#define ENET_TDES0_TTSEN               (1 << 25) /* Time stamp enable */
#define ENET_TDES0_DPAD                (1 << 26) /* Disable pad */
#define ENET_TDES0_DCRC                (1 << 27) /* Disable CRC */
#define ENET_TDES0_FSG                 (1 << 28) /* First segment */
#define ENET_TDES0_LSG                 (1 << 29) /* Last segment */
#define ENET_TDES0_INTC                (1 << 30) /* Interrupt on
                                                  * completion */
#define ENET_TDES0_DAV                 (1 << 31) /* Owned by the DMA */

/* TX descriptor word 1 (TDES1) */

#define ENET_TDES1_TB1S_SHIFT          (0)       /* Bits 0-12: Buffer 1
                                                  * size */
#define ENET_TDES1_TB1S_MASK           (0x1fff << ENET_TDES1_TB1S_SHIFT)
#define ENET_TDES1_TB2S_SHIFT          (16)      /* Bits 16-28: Buffer 2
                                                  * size */
#define ENET_TDES1_TB2S_MASK           (0x1fff << ENET_TDES1_TB2S_SHIFT)

/* RX descriptor word 0 (RDES0) */

#define ENET_RDES0_PCERR               (1 << 0)  /* Payload checksum
                                                  * error */
#define ENET_RDES0_CERR                (1 << 1)  /* CRC error */
#define ENET_RDES0_DBERR               (1 << 2)  /* Dribble bit error */
#define ENET_RDES0_RERR                (1 << 3)  /* Receive error */
#define ENET_RDES0_RWDT                (1 << 4)  /* Watchdog timeout */
#define ENET_RDES0_FRMT                (1 << 5)  /* Frame type */
#define ENET_RDES0_LCO                 (1 << 6)  /* Late collision */
#define ENET_RDES0_IPHERR              (1 << 7)  /* IP header error */
#define ENET_RDES0_LDES                (1 << 8)  /* Last descriptor */
#define ENET_RDES0_FDES                (1 << 9)  /* First descriptor */
#define ENET_RDES0_VTAG                (1 << 10) /* VLAN tag */
#define ENET_RDES0_OERR                (1 << 11) /* Overflow error */
#define ENET_RDES0_LERR                (1 << 12) /* Length error */
#define ENET_RDES0_SAFF                (1 << 13) /* SA filter fail */
#define ENET_RDES0_DERR                (1 << 14) /* Descriptor error */
#define ENET_RDES0_ERRS                (1 << 15) /* Error summary */
#define ENET_RDES0_FRML_SHIFT          (16)      /* Bits 16-29: Frame
                                                  * length */
#define ENET_RDES0_FRML_MASK           (0x3fff << ENET_RDES0_FRML_SHIFT)
#define ENET_RDES0_DAFF                (1 << 30) /* DA filter fail */
#define ENET_RDES0_DAV                 (1 << 31) /* Owned by the DMA */

/* RX descriptor word 1 (RDES1) */

#define ENET_RDES1_RB1S_SHIFT          (0)       /* Bits 0-12: Buffer 1
                                                  * size */
#define ENET_RDES1_RB1S_MASK           (0x1fff << ENET_RDES1_RB1S_SHIFT)
#define ENET_RDES1_RCHM                (1 << 14) /* Second address
                                                  * chained */
#define ENET_RDES1_RERM                (1 << 15) /* End of ring */
#define ENET_RDES1_RB2S_SHIFT          (16)      /* Bits 16-28: Buffer 2
                                                  * size */
#define ENET_RDES1_RB2S_MASK           (0x1fff << ENET_RDES1_RB2S_SHIFT)
#define ENET_RDES1_DINTC               (1 << 31) /* Disable interrupt on
                                                  * completion */

/****************************************************************************
 * Public Types
 ****************************************************************************/

#ifndef __ASSEMBLY__

/* Normal TX DMA descriptor */

struct enet_txdesc_s
{
  volatile uint32_t tdes0;   /* Status and control */
  volatile uint32_t tdes1;   /* Buffer 1 and 2 sizes */
  volatile uint32_t tdes2;   /* Buffer 1 address */
  volatile uint32_t tdes3;   /* Next descriptor address */
};

/* Normal RX DMA descriptor */

struct enet_rxdesc_s
{
  volatile uint32_t rdes0;   /* Status */
  volatile uint32_t rdes1;   /* Control and buffer 1 and 2 sizes */
  volatile uint32_t rdes2;   /* Buffer 1 address */
  volatile uint32_t rdes3;   /* Next descriptor address */
};

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_ENET_H */
