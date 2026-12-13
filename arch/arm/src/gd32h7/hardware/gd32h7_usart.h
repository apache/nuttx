/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_usart.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_USART_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_USART_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "hardware/gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* USART0/1/2/5 and UART3/4/6/7 share this layout (gd32h73x_75x_usart.h
 * and gd32h77x_78x_usart.h of the GigaDevice firmware libraries are the
 * same).  Some bits have two names, one for FIFO mode and one without.
 */

/* Register offsets */

#define GD32H7_USART_CTL0_OFFSET        0x0000
#define GD32H7_USART_CTL1_OFFSET        0x0004
#define GD32H7_USART_CTL2_OFFSET        0x0008
#define GD32H7_USART_BAUD_OFFSET        0x000c
#define GD32H7_USART_GP_OFFSET          0x0010
#define GD32H7_USART_RT_OFFSET          0x0014
#define GD32H7_USART_CMD_OFFSET         0x0018
#define GD32H7_USART_STAT_OFFSET        0x001c
#define GD32H7_USART_INTC_OFFSET        0x0020
#define GD32H7_USART_RDATA_OFFSET       0x0024
#define GD32H7_USART_TDATA_OFFSET       0x0028
#define GD32H7_USART_CHC_OFFSET         0x00c0
#define GD32H7_USART_FCS_OFFSET         0x00d0

/* CTL0 register */

#define USART_CTL0_UEN                  (1 << 0)    /* Enable USART */
#define USART_CTL0_UESM                 (1 << 1)
#define USART_CTL0_REN                  (1 << 2)    /* Enable receiver */
#define USART_CTL0_TEN                  (1 << 3)    /* Enable transmitter */
#define USART_CTL0_IDLEIE               (1 << 4)
#define USART_CTL0_RBNEIE               (1 << 5)
#define USART_CTL0_RFNEIE               (1 << 5)
#define USART_CTL0_TCIE                 (1 << 6)
#define USART_CTL0_TBEIE                (1 << 7)
#define USART_CTL0_TFNFIE               (1 << 7)
#define USART_CTL0_PERRIE               (1 << 8)
#define USART_CTL0_PM                   (1 << 9)    /* Parity mode */
#define USART_CTL0_PCEN                 (1 << 10)
#define USART_CTL0_WM                   (1 << 11)
#define USART_CTL0_WL0                  (1 << 12)   /* Word length 0 */
#define USART_CTL0_MEN                  (1 << 13)   /* Enable mute mode */
#define USART_CTL0_AMIE0                (1 << 14)
#define USART_CTL0_OVSMOD               (1 << 15)   /* Oversample mode */
#define USART_CTL0_DED_SHIFT            (16)
#define USART_CTL0_DED_MASK             (0x1f << USART_CTL0_DED_SHIFT)
#define USART_CTL0_DEA_SHIFT            (21)
#define USART_CTL0_DEA_MASK             (0x1f << USART_CTL0_DEA_SHIFT)
#define USART_CTL0_RTIE                 (1 << 26)
#define USART_CTL0_EBIE                 (1 << 27)
#define USART_CTL0_WL1                  (1 << 28)   /* Word length 1 */
#define USART_CTL0_AMIE1                (1 << 31)

/* CTL1 register */

#define USART_CTL1_AMEN0                (1 << 0)
#define USART_CTL1_ADDM0                (1 << 4)
#define USART_CTL1_LBLEN                (1 << 5)
#define USART_CTL1_LBDIE                (1 << 6)
#define USART_CTL1_CLEN                 (1 << 8)    /* Last bit clock pulse */
#define USART_CTL1_CPH                  (1 << 9)    /* Clock phase */
#define USART_CTL1_CPL                  (1 << 10)   /* Clock polarity */
#define USART_CTL1_CKEN                 (1 << 11)   /* Enable ck pin */
#define USART_CTL1_STB_SHIFT            (12)        /* Stop bits length */
#define USART_CTL1_STB_MASK             (0x3 << USART_CTL1_STB_SHIFT)
#  define USART_CTL1_STB_1BIT           (0 << USART_CTL1_STB_SHIFT)
#  define USART_CTL1_STB_0_5BIT         (1 << USART_CTL1_STB_SHIFT)
#  define USART_CTL1_STB_2BIT           (2 << USART_CTL1_STB_SHIFT)
#  define USART_CTL1_STB_1_5BIT         (3 << USART_CTL1_STB_SHIFT)
#define USART_CTL1_LMEN                 (1 << 14)   /* Enable LIN mode */
#define USART_CTL1_STRP                 (1 << 15)   /* Swap TX/RX pins */
#define USART_CTL1_RINV                 (1 << 16)
#define USART_CTL1_TINV                 (1 << 17)
#define USART_CTL1_DINV                 (1 << 18)
#define USART_CTL1_MSBF                 (1 << 19)
#define USART_CTL1_RTEN                 (1 << 23)
#define USART_CTL1_ADDR0_SHIFT          (24)
#define USART_CTL1_ADDR0_MASK           (0xff << USART_CTL1_ADDR0_SHIFT)

/* CTL2 register */

#define USART_CTL2_ERRIE                (1 << 0)
#define USART_CTL2_IREN                 (1 << 1)    /* Enable IrDA mode */
#define USART_CTL2_IRLP                 (1 << 2)    /* IrDA low-power */
#define USART_CTL2_HDEN                 (1 << 3)    /* Enable half-duplex */
#define USART_CTL2_NKEN                 (1 << 4)
#define USART_CTL2_SCEN                 (1 << 5)
#define USART_CTL2_DENR                 (1 << 6)
#define USART_CTL2_DENT                 (1 << 7)
#define USART_CTL2_RTSEN                (1 << 8)    /* Enable RTS */
#define USART_CTL2_CTSEN                (1 << 9)    /* Enable CTS */
#define USART_CTL2_CTSIE                (1 << 10)   /* Enable CTS interrupt */
#define USART_CTL2_OSB                  (1 << 11)   /* One sample bit mode */
#define USART_CTL2_OVRD                 (1 << 12)   /* Disable overrun */
#define USART_CTL2_DDRE                 (1 << 13)
#define USART_CTL2_DEM                  (1 << 14)   /* Enable driver mode */
#define USART_CTL2_DEP                  (1 << 15)
#define USART_CTL2_AMEN1                (1 << 16)
#define USART_CTL2_SCRTNUM_SHIFT        (17)
#define USART_CTL2_SCRTNUM_MASK         (0x7 << USART_CTL2_SCRTNUM_SHIFT)
#define USART_CTL2_WUM_SHIFT            (20)
#define USART_CTL2_WUM_MASK             (0x3 << USART_CTL2_WUM_SHIFT)
#define USART_CTL2_WUIE                 (1 << 22)
#define USART_CTL2_ADDM1                (1 << 23)
#define USART_CTL2_ADDR1_SHIFT          (24)
#define USART_CTL2_ADDR1_MASK           (0xff << USART_CTL2_ADDR1_SHIFT)

/* BAUD register */

#define USART_BAUD_FRADIV_SHIFT         (0)
#define USART_BAUD_FRADIV_MASK          (0xf << USART_BAUD_FRADIV_SHIFT)
#define USART_BAUD_INTDIV_SHIFT         (4)
#define USART_BAUD_INTDIV_MASK          (0xfff << USART_BAUD_INTDIV_SHIFT)

/* GP register */

#define USART_GP_PSC_SHIFT              (0)
#define USART_GP_PSC_MASK               (0xff << USART_GP_PSC_SHIFT)
#define USART_GP_GUAT_SHIFT             (8)
#define USART_GP_GUAT_MASK              (0xff << USART_GP_GUAT_SHIFT)

/* RT register */

#define USART_RT_RT_SHIFT               (0)
#define USART_RT_RT_MASK                (0xffffff << USART_RT_RT_SHIFT)
#define USART_RT_BL_SHIFT               (24)        /* Block length */
#define USART_RT_BL_MASK                (0xff << USART_RT_BL_SHIFT)

/* CMD register */

#define USART_CMD_SBKCMD                (1 << 1)    /* Send break command */
#define USART_CMD_MMCMD                 (1 << 2)    /* Mute mode command */
#define USART_CMD_RXFCMD                (1 << 3)
#define USART_CMD_TXFCMD                (1 << 4)

/* STAT register */

#define USART_STAT_PERR                 (1 << 0)    /* Parity error flag */
#define USART_STAT_FERR                 (1 << 1)    /* Frame error flag */
#define USART_STAT_NERR                 (1 << 2)    /* Noise error flag */
#define USART_STAT_ORERR                (1 << 3)    /* Overrun error */
#define USART_STAT_IDLEF                (1 << 4)
#define USART_STAT_RBNE                 (1 << 5)
#define USART_STAT_RFNE                 (1 << 5)
#define USART_STAT_TC                   (1 << 6)
#define USART_STAT_TBE                  (1 << 7)
#define USART_STAT_TFNF                 (1 << 7)
#define USART_STAT_LBDF                 (1 << 8)
#define USART_STAT_CTSF                 (1 << 9)    /* CTS change flag */
#define USART_STAT_CTS                  (1 << 10)   /* CTS level */
#define USART_STAT_RTF                  (1 << 11)
#define USART_STAT_EBF                  (1 << 12)   /* End of block flag */
#define USART_STAT_AMF1                 (1 << 13)
#define USART_STAT_BSY                  (1 << 16)   /* Busy flag */
#define USART_STAT_AMF0                 (1 << 17)
#define USART_STAT_SBF                  (1 << 18)   /* Send break flag */
#define USART_STAT_RWU                  (1 << 19)
#define USART_STAT_WUF                  (1 << 20)
#define USART_STAT_TEA                  (1 << 21)
#define USART_STAT_REA                  (1 << 22)

/* INTC register */

#define USART_INTC_PEC                  (1 << 0)    /* Clear parity error */
#define USART_INTC_FEC                  (1 << 1)
#define USART_INTC_NEC                  (1 << 2)    /* Clear noise detected */
#define USART_INTC_OREC                 (1 << 3)    /* Clear overrun error */
#define USART_INTC_IDLEC                (1 << 4)
#define USART_INTC_TCC                  (1 << 6)
#define USART_INTC_LBDC                 (1 << 8)
#define USART_INTC_CTSC                 (1 << 9)    /* Clear CTS change */
#define USART_INTC_RTC                  (1 << 11)
#define USART_INTC_EBC                  (1 << 12)   /* Clear end of timeout */
#define USART_INTC_AMC1                 (1 << 16)
#define USART_INTC_AMC0                 (1 << 17)
#define USART_INTC_WUC                  (1 << 20)

/* RDATA register */

#define USART_RDATA_RDATA_SHIFT         (0)         /* Receive data value */
#define USART_RDATA_RDATA_MASK          (0x3ff << USART_RDATA_RDATA_SHIFT)

/* TDATA register */

#define USART_TDATA_TDATA_SHIFT         (0)         /* Transmit data value */
#define USART_TDATA_TDATA_MASK          (0x3ff << USART_TDATA_TDATA_SHIFT)

/* CHC register */

#define USART_CHC_HCM                   (1 << 0)
#define USART_CHC_EPERR                 (1 << 8)

/* FCS register */

#define USART_FCS_ELNACK                (1 << 0)
#define USART_FCS_RFCNT3_4_SHIFT        (1)
#define USART_FCS_RFCNT3_4_MASK         (0x3 << USART_FCS_RFCNT3_4_SHIFT)
#define USART_FCS_RFT                   (1 << 4)
#define USART_FCS_TFT                   (1 << 5)
#define USART_FCS_TFE                   (1 << 6)
#define USART_FCS_TFF                   (1 << 7)
#define USART_FCS_FEN                   (1 << 8)    /* Enable FIFO */
#define USART_FCS_RFFIE                 (1 << 9)
#define USART_FCS_RFE                   (1 << 10)
#define USART_FCS_RFF                   (1 << 11)
#define USART_FCS_RFCNT0_2_SHIFT        (12)
#define USART_FCS_RFCNT0_2_MASK         (0x7 << USART_FCS_RFCNT0_2_SHIFT)
#define USART_FCS_RFFIF                 (1 << 15)
#define USART_FCS_RFTCFG_SHIFT          (16)
#define USART_FCS_RFTCFG_MASK           (0x7 << USART_FCS_RFTCFG_SHIFT)
#define USART_FCS_TFTCFG_SHIFT          (19)
#define USART_FCS_TFTCFG_MASK           (0x7 << USART_FCS_TFTCFG_SHIFT)
#define USART_FCS_RFTIF                 (1 << 22)
#define USART_FCS_TFEIF                 (1 << 24)
#define USART_FCS_TFTIF                 (1 << 25)
#define USART_FCS_TFEC                  (1 << 26)
#define USART_FCS_RFTIE                 (1 << 27)
#define USART_FCS_TFTIE                 (1 << 29)
#define USART_FCS_TFEIE                 (1 << 31)

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_USART_H */
