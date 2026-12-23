/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_edim.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_EDIM_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_EDIM_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Encoder interface module (EDIM), GD32H77x/78x only: one block per
 * protocol.  HIPERFACE DSL (at offset 0x1400) is not described here.
 */

#define GD32H7_EDIM_AFMT_BASE          (GD32H7_EDIM_BASE + 0x0000)
#define GD32H7_EDIM_TFMT_BASE          (GD32H7_EDIM_BASE + 0x0400)
#define GD32H7_EDIM_ENDAT_BASE         (GD32H7_EDIM_BASE + 0x0800)
#define GD32H7_EDIM_BISS_BASE          (GD32H7_EDIM_BASE + 0x0c00)

/* A-format (AFMT) **********************************************************/

#define GD32H7_AFMT_ENCRDATA(m,n)      (GD32H7_EDIM_AFMT_BASE + 4 * (m) + \
                                        0x10 * (n)) /* Data m of slave n */
#define GD32H7_AFMT_CMD                (GD32H7_EDIM_AFMT_BASE + 0x0080)
#define GD32H7_AFMT_EEPROM             (GD32H7_EDIM_AFMT_BASE + 0x0084)
#define GD32H7_AFMT_IDCODE             (GD32H7_EDIM_AFMT_BASE + 0x0088)
#define GD32H7_AFMT_TRGM               (GD32H7_EDIM_AFMT_BASE + 0x008c)
#define GD32H7_AFMT_SWT                (GD32H7_EDIM_AFMT_BASE + 0x0090)
#define GD32H7_AFMT_CFG                (GD32H7_EDIM_AFMT_BASE + 0x0094)
#define GD32H7_AFMT_STAT               (GD32H7_EDIM_AFMT_BASE + 0x0098)
#define GD32H7_AFMT_INTEN              (GD32H7_EDIM_AFMT_BASE + 0x009c)

#define AFMT_NDATA                     3     /* Data registers per slave */
#define AFMT_NSLAVES                   8

#define AFMT_CMD_MEA_SHIFT             (0)   /* Bits 0-2: Slave address */
#define AFMT_CMD_MEA_MASK              (7 << AFMT_CMD_MEA_SHIFT)
#define AFMT_CMD_CC_SHIFT              (3)   /* Bits 3-7: Command code */
#define AFMT_CMD_CC_MASK               (0x1f << AFMT_CMD_CC_SHIFT)
#  define AFMT_CMD_CC(n)               ((uint32_t)(n) << AFMT_CMD_CC_SHIFT)
#  define AFMT_CC_INDABS40             AFMT_CMD_CC(0)   /* Position, one */
#  define AFMT_CC_BRDABS40             AFMT_CMD_CC(4)   /* Position, all */
#  define AFMT_CC_INDSTACLR            AFMT_CMD_CC(8)   /* Clear status */
#  define AFMT_CC_MUTCLR               AFMT_CMD_CC(9)   /* Clear turns */
#  define AFMT_CC_ABSRST               AFMT_CMD_CC(12)  /* Reset position */
#  define AFMT_CC_MEMRD                AFMT_CMD_CC(13)  /* Read EEPROM */
#  define AFMT_CC_MEMWR                AFMT_CMD_CC(14)  /* Write EEPROM */
#  define AFMT_CC_ADDSETII             AFMT_CMD_CC(20)  /* Set address */

#define AFMT_EEPROM_DATA_SHIFT         (0)   /* Bits 0-15: Data */
#define AFMT_EEPROM_DATA_MASK          (0xffff << AFMT_EEPROM_DATA_SHIFT)
#define AFMT_EEPROM_ADDR_SHIFT         (16)  /* Bits 16-23: Address */
#define AFMT_EEPROM_ADDR_MASK          (0xff << AFMT_EEPROM_ADDR_SHIFT)

#define AFMT_IDCODE_MASK               (0xffffff)

#define AFMT_TRGM_TRANSTSEL            (1 << 0)  /* External trigger */
#define AFMT_SWT_SWTR                  (1 << 0)  /* Software trigger */

#define AFMT_CFG_BAUD_SHIFT            (0)   /* Bits 0-2: Baud rate */
#define AFMT_CFG_BAUD_MASK             (7 << AFMT_CFG_BAUD_SHIFT)
#  define AFMT_CFG_BAUD_2M5            (0 << AFMT_CFG_BAUD_SHIFT)
#  define AFMT_CFG_BAUD_4M             (1 << AFMT_CFG_BAUD_SHIFT)
#  define AFMT_CFG_BAUD_6M67           (2 << AFMT_CFG_BAUD_SHIFT)
#  define AFMT_CFG_BAUD_8M             (3 << AFMT_CFG_BAUD_SHIFT)
#  define AFMT_CFG_BAUD_16M            (4 << AFMT_CFG_BAUD_SHIFT)
#define AFMT_CFG_T2FAC_SHIFT           (4)   /* Bits 4-11: T2 factor */
#define AFMT_CFG_T2FAC_MASK            (0xff << AFMT_CFG_T2FAC_SHIFT)
#  define AFMT_CFG_T2FAC(n)            ((uint32_t)(n) << AFMT_CFG_T2FAC_SHIFT)

#define AFMT_STAT_CBUSYF               (1 << 0)   /* Communication busy */
#define AFMT_STAT_EOC                  (1 << 1)   /* End of communication */
#define AFMT_STAT_TOIF                 (1 << 2)   /* Timeout */
#define AFMT_STAT_FIFOOVRIF            (1 << 16)  /* FIFO overrun */
#define AFMT_STAT_FIFOUNRIF            (1 << 17)  /* FIFO underrun */
#define AFMT_STAT_DMATOIF              (1 << 18)  /* DMA timeout */
#define AFMT_STAT_FLAGS                0x00070007 /* Write 1 to clear */

/* T-format (TFMT) **********************************************************/

#define GD32H7_TFMT_DATAID             (GD32H7_EDIM_TFMT_BASE + 0x0000)
#define GD32H7_TFMT_EEPROM             (GD32H7_EDIM_TFMT_BASE + 0x0004)
#define GD32H7_TFMT_CFG                (GD32H7_EDIM_TFMT_BASE + 0x0008)
#define GD32H7_TFMT_SWT                (GD32H7_EDIM_TFMT_BASE + 0x000c)
#define GD32H7_TFMT_STAT               (GD32H7_EDIM_TFMT_BASE + 0x0010)
#define GD32H7_TFMT_INTEN              (GD32H7_EDIM_TFMT_BASE + 0x0014)
#define GD32H7_TFMT_RDATA(x)           (GD32H7_EDIM_TFMT_BASE + 0x0018 + \
                                        4 * (x))
#define GD32H7_TFMT_STATUPMODE         (GD32H7_EDIM_TFMT_BASE + 0x0200)

#define TFMT_NDATA                     4

#define TFMT_DATAID_CC_MASK            (0xf)  /* Bits 0-3: Command code */
#  define TFMT_CC_RDPOS                0      /* Position */
#  define TFMT_CC_RDTURNS              1      /* Turns */
#  define TFMT_CC_RDENID               2      /* Encoder ID */
#  define TFMT_CC_RDALL                3      /* All data */
#  define TFMT_CC_WRROM                6      /* Write EEPROM */
#  define TFMT_CC_RSTERR               7      /* Reset errors */
#  define TFMT_CC_RSTPOS               8      /* Reset position */
#  define TFMT_CC_RSTTURNSERR          12     /* Reset turns and errors */
#  define TFMT_CC_RDROM                13     /* Read EEPROM */

#define TFMT_EEPROM_DATA_SHIFT         (0)    /* Bits 0-7: Data */
#define TFMT_EEPROM_DATA_MASK          (0xff << TFMT_EEPROM_DATA_SHIFT)
#define TFMT_EEPROM_ADDR_SHIFT         (8)    /* Bits 8-14: Address */
#define TFMT_EEPROM_ADDR_MASK          (0x7f << TFMT_EEPROM_ADDR_SHIFT)

#define TFMT_CFG_TRANSTSEL             (1 << 0)  /* External trigger */
#define TFMT_SWT_SWTR                  (1 << 0)  /* Software trigger */

#define TFMT_STAT_EOC                  (1 << 0)   /* End of communication */
#define TFMT_STAT_TBUSYF               (1 << 1)   /* Transmit busy */
#define TFMT_STAT_RBUSYF               (1 << 2)   /* Receive busy */
#define TFMT_STAT_TOIF                 (1 << 3)   /* Timeout */
#define TFMT_STAT_CRCIF                (1 << 4)   /* CRC error */
#define TFMT_STAT_SDELIF               (1 << 5)   /* Start delimiter */
#define TFMT_STAT_PCTLIF               (1 << 6)   /* Parity of control */
#define TFMT_STAT_CCIF                 (1 << 7)   /* Command code error */
#define TFMT_STAT_EEPROMBUSYIF         (1 << 8)   /* EEPROM busy */
#define TFMT_STAT_DELIF                (1 << 9)   /* Delimiter error */
#define TFMT_STAT_PREQIF               (1 << 10)  /* Request error */
#define TFMT_STAT_ALRMIF               (1 << 11)  /* Encoder alarm */
#define TFMT_STAT_CNTIF                (1 << 12)  /* Counter error */
#define TFMT_STAT_FLAGS                0x00071fff /* Write 1 to clear */

#define TFMT_STATUPMODE_STATIC         (1 << 0)

/* EnDat 2.2 (ENDAT) ********************************************************/

#define GD32H7_ENDAT_CMD               (GD32H7_EDIM_ENDAT_BASE + 0x0000)
#define GD32H7_ENDAT_RDATA(x)          (GD32H7_EDIM_ENDAT_BASE + 0x0004 + \
                                        4 * (x))
#define GD32H7_ENDAT_CFG0              (GD32H7_EDIM_ENDAT_BASE + 0x0014)
#define GD32H7_ENDAT_CFG1              (GD32H7_EDIM_ENDAT_BASE + 0x0018)
#define GD32H7_ENDAT_STAT              (GD32H7_EDIM_ENDAT_BASE + 0x001c)
#define GD32H7_ENDAT_INTEN             (GD32H7_EDIM_ENDAT_BASE + 0x0020)
#define GD32H7_ENDAT_SWT               (GD32H7_EDIM_ENDAT_BASE + 0x0024)
#define GD32H7_ENDAT_STATUPMODE        (GD32H7_EDIM_ENDAT_BASE + 0x0200)

#define ENDAT_NDATA                    4

#define ENDAT_CMD_CDATA_SHIFT          (0)    /* Bits 0-15: Parameter */
#define ENDAT_CMD_CDATA_MASK           (0xffff << ENDAT_CMD_CDATA_SHIFT)
#define ENDAT_CMD_MEMADDR_SHIFT        (16)   /* Bits 16-23: Address */
#define ENDAT_CMD_MEMADDR_MASK         (0xff << ENDAT_CMD_MEMADDR_SHIFT)
#define ENDAT_CMD_MODE_SHIFT           (24)   /* Bits 24-29: Mode command */
#define ENDAT_CMD_MODE_MASK            (0x3f << ENDAT_CMD_MODE_SHIFT)
#  define ENDAT_MODE_GET_POS           0x07   /* Send position */
#  define ENDAT_MODE_SELECT_MEM_AREA   0x0e   /* Select memory area */
#  define ENDAT_MODE_RECEIVE_PARA      0x1c   /* Receive parameter */
#  define ENDAT_MODE_SEND_PARA         0x23   /* Send parameter */
#  define ENDAT_MODE_RECEIVE_RESET     0x2a   /* Receive reset */

#define ENDAT_CFG0_HWTRGEN             (1 << 0)   /* Hardware trigger */
#define ENDAT_CFG0_CTNCLK              (1 << 2)   /* Continuous clock */
#define ENDAT_CFG0_TCLK_SHIFT          (4)        /* Bits 4-7: TCLK */
#define ENDAT_CFG0_TCLK_MASK           (15 << ENDAT_CFG0_TCLK_SHIFT)
#  define ENDAT_CFG0_TCLK(n)           ((uint32_t)(n) << ENDAT_CFG0_TCLK_SHIFT)
#  define ENDAT_TCLK_16M67             ENDAT_CFG0_TCLK(0)
#  define ENDAT_TCLK_8M33              ENDAT_CFG0_TCLK(6)
#  define ENDAT_TCLK_4M16              ENDAT_CFG0_TCLK(11)
#  define ENDAT_TCLK_2M                ENDAT_CFG0_TCLK(12)
#  define ENDAT_TCLK_1M                ENDAT_CFG0_TCLK(13)
#  define ENDAT_TCLK_200K              ENDAT_CFG0_TCLK(14)
#  define ENDAT_TCLK_100K              ENDAT_CFG0_TCLK(15)
#define ENDAT_CFG0_DATALEN_SHIFT       (8)        /* Bits 8-13: Data bits */
#define ENDAT_CFG0_DATALEN_MASK        (0x3f << ENDAT_CFG0_DATALEN_SHIFT)
#  define ENDAT_CFG0_DATALEN(n)        ((uint32_t)(n) << \
                                        ENDAT_CFG0_DATALEN_SHIFT)
#define ENDAT_CFG0_SWRST               (1 << 29)  /* Software reset */

#define ENDAT_CFG1_PERIOD_SHIFT        (0)        /* Bits 0-7: Timer */
#define ENDAT_CFG1_PERIOD_MASK         (0xff << ENDAT_CFG1_PERIOD_SHIFT)
#define ENDAT_CFG1_RCVTIME_SHIFT       (16)       /* Bits 16-18: tm III */
#define ENDAT_CFG1_RCVTIME_MASK        (7 << ENDAT_CFG1_RCVTIME_SHIFT)
#  define ENDAT_CFG1_RCVTIME(n)        ((uint32_t)(n) << \
                                        ENDAT_CFG1_RCVTIME_SHIFT)
#define ENDAT_CFG1_FLT_SHIFT           (19)       /* Bits 19-21: Filter */
#define ENDAT_CFG1_FLT_MASK            (7 << ENDAT_CFG1_FLT_SHIFT)
#  define ENDAT_CFG1_FLT(n)            ((uint32_t)(n) << ENDAT_CFG1_FLT_SHIFT)

#define ENDAT_STAT_RDATAUPIF           (1 << 0)   /* Position updated */
#define ENDAT_STAT_ERR1MIF             (1 << 1)   /* Error bit 1 */
#define ENDAT_STAT_CRCIF               (1 << 2)   /* CRC error */
#define ENDAT_STAT_TYPE1IF             (1 << 3)   /* Type I error */
#define ENDAT_STAT_TYPE2IF             (1 << 4)   /* Type II error */
#define ENDAT_STAT_MRSADDRIF           (1 << 5)   /* MRS address error */
#define ENDAT_STAT_RDATA2UPIF          (1 << 8)   /* Info 2 updated */
#define ENDAT_STAT_RDATA3UPIF          (1 << 9)   /* Info 1 updated */
#define ENDAT_STAT_ERR2MIF             (1 << 10)  /* Error bit 2 */
#define ENDAT_STAT_CRCADD1IF           (1 << 11)  /* CRC error, info 1 */
#define ENDAT_STAT_CRCADD2IF           (1 << 12)  /* CRC error, info 2 */
#define ENDAT_STAT_BUSYMIF             (1 << 13)  /* Busy */
#define ENDAT_STAT_RMMIF               (1 << 14)  /* Reference mark */
#define ENDAT_STAT_WRNMIF              (1 << 15)  /* Warning */
#define ENDAT_STAT_SPKIF               (1 << 16)  /* Spike */
#define ENDAT_STAT_TOIF                (1 << 17)  /* Timeout */
#define ENDAT_STAT_TYPE3IF             (1 << 18)  /* Type III error */
#define ENDAT_STAT_DTCF                (1 << 22)  /* Delay compensated */
#define ENDAT_STAT_PTMCF               (1 << 23)  /* Propagation time */
#define ENDAT_STAT_NEXTRDYF            (1 << 30)  /* Ready for a command */
#define ENDAT_STAT_DATACHKIF           (1 << 31)  /* Data check */
#define ENDAT_STAT_FLAGS               0xc7c7ff3f /* Write 1 to clear */

#define ENDAT_SWT_SWTR                 (1 << 0)   /* Software trigger */

/* BiSS-C (BISS) ************************************************************/

#define GD32H7_BISS_SDATA0(n)          (GD32H7_EDIM_BISS_BASE + 8 * (n))
#define GD32H7_BISS_SDATA1(n)          (GD32H7_EDIM_BISS_BASE + 0x0004 + \
                                        8 * (n))
#define GD32H7_BISS_CCDATA(n)          (GD32H7_EDIM_BISS_BASE + 0x0080 + \
                                        4 * (n))
#define GD32H7_BISS_SPDTCFG(n)         (GD32H7_EDIM_BISS_BASE + 0x00c0 + \
                                        4 * (n))
#define GD32H7_BISS_CCFG0              (GD32H7_EDIM_BISS_BASE + 0x00e0)
#define GD32H7_BISS_CCFG1              (GD32H7_EDIM_BISS_BASE + 0x00e4)
#define GD32H7_BISS_FREP               (GD32H7_EDIM_BISS_BASE + 0x00e8)
#define GD32H7_BISS_CNTINTEN           (GD32H7_EDIM_BISS_BASE + 0x00ec)
#define GD32H7_BISS_STAT0              (GD32H7_EDIM_BISS_BASE + 0x00f0)
#define GD32H7_BISS_CCFG2              (GD32H7_EDIM_BISS_BASE + 0x00f4)
#define GD32H7_BISS_STAT1              (GD32H7_EDIM_BISS_BASE + 0x00f8)

#define BISS_NSLAVES                   8
#define BISS_NCCDATA                   16  /* Words of register data */

#define BISS_SPDTCFG_PDLEN_SHIFT       (0)        /* Bits 0-5: Bits - 1 */
#define BISS_SPDTCFG_PDLEN_MASK        (0x3f << BISS_SPDTCFG_PDLEN_SHIFT)
#define BISS_SPDTCFG_PDTEN             (1 << 6)   /* Slave enabled */
#define BISS_SPDTCFG_CRCPOLY_SHIFT     (8)        /* Bits 8-14: CRC */
#define BISS_SPDTCFG_CRCPOLY_MASK      (0x7f << BISS_SPDTCFG_CRCPOLY_SHIFT)
#  define BISS_SPDTCFG_CRCPOLY(n)      ((uint32_t)(n) << \
                                        BISS_SPDTCFG_CRCPOLY_SHIFT)
#define BISS_SPDTCFG_CRCMSEL           (1 << 15)  /* Custom polynomial */
#define BISS_SPDTCFG_CRCIVAL_SHIFT     (16)       /* Bits 16-31: CRC init */
#define BISS_SPDTCFG_CRCIVAL_MASK      (0xffff << BISS_SPDTCFG_CRCIVAL_SHIFT)

#define BISS_CCFG0_REGADDR_SHIFT       (16)       /* Bits 16-22: Address */
#define BISS_CCFG0_REGADDR_MASK        (0x7f << BISS_CCFG0_REGADDR_SHIFT)
#define BISS_CCFG0_REGWRSEL            (1 << 23)  /* Register write */
#define BISS_CCFG0_REGNUM_SHIFT        (24)       /* Bits 24-29: Bytes - 1 */
#define BISS_CCFG0_REGNUM_MASK         (0x3f << BISS_CCFG0_REGNUM_SHIFT)

#define BISS_CCFG1_CMD_SHIFT           (11)       /* Bits 11-13: Command */
#define BISS_CCFG1_CMD_MASK            (7 << BISS_CCFG1_CMD_SHIFT)
#  define BISS_CCFG1_SLAVEID(n)        ((uint32_t)(n) << BISS_CCFG1_CMD_SHIFT)
#define BISS_CCFG1_CMD_IDACHK          (1 << 11)  /* Check IDA */
#define BISS_CCFG1_CMDVAL_SHIFT        (12)       /* Bits 12-13 */
#  define BISS_CCFG1_CMDVAL(n)         ((uint32_t)(n) << \
                                        BISS_CCFG1_CMDVAL_SHIFT)
#define BISS_CCFG1_CTS                 (1 << 15)  /* Register access */

#define BISS_STAT0_EODT                (1 << 0)   /* End of data frame */
#define BISS_STAT0_EOFT                (1 << 1)   /* End of frame */
#define BISS_STAT0_EOCC                (1 << 2)   /* End of control */
#define BISS_STAT0_CCERRIF             (1 << 3)   /* No control error */
#define BISS_STAT0_PDTERRIF            (1 << 4)   /* No data error */
#define BISS_STAT0_SERRIF              (1 << 5)   /* No start bit error */
#define BISS_STAT0_ADTERRIF            (1 << 6)   /* No auto error */
#define BISS_STAT0_INERRF              (1 << 7)   /* No internal error */
#define BISS_STAT0_SLVF_SHIFT          (8)        /* Bits 8-23: Slaves */
#define BISS_STAT0_SLVF_MASK           (0xffff << BISS_STAT0_SLVF_SHIFT)
#define BISS_STAT0_CDS                 (1 << 30)  /* CDS bit of the slave */
#define BISS_STAT0_CDMTOF              (1 << 31)  /* CDM timeout done */

#define BISS_CCFG2_ADTEN               (1 << 0)   /* Automatic frames */
#define BISS_CCFG2_FCTL_SHIFT          (1)        /* Bits 1-3: Frame */
#define BISS_CCFG2_FCTL_MASK           (7 << BISS_CCFG2_FCTL_SHIFT)
#  define BISS_CCFG2_FCTL(n)           ((uint32_t)(n) << BISS_CCFG2_FCTL_SHIFT)
#  define BISS_FCTL_DATA_CDM1          BISS_CCFG2_FCTL(1)
#  define BISS_FCTL_DATA_CDM0          BISS_CCFG2_FCTL(2)
#  define BISS_FCTL_DATA_CDSINV        BISS_CCFG2_FCTL(3)
#  define BISS_FCTL_CTRL               BISS_CCFG2_FCTL(4)
#  define BISS_FCTL_CTRL_REDUCED       BISS_CCFG2_FCTL(7)
#define BISS_CCFG2_MAFRE_SHIFT         (14)       /* Bits 14-28: MA divider */
#define BISS_CCFG2_MAFRE_MASK          (0x7fff << BISS_CCFG2_MAFRE_SHIFT)
#  define BISS_CCFG2_MAFRE(n)          ((uint32_t)(n) << \
                                        BISS_CCFG2_MAFRE_SHIFT)

#define BISS_STAT0_DONE                (BISS_STAT0_EODT | BISS_STAT0_EOFT | \
                                        BISS_STAT0_EOCC)

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_EDIM_H */
