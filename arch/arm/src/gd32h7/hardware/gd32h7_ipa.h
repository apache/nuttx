/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_ipa.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_IPA_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_IPA_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* IPA, the image processing accelerator (User Manual Rev1.8, chapter 35).
 * The GD32H77x/78x adds the YUVSWAP bit and the BGR888 and BGR565
 * destination formats; the rest is the same on both lines.
 */

/* Register offsets *********************************************************/

#define GD32H7_IPA_CTL_OFFSET           0x0000  /* Control */
#define GD32H7_IPA_INTF_OFFSET          0x0004  /* Interrupt flag */
#define GD32H7_IPA_INTC_OFFSET          0x0008  /* Interrupt flag clear */
#define GD32H7_IPA_FMADDR_OFFSET        0x000c  /* Foreground address */
#define GD32H7_IPA_FLOFF_OFFSET         0x0010  /* Foreground offset */
#define GD32H7_IPA_BMADDR_OFFSET        0x0014  /* Background address */
#define GD32H7_IPA_BLOFF_OFFSET         0x0018  /* Background offset */
#define GD32H7_IPA_FPCTL_OFFSET         0x001c  /* Foreground control */
#define GD32H7_IPA_FPV_OFFSET           0x0020  /* Foreground value */
#define GD32H7_IPA_BPCTL_OFFSET         0x0024  /* Background control */
#define GD32H7_IPA_BPV_OFFSET           0x0028  /* Background value */
#define GD32H7_IPA_FLMADDR_OFFSET       0x002c  /* Foreground LUT address */
#define GD32H7_IPA_BLMADDR_OFFSET       0x0030  /* Background LUT address */
#define GD32H7_IPA_DPCTL_OFFSET         0x0034  /* Destination control */
#define GD32H7_IPA_DPV_OFFSET           0x0038  /* Destination value */
#define GD32H7_IPA_DMADDR_OFFSET        0x003c  /* Destination address */
#define GD32H7_IPA_DLOFF_OFFSET         0x0040  /* Destination offset */
#define GD32H7_IPA_IMS_OFFSET           0x0044  /* Image size */
#define GD32H7_IPA_LM_OFFSET            0x0048  /* Line mark */
#define GD32H7_IPA_ITCTL_OFFSET         0x004c  /* Inter-timer control */
#define GD32H7_IPA_BSCTL_OFFSET         0x0050  /* Bilinear scaling control */
#define GD32H7_IPA_DIMS_OFFSET          0x0054  /* Scaled image size */
#define GD32H7_IPA_EF_UV_MADDR_OFFSET   0x005c  /* Even frame/UV address */
#define GD32H7_IPA_CSCC_CFG0_OFFSET     0x0060  /* Color conversion 0 */
#define GD32H7_IPA_CSCC_CFG1_OFFSET     0x0064  /* Color conversion 1 */
#define GD32H7_IPA_CSCC_CFG2_OFFSET     0x0068  /* Color conversion 2 */

/* Register addresses *******************************************************/

#define GD32H7_IPA_CTL         (GD32H7_IPA_BASE + GD32H7_IPA_CTL_OFFSET)
#define GD32H7_IPA_INTF        (GD32H7_IPA_BASE + GD32H7_IPA_INTF_OFFSET)
#define GD32H7_IPA_INTC        (GD32H7_IPA_BASE + GD32H7_IPA_INTC_OFFSET)
#define GD32H7_IPA_FMADDR      (GD32H7_IPA_BASE + GD32H7_IPA_FMADDR_OFFSET)
#define GD32H7_IPA_FLOFF       (GD32H7_IPA_BASE + GD32H7_IPA_FLOFF_OFFSET)
#define GD32H7_IPA_BMADDR      (GD32H7_IPA_BASE + GD32H7_IPA_BMADDR_OFFSET)
#define GD32H7_IPA_BLOFF       (GD32H7_IPA_BASE + GD32H7_IPA_BLOFF_OFFSET)
#define GD32H7_IPA_FPCTL       (GD32H7_IPA_BASE + GD32H7_IPA_FPCTL_OFFSET)
#define GD32H7_IPA_FPV         (GD32H7_IPA_BASE + GD32H7_IPA_FPV_OFFSET)
#define GD32H7_IPA_BPCTL       (GD32H7_IPA_BASE + GD32H7_IPA_BPCTL_OFFSET)
#define GD32H7_IPA_BPV         (GD32H7_IPA_BASE + GD32H7_IPA_BPV_OFFSET)
#define GD32H7_IPA_FLMADDR     (GD32H7_IPA_BASE + GD32H7_IPA_FLMADDR_OFFSET)
#define GD32H7_IPA_BLMADDR     (GD32H7_IPA_BASE + GD32H7_IPA_BLMADDR_OFFSET)
#define GD32H7_IPA_DPCTL       (GD32H7_IPA_BASE + GD32H7_IPA_DPCTL_OFFSET)
#define GD32H7_IPA_DPV         (GD32H7_IPA_BASE + GD32H7_IPA_DPV_OFFSET)
#define GD32H7_IPA_DMADDR      (GD32H7_IPA_BASE + GD32H7_IPA_DMADDR_OFFSET)
#define GD32H7_IPA_DLOFF       (GD32H7_IPA_BASE + GD32H7_IPA_DLOFF_OFFSET)
#define GD32H7_IPA_IMS         (GD32H7_IPA_BASE + GD32H7_IPA_IMS_OFFSET)
#define GD32H7_IPA_LM          (GD32H7_IPA_BASE + GD32H7_IPA_LM_OFFSET)
#define GD32H7_IPA_ITCTL       (GD32H7_IPA_BASE + GD32H7_IPA_ITCTL_OFFSET)
#define GD32H7_IPA_BSCTL       (GD32H7_IPA_BASE + GD32H7_IPA_BSCTL_OFFSET)
#define GD32H7_IPA_DIMS        (GD32H7_IPA_BASE + GD32H7_IPA_DIMS_OFFSET)
#define GD32H7_IPA_EF_UV_MADDR (GD32H7_IPA_BASE + \
                               GD32H7_IPA_EF_UV_MADDR_OFFSET)
#define GD32H7_IPA_CSCC_CFG0   (GD32H7_IPA_BASE + GD32H7_IPA_CSCC_CFG0_OFFSET)
#define GD32H7_IPA_CSCC_CFG1   (GD32H7_IPA_BASE + GD32H7_IPA_CSCC_CFG1_OFFSET)
#define GD32H7_IPA_CSCC_CFG2   (GD32H7_IPA_BASE + GD32H7_IPA_CSCC_CFG2_OFFSET)

/* Register bit definitions *************************************************/

/* IPA_CTL, control register */

#define IPA_CTL_TEN              (1 << 0)    /* Transfer enable */
#define IPA_CTL_THU              (1 << 1)    /* Transfer hang up */
#define IPA_CTL_TST              (1 << 2)    /* Transfer stop */
#define IPA_CTL_TAEIE            (1 << 8)    /* Transfer access error */
#define IPA_CTL_FTFIE            (1 << 9)    /* Full transfer finish */
#define IPA_CTL_TLMIE            (1 << 10)   /* Transfer line mark */
#define IPA_CTL_LACIE            (1 << 11)   /* LUT access conflict */
#define IPA_CTL_LLFIE            (1 << 12)   /* LUT loading finish */
#define IPA_CTL_WCFIE            (1 << 13)   /* Wrong configuration */
#define IPA_CTL_PFCM_SHIFT       (16)        /* Bits 16-17: Mode */
#define IPA_CTL_PFCM_MASK        (3 << IPA_CTL_PFCM_SHIFT)
#  define IPA_CTL_PFCM_COPY      (0 << IPA_CTL_PFCM_SHIFT)
#  define IPA_CTL_PFCM_CONVERT   (1 << IPA_CTL_PFCM_SHIFT)
#  define IPA_CTL_PFCM_BLEND     (2 << IPA_CTL_PFCM_SHIFT)
#  define IPA_CTL_PFCM_FILL      (3 << IPA_CTL_PFCM_SHIFT)

/* IPA_INTF, interrupt flag register, and IPA_INTC, its clear register */

#define IPA_INTF_TAEIF           (1 << 0)    /* Transfer access error */
#define IPA_INTF_FTFIF           (1 << 1)    /* Full transfer finish */
#define IPA_INTF_TLMIF           (1 << 2)    /* Transfer line mark */
#define IPA_INTF_LACIF           (1 << 3)    /* LUT access conflict */
#define IPA_INTF_LLFIF           (1 << 4)    /* LUT loading finish */
#define IPA_INTF_WCFIF           (1 << 5)    /* Wrong configuration */
#define IPA_INTC_TAEIFC          (1 << 0)    /* Clear TAEIF */
#define IPA_INTC_FTFIFC          (1 << 1)    /* Clear FTFIF */
#define IPA_INTC_TLMIFC          (1 << 2)    /* Clear TLMIF */
#define IPA_INTC_LACIFC          (1 << 3)    /* Clear LACIF */
#define IPA_INTC_LLFIFC          (1 << 4)    /* Clear LLFIF */
#define IPA_INTC_WCFIFC          (1 << 5)    /* Clear WCFIF */

/* IPA_FLOFF, IPA_BLOFF and IPA_DLOFF: pixels skipped after each line */

#define IPA_FLOFF_FLOFF_SHIFT    (0)         /* Bits 0-13: Offset */
#define IPA_FLOFF_FLOFF_MASK     (0x3fff << IPA_FLOFF_FLOFF_SHIFT)
#define IPA_BLOFF_BLOFF_SHIFT    (0)         /* Bits 0-13: Offset */
#define IPA_BLOFF_BLOFF_MASK     (0x3fff << IPA_BLOFF_BLOFF_SHIFT)
#define IPA_DLOFF_DLOFF_SHIFT    (0)         /* Bits 0-13: Offset */
#define IPA_DLOFF_DLOFF_MASK     (0x3fff << IPA_DLOFF_DLOFF_SHIFT)

/* Pixel formats of IPA_FPCTL FPF, IPA_BPCTL BPF and IPA_DPCTL DPF */

#define IPA_PF_ARGB8888          0           /* All three */
#define IPA_PF_RGB888            1
#define IPA_PF_RGB565            2
#define IPA_PF_ARGB1555          3
#define IPA_PF_ARGB4444          4
#define IPA_PF_L8                5           /* Sources only */
#define IPA_PF_AL44              6
#define IPA_PF_AL88              7
#define IPA_PF_L4                8
#define IPA_PF_A8                9
#define IPA_PF_A4                10
#define IPA_PF_YUV444_1P         11          /* Foreground only */
#define IPA_PF_UYVY422_1P        12
#define IPA_PF_VYUY422_1P        13
#define IPA_PF_YUV420_2P         14
#define IPA_PF_YVU420_2P         15
#define IPA_DPF_BGR888           5           /* Destination, H77x/78x */
#define IPA_DPF_BGR565           6           /* Destination, H77x/78x */

/* IPA_FPCTL, foreground pixel control register */

#define IPA_FPCTL_FPF_SHIFT      (0)         /* Bits 0-3: Pixel format */
#define IPA_FPCTL_FPF_MASK       (0xf << IPA_FPCTL_FPF_SHIFT)
#define IPA_FPCTL_FLPF           (1 << 4)    /* LUT is RGB888 */
#define IPA_FPCTL_FLLEN          (1 << 5)    /* LUT loading enable */
#define IPA_FPCTL_FCNP_SHIFT     (8)         /* Bits 8-15: LUT entries - 1 */
#define IPA_FPCTL_FCNP_MASK      (0xff << IPA_FPCTL_FCNP_SHIFT)
#define IPA_FPCTL_FAVCA_SHIFT    (16)        /* Bits 16-17: Alpha */
#define IPA_FPCTL_FAVCA_MASK     (3 << IPA_FPCTL_FAVCA_SHIFT)
#  define IPA_FPCTL_FAVCA_NONE   (0 << IPA_FPCTL_FAVCA_SHIFT)
#  define IPA_FPCTL_FAVCA_REPLACE (1 << IPA_FPCTL_FAVCA_SHIFT)
#  define IPA_FPCTL_FAVCA_MULT   (2 << IPA_FPCTL_FAVCA_SHIFT)
#define IPA_FPCTL_YUVSWAP        (1 << 18)   /* Swap YUV422, H77x/78x */
#define IPA_FPCTL_FIIMEN         (1 << 23)   /* Interlaced input */
#define IPA_FPCTL_FPDAV_SHIFT    (24)        /* Bits 24-31: Alpha value */
#define IPA_FPCTL_FPDAV_MASK     (0xff << IPA_FPCTL_FPDAV_SHIFT)

/* IPA_FPV, foreground pixel value register */

#define IPA_FPV_FPDBV_SHIFT      (0)         /* Bits 0-7: Blue */
#define IPA_FPV_FPDBV_MASK       (0xff << IPA_FPV_FPDBV_SHIFT)
#define IPA_FPV_FPDGV_SHIFT      (8)         /* Bits 8-15: Green */
#define IPA_FPV_FPDGV_MASK       (0xff << IPA_FPV_FPDGV_SHIFT)
#define IPA_FPV_FPDRV_SHIFT      (16)        /* Bits 16-23: Red */
#define IPA_FPV_FPDRV_MASK       (0xff << IPA_FPV_FPDRV_SHIFT)

/* IPA_BPCTL, background pixel control register */

#define IPA_BPCTL_BPF_SHIFT      (0)         /* Bits 0-3: Pixel format */
#define IPA_BPCTL_BPF_MASK       (0xf << IPA_BPCTL_BPF_SHIFT)
#define IPA_BPCTL_BLPF           (1 << 4)    /* LUT is RGB888 */
#define IPA_BPCTL_BLLEN          (1 << 5)    /* LUT loading enable */
#define IPA_BPCTL_BCNP_SHIFT     (8)         /* Bits 8-15: LUT entries - 1 */
#define IPA_BPCTL_BCNP_MASK      (0xff << IPA_BPCTL_BCNP_SHIFT)
#define IPA_BPCTL_BAVCA_SHIFT    (16)        /* Bits 16-17: Alpha */
#define IPA_BPCTL_BAVCA_MASK     (3 << IPA_BPCTL_BAVCA_SHIFT)
#  define IPA_BPCTL_BAVCA_NONE   (0 << IPA_BPCTL_BAVCA_SHIFT)
#  define IPA_BPCTL_BAVCA_REPLACE (1 << IPA_BPCTL_BAVCA_SHIFT)
#  define IPA_BPCTL_BAVCA_MULT   (2 << IPA_BPCTL_BAVCA_SHIFT)
#define IPA_BPCTL_BPDAV_SHIFT    (24)        /* Bits 24-31: Alpha value */
#define IPA_BPCTL_BPDAV_MASK     (0xff << IPA_BPCTL_BPDAV_SHIFT)

/* IPA_BPV, background pixel value register */

#define IPA_BPV_BPDBV_SHIFT      (0)         /* Bits 0-7: Blue */
#define IPA_BPV_BPDBV_MASK       (0xff << IPA_BPV_BPDBV_SHIFT)
#define IPA_BPV_BPDGV_SHIFT      (8)         /* Bits 8-15: Green */
#define IPA_BPV_BPDGV_MASK       (0xff << IPA_BPV_BPDGV_SHIFT)
#define IPA_BPV_BPDRV_SHIFT      (16)        /* Bits 16-23: Red */
#define IPA_BPV_BPDRV_MASK       (0xff << IPA_BPV_BPDRV_SHIFT)

/* IPA_DPCTL, destination pixel control register */

#define IPA_DPCTL_DPF_SHIFT      (0)         /* Bits 0-2: Pixel format */
#define IPA_DPCTL_DPF_MASK       (7 << IPA_DPCTL_DPF_SHIFT)
#define IPA_DPCTL_ROT_SHIFT      (8)         /* Bits 8-9: Rotation */
#define IPA_DPCTL_ROT_MASK       (3 << IPA_DPCTL_ROT_SHIFT)
#  define IPA_DPCTL_ROT_0        (0 << IPA_DPCTL_ROT_SHIFT)
#  define IPA_DPCTL_ROT_90       (1 << IPA_DPCTL_ROT_SHIFT)
#  define IPA_DPCTL_ROT_180      (2 << IPA_DPCTL_ROT_SHIFT)
#  define IPA_DPCTL_ROT_270      (3 << IPA_DPCTL_ROT_SHIFT)
#define IPA_DPCTL_HORDEC_SHIFT   (16)        /* Bits 16-17: Decimation */
#define IPA_DPCTL_HORDEC_MASK    (3 << IPA_DPCTL_HORDEC_SHIFT)
#define IPA_DPCTL_VERDEC_SHIFT   (18)        /* Bits 18-19: Decimation */
#define IPA_DPCTL_VERDEC_MASK    (3 << IPA_DPCTL_VERDEC_SHIFT)

/* IPA_DPV, destination pixel value register: the fill color, in the
 * destination format (user manual, Table 35-7).
 */

/* IPA_IMS, image size register */

#define IPA_IMS_HEIGHT_SHIFT     (0)         /* Bits 0-15: Lines */
#define IPA_IMS_HEIGHT_MASK      (0xffff << IPA_IMS_HEIGHT_SHIFT)
#define IPA_IMS_WIDTH_SHIFT      (16)        /* Bits 16-29: Pixels per line */
#define IPA_IMS_WIDTH_MASK       (0x3fff << IPA_IMS_WIDTH_SHIFT)

/* IPA_LM, line mark register */

#define IPA_LM_LM_SHIFT          (0)         /* Bits 0-15: Line mark */
#define IPA_LM_LM_MASK           (0xffff << IPA_LM_LM_SHIFT)

/* IPA_ITCTL, inter-timer control register */

#define IPA_ITCTL_ITEN           (1 << 0)    /* Inter-timer enable */
#define IPA_ITCTL_NCCI_SHIFT     (8)         /* Bits 8-15: Clocks between */
#define IPA_ITCTL_NCCI_MASK      (0xff << IPA_ITCTL_NCCI_SHIFT)

/* IPA_BSCTL, bilinear scaling control register: 2.12 fixed point */

#define IPA_BSCTL_XSCALE_SHIFT   (0)         /* Bits 0-13: X factor */
#define IPA_BSCTL_XSCALE_MASK    (0x3fff << IPA_BSCTL_XSCALE_SHIFT)
#define IPA_BSCTL_YSCALE_SHIFT   (16)        /* Bits 16-29: Y factor */
#define IPA_BSCTL_YSCALE_MASK    (0x3fff << IPA_BSCTL_YSCALE_SHIFT)
#define IPA_BSCTL_SCALE_1        0x1000      /* No scaling */

/* IPA_DIMS, scaled image size register */

#define IPA_DIMS_DHEIGHT_SHIFT   (0)         /* Bits 0-15: Lines */
#define IPA_DIMS_DHEIGHT_MASK    (0xffff << IPA_DIMS_DHEIGHT_SHIFT)
#define IPA_DIMS_DWIDTH_SHIFT    (16)        /* Bits 16-29: Pixels per line */
#define IPA_DIMS_DWIDTH_MASK     (0x3fff << IPA_DIMS_DWIDTH_SHIFT)

/* IPA_CSCC_CFG0..2, color space conversion coefficients */

#define IPA_CSCC_CFG0_YOFF_SHIFT (0)         /* Bits 0-8: Y offset */
#define IPA_CSCC_CFG0_YOFF_MASK  (0x1ff << IPA_CSCC_CFG0_YOFF_SHIFT)
#define IPA_CSCC_CFG0_UVOFF_SHIFT (9)        /* Bits 9-17: UV offset */
#define IPA_CSCC_CFG0_UVOFF_MASK (0x1ff << IPA_CSCC_CFG0_UVOFF_SHIFT)
#define IPA_CSCC_CFG0_C0_SHIFT   (18)        /* Bits 18-28: Y coefficient */
#define IPA_CSCC_CFG0_C0_MASK    (0x7ff << IPA_CSCC_CFG0_C0_SHIFT)
#define IPA_CSCC_CFG0_CONVMOD    (1 << 31)   /* YCbCr */
#define IPA_CSCC_CFG1_C4_SHIFT   (0)         /* Bits 0-10: Blue U/Cb */
#define IPA_CSCC_CFG1_C4_MASK    (0x7ff << IPA_CSCC_CFG1_C4_SHIFT)
#define IPA_CSCC_CFG1_C1_SHIFT   (16)        /* Bits 16-26: Red V/Cr */
#define IPA_CSCC_CFG1_C1_MASK    (0x7ff << IPA_CSCC_CFG1_C1_SHIFT)
#define IPA_CSCC_CFG2_C3_SHIFT   (0)         /* Bits 0-10: Green U/Cb */
#define IPA_CSCC_CFG2_C3_MASK    (0x7ff << IPA_CSCC_CFG2_C3_SHIFT)
#define IPA_CSCC_CFG2_C2_SHIFT   (16)        /* Bits 16-26: Green V/Cr */
#define IPA_CSCC_CFG2_C2_MASK    (0x7ff << IPA_CSCC_CFG2_C2_SHIFT)

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_IPA_H */
