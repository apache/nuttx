/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_tli.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_TLI_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_TLI_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>

#include <nuttx/video/fb.h>
#include <arch/board/board.h>

#include "hardware/gd32h7_tli.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Framebuffer: RGB565, one or two frames one after the other */

#define GD32_TLI_BPP        16
#define GD32_TLI_STRIDE     (BOARD_TLI_WIDTH * GD32_TLI_BPP / 8)
#define GD32_TLI_FRAMESIZE  (GD32_TLI_STRIDE * BOARD_TLI_HEIGHT)

#ifdef CONFIG_GD32H7_TLI_DOUBLE_BUFFER
#  define GD32_TLI_NFRAMES  2
#else
#  define GD32_TLI_NFRAMES  1
#endif

#define GD32_TLI_FBSIZE     (GD32_TLI_FRAMESIZE * GD32_TLI_NFRAMES)

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef CONFIG_GD32H7_TLI

/****************************************************************************
 * Name: gd32_tli_initialize
 *
 * Description:
 *   Clear the framebuffer, configure the TFT LCD interface (TLI) with one
 *   RGB565 layer of the size of the panel and start it.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int gd32_tli_initialize(void);

/****************************************************************************
 * Name: gd32_tli_getvplane
 *
 * Description:
 *   Return the framebuffer object of a video plane; NULL if there is no
 *   such plane.
 *
 ****************************************************************************/

struct fb_vtable_s *gd32_tli_getvplane(int vplane);

/****************************************************************************
 * Name: gd32_tli_uninitialize
 *
 * Description:
 *   Stop the TLI.
 *
 ****************************************************************************/

void gd32_tli_uninitialize(void);

/****************************************************************************
 * Name: gd32_tli_axisram_fb
 *
 * Description:
 *   Return the address of the framebuffer that up_allocate_heap() reserved
 *   at the end of the AXI SRAM; zero if it did not fit.
 *
 ****************************************************************************/

#ifdef CONFIG_GD32H7_TLI_FB_AXISRAM
uintptr_t gd32_tli_axisram_fb(void);
#endif

#endif /* CONFIG_GD32H7_TLI */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_TLI_H */
