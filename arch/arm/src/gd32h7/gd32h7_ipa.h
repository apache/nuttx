/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_ipa.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_IPA_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_IPA_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>

#include <nuttx/video/fb.h>

#include "hardware/gd32h7_ipa.h"

#ifndef __ASSEMBLY__

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Pixel formats of a surface: the direct formats that the IPA reads and
 * writes (IPA_PF_ARGB8888 to IPA_PF_ARGB4444).
 */

#define GD32_IPA_ARGB8888  IPA_PF_ARGB8888
#define GD32_IPA_RGB888    IPA_PF_RGB888
#define GD32_IPA_RGB565    IPA_PF_RGB565
#define GD32_IPA_ARGB1555  IPA_PF_ARGB1555
#define GD32_IPA_ARGB4444  IPA_PF_ARGB4444

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* An image in memory.  The IPA reaches the AXI SRAM, SRAM0/1, the EXMC
 * (SDRAM) and the flash, but not the ITCM or the DTCM.
 */

struct gd32_ipa_surface_s
{
  uintptr_t  mem;     /* Address of the pixel (0, 0) */
  uint32_t   stride;  /* Bytes from one line to the next */
  fb_coord_t xres;    /* Width in pixels */
  fb_coord_t yres;    /* Height in lines */
  uint8_t    fmt;     /* GD32_IPA_ARGB8888 ... GD32_IPA_ARGB4444 */
};

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_ipa_initialize
 *
 * Description:
 *   Enable and reset the IPA and attach its interrupt.  Calling it again
 *   does nothing.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int gd32_ipa_initialize(void);

/****************************************************************************
 * Name: gd32_ipa_uninitialize
 *
 * Description:
 *   Detach the interrupt and stop the clock of the IPA.
 *
 ****************************************************************************/

void gd32_ipa_uninitialize(void);

/****************************************************************************
 * Name: gd32_ipa_fill
 *
 * Description:
 *   Fill an area of a surface with a color.
 *
 * Input Parameters:
 *   dst  - The surface
 *   area - The area, inside the surface
 *   argb - The color, as ARGB8888
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure: -EINVAL for a
 *   bad area or format, -EFAULT for memory that the IPA cannot reach,
 *   -ETIMEDOUT if the IPA did not finish.
 *
 ****************************************************************************/

int gd32_ipa_fill(const struct gd32_ipa_surface_s *dst,
                  const struct fb_area_s *area, uint32_t argb);

/****************************************************************************
 * Name: gd32_ipa_blit
 *
 * Description:
 *   Copy an area of a surface to a position of another one, converting
 *   the pixel format if the two differ.  The surfaces must not overlap.
 *
 * Input Parameters:
 *   dst      - The destination surface
 *   dx, dy   - Position in dst of the first pixel
 *   src      - The source surface
 *   sarea    - The area of src to copy
 *
 * Returned Value:
 *   As gd32_ipa_fill().
 *
 ****************************************************************************/

int gd32_ipa_blit(const struct gd32_ipa_surface_s *dst,
                  fb_coord_t dx, fb_coord_t dy,
                  const struct gd32_ipa_surface_s *src,
                  const struct fb_area_s *sarea);

/****************************************************************************
 * Name: gd32_ipa_blend
 *
 * Description:
 *   Blend an area of a foreground surface over an area of a background
 *   surface, of the same size, and write the result to a destination
 *   surface.  The alpha of each foreground pixel is multiplied by alpha /
 *   255; the formats without alpha count as opaque.  The destination may
 *   be the background, at the same position.
 *
 * Input Parameters:
 *   dst      - The destination surface
 *   dx, dy   - Position in dst of the first pixel
 *   fg       - The foreground surface
 *   fx, fy   - Position in fg of the first pixel
 *   alpha    - Global alpha of the foreground, 255 for none
 *   bg       - The background surface
 *   barea    - The area of bg, which gives the size
 *
 * Returned Value:
 *   As gd32_ipa_fill().
 *
 ****************************************************************************/

int gd32_ipa_blend(const struct gd32_ipa_surface_s *dst,
                   fb_coord_t dx, fb_coord_t dy,
                   const struct gd32_ipa_surface_s *fg,
                   fb_coord_t fx, fb_coord_t fy, uint8_t alpha,
                   const struct gd32_ipa_surface_s *bg,
                   const struct fb_area_s *barea);

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_IPA_H */
