/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_ipa.c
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

/* The IPA (image processing accelerator) fills, copies with or without a
 * pixel format conversion, and blends images in memory.  Each operation
 * runs to the end before the call returns: the caller sleeps until the
 * full transfer finish interrupt.  One operation runs at a time.
 *
 * The IPA is an AXI master and does not see the D-cache: the sources are
 * cleaned before the transfer, and the destination is cleaned and
 * invalidated before it and invalidated after it.  It reaches the AXI
 * SRAM, SRAM0/1, the EXMC and the flash, but not the TCMs.
 *
 * Not supported: the indirect formats (L8, AL44, AL88, L4) and their LUTs,
 * A8 and A4, the YUV formats, scaling, rotation, the line mark and the
 * BGR destination formats of the GD32H77x/78x.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stdint.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/arch.h>
#include <nuttx/cache.h>
#include <nuttx/clock.h>
#include <nuttx/irq.h>
#include <nuttx/mutex.h>
#include <nuttx/semaphore.h>

#include "arm_internal.h"
#include "chip.h"
#include "gd32h7_ipa.h"
#include "hardware/gd32h7_rcu.h"

#ifdef CONFIG_GD32H7_IPA

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Longest time that one operation may take.  A fill of 1024x600 ARGB8888
 * pixels in the SDRAM takes a few milliseconds.
 */

#define GD32_IPA_TIMEOUTMS   1000

/* Limits of the IMS and line offset fields */

#define GD32_IPA_MAXWIDTH    (IPA_IMS_WIDTH_MASK >> IPA_IMS_WIDTH_SHIFT)
#define GD32_IPA_MAXHEIGHT   (IPA_IMS_HEIGHT_MASK >> IPA_IMS_HEIGHT_SHIFT)
#define GD32_IPA_MAXLOFF     (IPA_DLOFF_DLOFF_MASK >> IPA_DLOFF_DLOFF_SHIFT)

/* Address space of each TCM, which the IPA cannot reach */

#define GD32_IPA_TCMSPAN     0x00100000

#define GD32_IPA_INTS        (IPA_CTL_TAEIE | IPA_CTL_FTFIE | IPA_CTL_WCFIE)
#define GD32_IPA_FLAGS       (IPA_INTF_TAEIF | IPA_INTF_FTFIF | \
                              IPA_INTF_TLMIF | IPA_INTF_LACIF | \
                              IPA_INTF_LLFIF | IPA_INTF_WCFIF)

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* An area of a surface, checked and placed in memory */

struct gd32_ipa_span_s
{
  uintptr_t addr;   /* Address of the first pixel */
  size_t    len;    /* Bytes from the first pixel to past the last one */
  uint32_t  loff;   /* Pixels skipped at the end of each line */
};

struct gd32_ipa_s
{
  bool          initialized;
  mutex_t       lock;          /* One operation at a time */
  sem_t         done;          /* Posted by the interrupt */
  volatile int  result;        /* Result of the last operation */
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* Bytes per pixel of the formats of a surface */

static const uint8_t g_ipa_bpp[] =
{
  4, /* ARGB8888 */
  3, /* RGB888 */
  2, /* RGB565 */
  2, /* ARGB1555 */
  2  /* ARGB4444 */
};

static struct gd32_ipa_s g_ipa =
{
  .lock = NXMUTEX_INITIALIZER,
  .done = SEM_INITIALIZER(0),
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_ipa_interrupt
 *
 * Description:
 *   End of a transfer: finished, access error or wrong configuration.
 *
 ****************************************************************************/

static int gd32_ipa_interrupt(int irq, void *context, void *arg)
{
  uint32_t intf = getreg32(GD32H7_IPA_INTF) & GD32_IPA_FLAGS;

  putreg32(intf, GD32H7_IPA_INTC);

  if ((intf & (IPA_INTF_TAEIF | IPA_INTF_FTFIF | IPA_INTF_WCFIF)) == 0)
    {
      return OK;
    }

  if ((intf & IPA_INTF_WCFIF) != 0)
    {
      g_ipa.result = -EINVAL;
    }
  else if ((intf & IPA_INTF_TAEIF) != 0)
    {
      g_ipa.result = -EFAULT;
    }
  else
    {
      g_ipa.result = OK;
    }

  modifyreg32(GD32H7_IPA_CTL, GD32_IPA_INTS, 0);
  nxsem_post(&g_ipa.done);
  return OK;
}

/****************************************************************************
 * Name: gd32_ipa_reachable
 *
 * Description:
 *   True if the IPA can read and write the memory from addr to addr +
 *   size: anywhere but in the TCMs.
 *
 ****************************************************************************/

static bool gd32_ipa_reachable(uintptr_t addr, size_t size)
{
  uintptr_t end = addr + size;

  if (size == 0 || end < addr)
    {
      return false;
    }

  return !(addr < GD32H7_ITCM_BASE + GD32_IPA_TCMSPAN ||
           (end > GD32H7_DTCM_BASE &&
            addr < GD32H7_DTCM_BASE + GD32_IPA_TCMSPAN));
}

/****************************************************************************
 * Name: gd32_ipa_span
 *
 * Description:
 *   Check that the area (x, y, w, h) is inside the surface and meets the
 *   alignment rules of the IPA (user manual, 35.5.11), and place it in
 *   memory.
 *
 ****************************************************************************/

static int gd32_ipa_span(const struct gd32_ipa_surface_s *s,
                         fb_coord_t x, fb_coord_t y,
                         fb_coord_t w, fb_coord_t h,
                         struct gd32_ipa_span_s *span)
{
  uint32_t bpp;
  uint32_t pitch;

  if (s == NULL || s->fmt > IPA_PF_ARGB4444)
    {
      return -EINVAL;
    }

  bpp = g_ipa_bpp[s->fmt];
  if (w == 0 || h == 0 || w > GD32_IPA_MAXWIDTH || h > GD32_IPA_MAXHEIGHT ||
      (uint32_t)x + w > s->xres || (uint32_t)y + h > s->yres ||
      s->stride % bpp != 0)
    {
      return -EINVAL;
    }

  pitch = s->stride / bpp;
  if (pitch < s->xres || pitch - w > GD32_IPA_MAXLOFF)
    {
      return -EINVAL;
    }

  span->addr = s->mem + (uintptr_t)y * s->stride + (uintptr_t)x * bpp;
  span->len  = (size_t)(h - 1) * s->stride + (size_t)w * bpp;
  span->loff = pitch - w;

  /* ARGB8888 on 32 bits, the 16-bit formats on 16 bits */

  if ((bpp == 4 && (span->addr & 3) != 0) ||
      (bpp == 2 && (span->addr & 1) != 0))
    {
      return -EINVAL;
    }

  return gd32_ipa_reachable(span->addr, span->len) ? OK : -EFAULT;
}

/****************************************************************************
 * Name: gd32_ipa_dpv
 *
 * Description:
 *   An ARGB8888 color in the destination format, for IPA_DPV (user manual,
 *   Table 35-7).  The low bits are dropped, as the IPA does.
 *
 ****************************************************************************/

static uint32_t gd32_ipa_dpv(uint8_t fmt, uint32_t argb)
{
  uint32_t a = (argb >> 24) & 0xff;
  uint32_t r = (argb >> 16) & 0xff;
  uint32_t g = (argb >> 8) & 0xff;
  uint32_t b = argb & 0xff;

  switch (fmt)
    {
      case IPA_PF_ARGB8888:
        return argb;

      case IPA_PF_RGB888:
        return argb & 0x00ffffff;

      case IPA_PF_RGB565:
        return ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3);

      case IPA_PF_ARGB1555:
        return ((a >> 7) << 15) | ((r >> 3) << 10) | ((g >> 3) << 5) |
               (b >> 3);

      default:
        return ((a >> 4) << 12) | ((r >> 4) << 8) | ((g >> 4) << 4) |
               (b >> 4);
    }
}

/****************************************************************************
 * Name: gd32_ipa_dest
 *
 * Description:
 *   Program the destination and the size of the image, without scaling or
 *   rotation.
 *
 ****************************************************************************/

static void gd32_ipa_dest(const struct gd32_ipa_span_s *span, uint8_t fmt,
                          fb_coord_t w, fb_coord_t h)
{
  uint32_t size = ((uint32_t)w << IPA_IMS_WIDTH_SHIFT) |
                  ((uint32_t)h << IPA_IMS_HEIGHT_SHIFT);

  putreg32((uint32_t)fmt << IPA_DPCTL_DPF_SHIFT, GD32H7_IPA_DPCTL);
  putreg32(span->addr, GD32H7_IPA_DMADDR);
  putreg32(span->loff, GD32H7_IPA_DLOFF);
  putreg32(size, GD32H7_IPA_IMS);
  putreg32(size, GD32H7_IPA_DIMS);
  putreg32((IPA_BSCTL_SCALE_1 << IPA_BSCTL_XSCALE_SHIFT) |
           (IPA_BSCTL_SCALE_1 << IPA_BSCTL_YSCALE_SHIFT), GD32H7_IPA_BSCTL);
  putreg32(0, GD32H7_IPA_LM);
}

/****************************************************************************
 * Name: gd32_ipa_run
 *
 * Description:
 *   Start the transfer in the mode pfcm and wait for its end.  The
 *   destination span is cleaned and invalidated in the D-cache before, and
 *   invalidated after.
 *
 ****************************************************************************/

static int gd32_ipa_run(uint32_t pfcm, const struct gd32_ipa_span_s *dst)
{
  int ret;
  int i;

  up_flush_dcache(dst->addr, dst->addr + dst->len);

  putreg32(GD32_IPA_FLAGS, GD32H7_IPA_INTC);
  g_ipa.result = -EIO;
  putreg32(pfcm | GD32_IPA_INTS, GD32H7_IPA_CTL);
  putreg32(pfcm | GD32_IPA_INTS | IPA_CTL_TEN, GD32H7_IPA_CTL);

  ret = nxsem_tickwait_uninterruptible(&g_ipa.done,
                                       MSEC2TICK(GD32_IPA_TIMEOUTMS));
  if (ret < 0)
    {
      /* Stop the transfer: TEN clears at once (user manual, 35.5.10) */

      putreg32(pfcm | IPA_CTL_TST, GD32H7_IPA_CTL);
      for (i = 0;
           i < 100 && (getreg32(GD32H7_IPA_CTL) & IPA_CTL_TEN) != 0;
           i++)
        {
          up_udelay(1);
        }

      putreg32(0, GD32H7_IPA_CTL);
      putreg32(GD32_IPA_FLAGS, GD32H7_IPA_INTC);
      nxsem_reset(&g_ipa.done, 0);
      lcderr("ERROR: IPA timeout, INTF 0x%08" PRIx32 "\n",
             getreg32(GD32H7_IPA_INTF));
    }
  else
    {
      ret = g_ipa.result;
    }

  up_invalidate_dcache(dst->addr, dst->addr + dst->len);
  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_ipa_initialize
 ****************************************************************************/

int gd32_ipa_initialize(void)
{
  int ret;

  if (g_ipa.initialized)
    {
      return OK;
    }

  modifyreg32(GD32H7_RCU_AHB3EN, 0, RCU_AHB3EN_IPAEN);
  modifyreg32(GD32H7_RCU_AHB3RST, 0, RCU_AHB3RST_IPARST);
  modifyreg32(GD32H7_RCU_AHB3RST, RCU_AHB3RST_IPARST, 0);

  ret = irq_attach(GD32H7_IRQ_IPA, gd32_ipa_interrupt, NULL);
  if (ret < 0)
    {
      modifyreg32(GD32H7_RCU_AHB3EN, RCU_AHB3EN_IPAEN, 0);
      return ret;
    }

  up_enable_irq(GD32H7_IRQ_IPA);
  g_ipa.initialized = true;
  return OK;
}

/****************************************************************************
 * Name: gd32_ipa_uninitialize
 ****************************************************************************/

void gd32_ipa_uninitialize(void)
{
  if (!g_ipa.initialized)
    {
      return;
    }

  up_disable_irq(GD32H7_IRQ_IPA);
  irq_detach(GD32H7_IRQ_IPA);
  modifyreg32(GD32H7_RCU_AHB3EN, RCU_AHB3EN_IPAEN, 0);
  g_ipa.initialized = false;
}

/****************************************************************************
 * Name: gd32_ipa_fill
 ****************************************************************************/

int gd32_ipa_fill(const struct gd32_ipa_surface_s *dst,
                  const struct fb_area_s *area, uint32_t argb)
{
  struct gd32_ipa_span_s dspan;
  int ret;

  if (!g_ipa.initialized)
    {
      return -ENODEV;
    }

  if (area == NULL)
    {
      return -EINVAL;
    }

  ret = gd32_ipa_span(dst, area->x, area->y, area->w, area->h, &dspan);
  if (ret < 0)
    {
      return ret;
    }

  ret = nxmutex_lock(&g_ipa.lock);
  if (ret < 0)
    {
      return ret;
    }

  gd32_ipa_dest(&dspan, dst->fmt, area->w, area->h);
  putreg32(gd32_ipa_dpv(dst->fmt, argb), GD32H7_IPA_DPV);
  ret = gd32_ipa_run(IPA_CTL_PFCM_FILL, &dspan);

  nxmutex_unlock(&g_ipa.lock);
  return ret;
}

/****************************************************************************
 * Name: gd32_ipa_blit
 ****************************************************************************/

int gd32_ipa_blit(const struct gd32_ipa_surface_s *dst,
                  fb_coord_t dx, fb_coord_t dy,
                  const struct gd32_ipa_surface_s *src,
                  const struct fb_area_s *sarea)
{
  struct gd32_ipa_span_s dspan;
  struct gd32_ipa_span_s sspan;
  uint32_t pfcm;
  int ret;

  if (!g_ipa.initialized)
    {
      return -ENODEV;
    }

  if (sarea == NULL)
    {
      return -EINVAL;
    }

  ret = gd32_ipa_span(src, sarea->x, sarea->y, sarea->w, sarea->h,
                      &sspan);
  if (ret == OK)
    {
      ret = gd32_ipa_span(dst, dx, dy, sarea->w, sarea->h, &dspan);
    }

  if (ret < 0)
    {
      return ret;
    }

  /* The same format is a plain copy; FPF then gives the pixel size of
   * both images.
   */

  pfcm = dst->fmt == src->fmt ? IPA_CTL_PFCM_COPY : IPA_CTL_PFCM_CONVERT;

  ret = nxmutex_lock(&g_ipa.lock);
  if (ret < 0)
    {
      return ret;
    }

  gd32_ipa_dest(&dspan, dst->fmt, sarea->w, sarea->h);
  putreg32(sspan.addr, GD32H7_IPA_FMADDR);
  putreg32(sspan.loff, GD32H7_IPA_FLOFF);
  putreg32(((uint32_t)src->fmt << IPA_FPCTL_FPF_SHIFT) |
           IPA_FPCTL_FAVCA_NONE | IPA_FPCTL_FPDAV_MASK, GD32H7_IPA_FPCTL);

  up_clean_dcache(sspan.addr, sspan.addr + sspan.len);
  ret = gd32_ipa_run(pfcm, &dspan);

  nxmutex_unlock(&g_ipa.lock);
  return ret;
}

/****************************************************************************
 * Name: gd32_ipa_blend
 ****************************************************************************/

int gd32_ipa_blend(const struct gd32_ipa_surface_s *dst,
                   fb_coord_t dx, fb_coord_t dy,
                   const struct gd32_ipa_surface_s *fg,
                   fb_coord_t fx, fb_coord_t fy, uint8_t alpha,
                   const struct gd32_ipa_surface_s *bg,
                   const struct fb_area_s *barea)
{
  struct gd32_ipa_span_s dspan;
  struct gd32_ipa_span_s fspan;
  struct gd32_ipa_span_s bspan;
  int ret;

  if (!g_ipa.initialized)
    {
      return -ENODEV;
    }

  if (barea == NULL)
    {
      return -EINVAL;
    }

  ret = gd32_ipa_span(bg, barea->x, barea->y, barea->w, barea->h, &bspan);
  if (ret == OK)
    {
      ret = gd32_ipa_span(fg, fx, fy, barea->w, barea->h, &fspan);
    }

  if (ret == OK)
    {
      ret = gd32_ipa_span(dst, dx, dy, barea->w, barea->h, &dspan);
    }

  if (ret < 0)
    {
      return ret;
    }

  ret = nxmutex_lock(&g_ipa.lock);
  if (ret < 0)
    {
      return ret;
    }

  gd32_ipa_dest(&dspan, dst->fmt, barea->w, barea->h);

  /* Foreground alpha: the alpha of the pixel times alpha / 255 */

  putreg32(fspan.addr, GD32H7_IPA_FMADDR);
  putreg32(fspan.loff, GD32H7_IPA_FLOFF);
  putreg32(((uint32_t)fg->fmt << IPA_FPCTL_FPF_SHIFT) |
           IPA_FPCTL_FAVCA_MULT |
           ((uint32_t)alpha << IPA_FPCTL_FPDAV_SHIFT), GD32H7_IPA_FPCTL);

  putreg32(bspan.addr, GD32H7_IPA_BMADDR);
  putreg32(bspan.loff, GD32H7_IPA_BLOFF);
  putreg32(((uint32_t)bg->fmt << IPA_BPCTL_BPF_SHIFT) |
           IPA_BPCTL_BAVCA_NONE | IPA_BPCTL_BPDAV_MASK, GD32H7_IPA_BPCTL);

  up_clean_dcache(fspan.addr, fspan.addr + fspan.len);
  up_clean_dcache(bspan.addr, bspan.addr + bspan.len);
  ret = gd32_ipa_run(IPA_CTL_PFCM_BLEND, &dspan);

  nxmutex_unlock(&g_ipa.lock);
  return ret;
}

#endif /* CONFIG_GD32H7_IPA */
