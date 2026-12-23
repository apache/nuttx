/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_tli.c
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

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/param.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <nuttx/arch.h>
#include <nuttx/debug.h>
#include <nuttx/irq.h>
#include <nuttx/semaphore.h>
#include <nuttx/video/fb.h>
#include <arch/board/board.h>

#include "arm_internal.h"
#include "hardware/gd32h7_memorymap.h"
#include "hardware/gd32h7_pinmap.h"
#include "hardware/gd32h7_rcu.h"
#include "hardware/gd32h7_tli.h"
#include "gd32h7_exmc.h"
#include "gd32h7_gpio.h"
#include "gd32h7_tli.h"

#ifdef CONFIG_GD32H7_TLI_IPA
#  include "gd32h7_ipa.h"
#endif

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The board.h file provides:
 *
 *   BOARD_PLL2_*              PLL2 settings.  CK_TLI = CK_PLL2R / PLL2RDIV
 *   BOARD_TLI_PLL2RDIV        RCU_CFG1.PLL2RDIV: 0 for /2, 1 for /4, 2 for
 *                             /8 and 3 for /16
 *   BOARD_TLI_WIDTH, HEIGHT   Size of the panel in pixels
 *   BOARD_TLI_HSYNC, HBP, HFP Horizontal timings in pixels
 *   BOARD_TLI_VSYNC, VBP, VFP Vertical timings in lines
 *   BOARD_TLI_POLARITY        TLI_CTL_{CLKPS,DEPS,VPPS,HPPS} bits
 *   BOARD_TLI_GPIOS           Comma separated list of the GPIO_TLI_* pins
 */

#define TLI_HSTART     (BOARD_TLI_HSYNC + BOARD_TLI_HBP)
#define TLI_HEND       (TLI_HSTART + BOARD_TLI_WIDTH)
#define TLI_HTOTAL     (TLI_HEND + BOARD_TLI_HFP)
#define TLI_VSTART     (BOARD_TLI_VSYNC + BOARD_TLI_VBP)
#define TLI_VEND       (TLI_VSTART + BOARD_TLI_HEIGHT)
#define TLI_VTOTAL     (TLI_VEND + BOARD_TLI_VFP)

#define TLI_REG(h, v)  (((h) << TLI_HALF_HIGH_SHIFT) | \
                        ((v) << TLI_HALF_LOW_SHIFT))

#ifdef CONFIG_GD32H7_TLI_FB_SDRAM
#  if CONFIG_GD32H7_TLI_FBBASE < GD32H7_SDRAM0_BASE || \
      CONFIG_GD32H7_TLI_FBBASE + GD32_TLI_FBSIZE > \
      GD32H7_SDRAM0_BASE + BOARD_SDRAM_SIZE
#    error "The framebuffer does not fit in the SDRAM"
#  endif
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gd32_tli_s
{
  struct fb_vtable_s vtable;    /* Must be the first member */
#ifdef CONFIG_FB_SYNC
  sem_t              vsync;     /* Posted at the end of the active area */
#endif
  uintptr_t          fbmem;     /* Address of the framebuffer */
  uint32_t           fifoerrs;  /* Number of FIFO underruns */
  uint32_t           buserrs;   /* Number of bus errors */
#ifdef CONFIG_GD32H7_TLI_IPA
  struct fb_area_s   sarea[GD32_TLI_NFRAMES]; /* FBIOSET_AREA of each frame */
#endif
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int gd32_tli_getvideoinfo(struct fb_vtable_s *vtable,
                                 struct fb_videoinfo_s *vinfo);
static int gd32_tli_getplaneinfo(struct fb_vtable_s *vtable, int planeno,
                                 struct fb_planeinfo_s *pinfo);
static int gd32_tli_pandisplay(struct fb_vtable_s *vtable,
                               struct fb_planeinfo_s *pinfo);
#ifdef CONFIG_FB_SYNC
static int gd32_tli_waitforvsync(struct fb_vtable_s *vtable);
#endif
#ifdef CONFIG_GD32H7_TLI_IPA
static int gd32_tli_getoverlayinfo(struct fb_vtable_s *vtable,
                                   int overlayno,
                                   struct fb_overlayinfo_s *oinfo);
static int gd32_tli_setcolor(struct fb_vtable_s *vtable,
                             const struct fb_overlayinfo_s *oinfo);
static int gd32_tli_setarea(struct fb_vtable_s *vtable,
                            const struct fb_overlayinfo_s *oinfo);
#  ifdef CONFIG_FB_OVERLAY_BLIT
static int gd32_tli_blit(struct fb_vtable_s *vtable,
                         const struct fb_overlayblit_s *blit);
static int gd32_tli_blend(struct fb_vtable_s *vtable,
                          const struct fb_overlayblend_s *blend);
#  endif
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const uint32_t g_tli_gpios[] =
{
  BOARD_TLI_GPIOS
};

static struct gd32_tli_s g_tli =
{
  .vtable =
  {
    .getvideoinfo = gd32_tli_getvideoinfo,
    .getplaneinfo = gd32_tli_getplaneinfo,
    .pandisplay   = gd32_tli_pandisplay,
#ifdef CONFIG_FB_SYNC
    .waitforvsync = gd32_tli_waitforvsync,
#endif
#ifdef CONFIG_GD32H7_TLI_IPA
    .getoverlayinfo = gd32_tli_getoverlayinfo,
    .setcolor       = gd32_tli_setcolor,
    .setarea        = gd32_tli_setarea,
#  ifdef CONFIG_FB_OVERLAY_BLIT
    .blit           = gd32_tli_blit,
    .blend          = gd32_tli_blend,
#  endif
#endif
  },
#ifdef CONFIG_FB_SYNC
  .vsync = SEM_INITIALIZER(0),
#endif
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_tli_interrupt
 *
 * Description:
 *   Frame events: the end of the active area (line mark) and the reload of
 *   the layer registers at the vertical blanking.
 *
 ****************************************************************************/

static int gd32_tli_interrupt(int irq, void *context, void *arg)
{
  struct gd32_tli_s *priv = arg;
  uint32_t flags = getreg32(GD32H7_TLI_INTF) & (TLI_INT_LM | TLI_INT_LCR);

  putreg32(flags, GD32H7_TLI_INTC);

  if ((flags & TLI_INT_LCR) != 0)
    {
      /* The frame given to gd32_tli_pandisplay() is now on the panel.  The
       * queue keeps it, and the frame that it replaced is free.  With one
       * frame there is nothing to keep.
       */

      if (GD32_TLI_NFRAMES == 1 ||
          fb_paninfo_count(&priv->vtable, FB_NO_OVERLAY) > 1)
        {
          fb_remove_paninfo(&priv->vtable, FB_NO_OVERLAY);
        }
    }

  if ((flags & TLI_INT_LM) != 0)
    {
#ifdef CONFIG_FB_SYNC
      int semcount;

      while (nxsem_get_value(&priv->vsync, &semcount) == OK && semcount < 0)
        {
          nxsem_post(&priv->vsync);
        }
#endif

      fb_notify_vsync(&priv->vtable);
    }

  return OK;
}

/****************************************************************************
 * Name: gd32_tli_error_interrupt
 *
 * Description:
 *   FIFO underrun or bus error.
 *
 ****************************************************************************/

static int gd32_tli_error_interrupt(int irq, void *context, void *arg)
{
  struct gd32_tli_s *priv = arg;
  uint32_t flags = getreg32(GD32H7_TLI_INTF) & (TLI_INT_FE | TLI_INT_TE);

  putreg32(flags, GD32H7_TLI_INTC);

  if ((flags & TLI_INT_FE) != 0)
    {
      priv->fifoerrs++;
    }

  if ((flags & TLI_INT_TE) != 0)
    {
      priv->buserrs++;
    }

  lcderr("ERROR: FIFO underruns: %" PRIu32 " bus errors: %" PRIu32 "\n",
         priv->fifoerrs, priv->buserrs);
  return OK;
}

/****************************************************************************
 * Name: gd32_tli_getvideoinfo
 ****************************************************************************/

static int gd32_tli_getvideoinfo(struct fb_vtable_s *vtable,
                                 struct fb_videoinfo_s *vinfo)
{
  DEBUGASSERT(vtable != NULL && vinfo != NULL);

  memset(vinfo, 0, sizeof(*vinfo));
  vinfo->fmt     = FB_FMT_RGB16_565;
  vinfo->xres    = BOARD_TLI_WIDTH;
  vinfo->yres    = BOARD_TLI_HEIGHT;
  vinfo->nplanes = 1;
#ifdef CONFIG_GD32H7_TLI_IPA
  vinfo->noverlays = GD32_TLI_NFRAMES;
#endif
  return OK;
}

/****************************************************************************
 * Name: gd32_tli_getplaneinfo
 ****************************************************************************/

static int gd32_tli_getplaneinfo(struct fb_vtable_s *vtable, int planeno,
                                 struct fb_planeinfo_s *pinfo)
{
  struct gd32_tli_s *priv = (struct gd32_tli_s *)vtable;

  DEBUGASSERT(vtable != NULL && pinfo != NULL);

  if (planeno != 0)
    {
      return -EINVAL;
    }

  memset(pinfo, 0, sizeof(*pinfo));
  pinfo->fbmem        = (void *)priv->fbmem;
  pinfo->fblen        = GD32_TLI_FBSIZE;
  pinfo->stride       = GD32_TLI_STRIDE;
  pinfo->bpp          = GD32_TLI_BPP;
  pinfo->xres_virtual = BOARD_TLI_WIDTH;
  pinfo->yres_virtual = BOARD_TLI_HEIGHT * GD32_TLI_NFRAMES;
  return OK;
}

/****************************************************************************
 * Name: gd32_tli_pandisplay
 *
 * Description:
 *   Show the frame that starts at the line yoffset from the next vertical
 *   blanking on.
 *
 ****************************************************************************/

static int gd32_tli_pandisplay(struct fb_vtable_s *vtable,
                               struct fb_planeinfo_s *pinfo)
{
  struct gd32_tli_s *priv = (struct gd32_tli_s *)vtable;

  DEBUGASSERT(vtable != NULL && pinfo != NULL);

  if (pinfo->yoffset > BOARD_TLI_HEIGHT * (GD32_TLI_NFRAMES - 1))
    {
      return -EINVAL;
    }

  putreg32(priv->fbmem + pinfo->yoffset * GD32_TLI_STRIDE,
           GD32H7_TLI_LFBADDR(0));
  putreg32(TLI_RL_FBR, GD32H7_TLI_RL);
  return OK;
}

/****************************************************************************
 * Name: gd32_tli_waitforvsync
 ****************************************************************************/

#ifdef CONFIG_FB_SYNC
static int gd32_tli_waitforvsync(struct fb_vtable_s *vtable)
{
  struct gd32_tli_s *priv = (struct gd32_tli_s *)vtable;

  return nxsem_wait(&priv->vsync);
}
#endif

/****************************************************************************
 * Name: gd32_tli_surface
 *
 * Description:
 *   The frame of an overlay as a surface for the IPA.  Overlay n is frame
 *   n of the framebuffer.
 *
 ****************************************************************************/

#ifdef CONFIG_GD32H7_TLI_IPA
static int gd32_tli_surface(struct gd32_tli_s *priv, int overlay,
                            struct gd32_ipa_surface_s *surface)
{
  if (overlay < 0 || overlay >= GD32_TLI_NFRAMES)
    {
      return -EINVAL;
    }

  surface->mem    = priv->fbmem + overlay * GD32_TLI_FRAMESIZE;
  surface->stride = GD32_TLI_STRIDE;
  surface->xres   = BOARD_TLI_WIDTH;
  surface->yres   = BOARD_TLI_HEIGHT;
  surface->fmt    = GD32_IPA_RGB565;
  return OK;
}

/****************************************************************************
 * Name: gd32_tli_getoverlayinfo
 ****************************************************************************/

static int gd32_tli_getoverlayinfo(struct fb_vtable_s *vtable,
                                   int overlayno,
                                   struct fb_overlayinfo_s *oinfo)
{
  struct gd32_tli_s *priv = (struct gd32_tli_s *)vtable;
  struct gd32_ipa_surface_s surface;

  DEBUGASSERT(vtable != NULL && oinfo != NULL);

  if (gd32_tli_surface(priv, overlayno, &surface) < 0)
    {
      return -EINVAL;
    }

  memset(oinfo, 0, sizeof(*oinfo));
  oinfo->fbmem        = (void *)surface.mem;
  oinfo->fblen        = GD32_TLI_FRAMESIZE;
  oinfo->stride       = GD32_TLI_STRIDE;
  oinfo->overlay      = overlayno;
  oinfo->bpp          = GD32_TLI_BPP;
  oinfo->xres         = BOARD_TLI_WIDTH;
  oinfo->yres         = BOARD_TLI_HEIGHT;
  oinfo->xres_virtual = BOARD_TLI_WIDTH;
  oinfo->yres_virtual = BOARD_TLI_HEIGHT;
  oinfo->sarea        = priv->sarea[overlayno];
  oinfo->accl         = FB_ACCL_COLOR | FB_ACCL_AREA;
#  ifdef CONFIG_FB_OVERLAY_BLIT
  oinfo->accl        |= FB_ACCL_BLIT | FB_ACCL_BLEND;
#  endif
  return OK;
}

/****************************************************************************
 * Name: gd32_tli_setarea
 *
 * Description:
 *   Select the area of an overlay that gd32_tli_setcolor() fills.
 *
 ****************************************************************************/

static int gd32_tli_setarea(struct fb_vtable_s *vtable,
                            const struct fb_overlayinfo_s *oinfo)
{
  struct gd32_tli_s *priv = (struct gd32_tli_s *)vtable;
  const struct fb_area_s *area = &oinfo->sarea;

  DEBUGASSERT(vtable != NULL && oinfo != NULL);

  if (oinfo->overlay >= GD32_TLI_NFRAMES ||
      (uint32_t)area->x + area->w > BOARD_TLI_WIDTH ||
      (uint32_t)area->y + area->h > BOARD_TLI_HEIGHT)
    {
      return -EINVAL;
    }

  priv->sarea[oinfo->overlay] = *area;
  return OK;
}

/****************************************************************************
 * Name: gd32_tli_setcolor
 *
 * Description:
 *   Fill the selected area of an overlay with oinfo->color (ARGB8888).
 *
 ****************************************************************************/

static int gd32_tli_setcolor(struct fb_vtable_s *vtable,
                             const struct fb_overlayinfo_s *oinfo)
{
  struct gd32_tli_s *priv = (struct gd32_tli_s *)vtable;
  struct gd32_ipa_surface_s surface;

  DEBUGASSERT(vtable != NULL && oinfo != NULL);

  if (gd32_tli_surface(priv, oinfo->overlay, &surface) < 0)
    {
      return -EINVAL;
    }

  return gd32_ipa_fill(&surface, &priv->sarea[oinfo->overlay],
                       oinfo->color);
}

/****************************************************************************
 * Name: gd32_tli_blit
 *
 * Description:
 *   Copy an area of an overlay into another, or elsewhere in the same one
 *   if the two areas do not overlap.  The size is the smaller of the two
 *   areas.
 *
 ****************************************************************************/

#  ifdef CONFIG_FB_OVERLAY_BLIT
static int gd32_tli_blit(struct fb_vtable_s *vtable,
                         const struct fb_overlayblit_s *blit)
{
  struct gd32_tli_s *priv = (struct gd32_tli_s *)vtable;
  const struct fb_area_s *darea = &blit->dest.area;
  struct gd32_ipa_surface_s dst;
  struct gd32_ipa_surface_s src;
  struct fb_area_s sarea;

  DEBUGASSERT(vtable != NULL && blit != NULL);

  if (gd32_tli_surface(priv, blit->dest.overlay, &dst) < 0 ||
      gd32_tli_surface(priv, blit->src.overlay, &src) < 0)
    {
      return -EINVAL;
    }

  sarea   = blit->src.area;
  sarea.w = MIN(sarea.w, darea->w);
  sarea.h = MIN(sarea.h, darea->h);

  if (blit->dest.overlay == blit->src.overlay &&
      darea->x < sarea.x + sarea.w && sarea.x < darea->x + sarea.w &&
      darea->y < sarea.y + sarea.h && sarea.y < darea->y + sarea.h)
    {
      return -EINVAL;
    }

  return gd32_ipa_blit(&dst, darea->x, darea->y, &src, &sarea);
}

/****************************************************************************
 * Name: gd32_tli_blend
 *
 * Description:
 *   Blend an area of a foreground overlay over an area of a background
 *   overlay into a destination overlay.  The size is the smallest of the
 *   three areas.
 *
 ****************************************************************************/

static int gd32_tli_blend(struct fb_vtable_s *vtable,
                          const struct fb_overlayblend_s *blend)
{
  struct gd32_tli_s *priv = (struct gd32_tli_s *)vtable;
  const struct fb_area_s *darea = &blend->dest.area;
  const struct fb_area_s *farea = &blend->foreground.area;
  struct gd32_ipa_surface_s dst;
  struct gd32_ipa_surface_s fg;
  struct gd32_ipa_surface_s bg;
  struct fb_area_s barea;

  DEBUGASSERT(vtable != NULL && blend != NULL);

  if (gd32_tli_surface(priv, blend->dest.overlay, &dst) < 0 ||
      gd32_tli_surface(priv, blend->foreground.overlay, &fg) < 0 ||
      gd32_tli_surface(priv, blend->background.overlay, &bg) < 0)
    {
      return -EINVAL;
    }

  barea   = blend->background.area;
  barea.w = MIN(barea.w, MIN(darea->w, farea->w));
  barea.h = MIN(barea.h, MIN(darea->h, farea->h));

  return gd32_ipa_blend(&dst, darea->x, darea->y, &fg, farea->x, farea->y,
                        0xff, &bg, &barea);
}
#  endif /* CONFIG_FB_OVERLAY_BLIT */
#endif /* CONFIG_GD32H7_TLI_IPA */

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_tli_initialize
 ****************************************************************************/

int gd32_tli_initialize(void)
{
  unsigned int i;
  int ret;

#ifdef CONFIG_GD32H7_TLI_FB_AXISRAM
  g_tli.fbmem = gd32_tli_axisram_fb();
  if (g_tli.fbmem == 0)
    {
      lcderr("ERROR: No AXI SRAM left for the framebuffer\n");
      return -ENOMEM;
    }
#else
  if (!gd32h7_sdram_ready())
    {
      lcderr("ERROR: No SDRAM for the framebuffer\n");
      return -ENODEV;
    }

  g_tli.fbmem = CONFIG_GD32H7_TLI_FBBASE;
#endif

  memset((void *)g_tli.fbmem, 0, GD32_TLI_FBSIZE);

#ifdef CONFIG_GD32H7_TLI_IPA
  ret = gd32_ipa_initialize();
  if (ret < 0)
    {
      return ret;
    }

  for (i = 0; i < GD32_TLI_NFRAMES; i++)
    {
      g_tli.sarea[i].x = 0;
      g_tli.sarea[i].y = 0;
      g_tli.sarea[i].w = BOARD_TLI_WIDTH;
      g_tli.sarea[i].h = BOARD_TLI_HEIGHT;
    }
#endif

  for (i = 0; i < nitems(g_tli_gpios); i++)
    {
      gd32_gpio_config(g_tli_gpios[i]);
    }

  /* Pixel clock, then enable and reset the TLI */

  modifyreg32(GD32H7_RCU_CFG1, RCU_CFG1_PLL2RDIV_MASK,
              BOARD_TLI_PLL2RDIV << RCU_CFG1_PLL2RDIV_SHIFT);
  modifyreg32(GD32H7_RCU_APB3EN, 0, RCU_APB3EN_TLIEN);
  modifyreg32(GD32H7_RCU_APB3RST, 0, RCU_APB3RST_TLIRST);
  modifyreg32(GD32H7_RCU_APB3RST, RCU_APB3RST_TLIRST, 0);

  /* Timings of the panel */

  putreg32(TLI_REG(BOARD_TLI_HSYNC - 1, BOARD_TLI_VSYNC - 1),
           GD32H7_TLI_SPSZ);
  putreg32(TLI_REG(TLI_HSTART - 1, TLI_VSTART - 1), GD32H7_TLI_BPSZ);
  putreg32(TLI_REG(TLI_HEND - 1, TLI_VEND - 1), GD32H7_TLI_ASZ);
  putreg32(TLI_REG(TLI_HTOTAL - 1, TLI_VTOTAL - 1), GD32H7_TLI_TSZ);
  putreg32(BOARD_TLI_POLARITY, GD32H7_TLI_CTL);
  putreg32(0, GD32H7_TLI_BGC);

  /* Layer 0 over the whole active area */

  putreg32(TLI_REG(TLI_HEND - 1, TLI_HSTART), GD32H7_TLI_LHPOS(0));
  putreg32(TLI_REG(TLI_VEND - 1, TLI_VSTART), GD32H7_TLI_LVPOS(0));
  putreg32(TLI_LPPF_RGB565, GD32H7_TLI_LPPF(0));
  putreg32(TLI_LSA_OPAQUE, GD32H7_TLI_LSA(0));
  putreg32(0, GD32H7_TLI_LDC(0));
  putreg32(TLI_LBLEND_PASA, GD32H7_TLI_LBLEND(0));
  putreg32(g_tli.fbmem, GD32H7_TLI_LFBADDR(0));
  putreg32((GD32_TLI_STRIDE << TLI_LFLLEN_STDOFF_SHIFT) |
           (GD32_TLI_STRIDE + TLI_LFLLEN_FLL_EXTRA), GD32H7_TLI_LFLLEN(0));
  putreg32(BOARD_TLI_HEIGHT, GD32H7_TLI_LFTLN(0));
  putreg32(TLI_LCTL_LEN, GD32H7_TLI_LCTL(0));
  putreg32(TLI_RL_RQR, GD32H7_TLI_RL);

  /* Interrupts.  The line mark is the first line after the active area */

  ret = irq_attach(GD32H7_IRQ_TLI, gd32_tli_interrupt, &g_tli);
  if (ret < 0)
    {
      return ret;
    }

  ret = irq_attach(GD32H7_IRQ_TLI_ER, gd32_tli_error_interrupt, &g_tli);
  if (ret < 0)
    {
      irq_detach(GD32H7_IRQ_TLI);
      return ret;
    }

  putreg32(TLI_VEND, GD32H7_TLI_LM);
  putreg32(TLI_INT_LM | TLI_INT_FE | TLI_INT_TE | TLI_INT_LCR,
           GD32H7_TLI_INTC);
  putreg32(TLI_INT_LM | TLI_INT_FE | TLI_INT_TE | TLI_INT_LCR,
           GD32H7_TLI_INTEN);

  up_enable_irq(GD32H7_IRQ_TLI);
  up_enable_irq(GD32H7_IRQ_TLI_ER);

  modifyreg32(GD32H7_TLI_CTL, 0, TLI_CTL_TLIEN);
  return OK;
}

/****************************************************************************
 * Name: gd32_tli_getvplane
 ****************************************************************************/

struct fb_vtable_s *gd32_tli_getvplane(int vplane)
{
  return vplane == 0 ? &g_tli.vtable : NULL;
}

/****************************************************************************
 * Name: gd32_tli_uninitialize
 ****************************************************************************/

void gd32_tli_uninitialize(void)
{
  up_disable_irq(GD32H7_IRQ_TLI);
  up_disable_irq(GD32H7_IRQ_TLI_ER);
  putreg32(0, GD32H7_TLI_INTEN);
  modifyreg32(GD32H7_TLI_CTL, TLI_CTL_TLIEN, 0);
  irq_detach(GD32H7_IRQ_TLI);
  irq_detach(GD32H7_IRQ_TLI_ER);
}
