/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_cmp.c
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
#include <inttypes.h>
#include <stdint.h>
#include <stdbool.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <nuttx/analog/comp.h>
#include <nuttx/analog/ioctl.h>

#include <arch/board/board.h>

#include "arm_internal.h"
#include "chip.h"
#include "gd32h7_cmp.h"
#include "gd32h7_gpio.h"
#include "hardware/gd32h7_cmp.h"
#include "hardware/gd32h7_exti.h"
#include "hardware/gd32h7_pinmap.h"
#include "hardware/gd32h7_rcu.h"

#ifdef CONFIG_GD32H7_CMP

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Time from the enable to a valid output.  The comparator itself starts in
 * a few microseconds, the VREFINT scaler takes longer; the examples of the
 * firmware library wait 1 ms after the enable.
 */

#define GD32_CMP_STARTUP_US  1000

/* Inverting inputs 0-3 are VREFINT / 4, / 2, * 3 / 4 and VREFINT: they
 * need the voltage scaler (SEN) and its resistor bridge (BEN).  The
 * scaler runs while any comparator sets these bits.
 */

#define GD32_CMP_INM_SCALER(inm)  ((inm) <= 3 ? (CMP_CS_SEN | CMP_CS_BEN) : 0)

/* Digital filter of the GD32H77x/78x */

#ifdef CONFIG_GD32H7_GD32H77X_78X
#  define GD32_CMP_DF(div, num) \
     (((uint32_t)(div) << CMP_CS_DFSCDIV_SHIFT) | \
      ((num) == 3 ? CMP_CS_DFSNUM : 0))
#else
#  define GD32_CMP_DF(div, num)  0
#endif

/* Value of CMPx_CS without the enable and the lock bits */

#define GD32_CMP_CS(inp, inm, hyst, mode, blank, pol) \
  (((uint32_t)(inp) << CMP_CS_PSEL_SHIFT) | \
   ((uint32_t)(inm) << CMP_CS_MSEL_SHIFT) | \
   ((uint32_t)(hyst) << CMP_CS_HST_SHIFT) | \
   ((uint32_t)(mode) << CMP_CS_M_SHIFT) | \
   ((uint32_t)(blank) << CMP_CS_BLK_SHIFT) | \
   ((pol) != 0 ? CMP_CS_PL : 0) | \
   GD32_CMP_INM_SCALER(inm))

/* CMP0 */

#ifdef CONFIG_GD32H7_CMP0
#  if CONFIG_GD32H7_CMP0_INP == 0
#    define GD32_CMP0_INP_PIN  GPIO_CMP0_IP0
#  else
#    define GD32_CMP0_INP_PIN  GPIO_CMP0_IP1
#  endif

#  if CONFIG_GD32H7_CMP0_INM == 6
#    define GD32_CMP0_INM_PIN  GPIO_CMP0_IM6
#  elif CONFIG_GD32H7_CMP0_INM == 7
#    define GD32_CMP0_INM_PIN  GPIO_CMP0_IM7
#  else
#    define GD32_CMP0_INM_PIN  0
#  endif

#  ifdef GPIO_CMP0_OUT
#    define GD32_CMP0_OUT_PIN  GPIO_CMP0_OUT
#  else
#    define GD32_CMP0_OUT_PIN  0
#  endif

#  ifdef CONFIG_GD32H7_GD32H77X_78X
#    define GD32_CMP0_DF \
       GD32_CMP_DF(CONFIG_GD32H7_CMP0_DFSCDIV, CONFIG_GD32H7_CMP0_DFSNUM)
#  else
#    define GD32_CMP0_DF  0
#  endif

#  define GD32_CMP0_CSVAL \
     (GD32_CMP_CS(CONFIG_GD32H7_CMP0_INP, CONFIG_GD32H7_CMP0_INM, \
                  CONFIG_GD32H7_CMP0_HYST, CONFIG_GD32H7_CMP0_MODE, \
                  CONFIG_GD32H7_CMP0_BLANK, CONFIG_GD32H7_CMP0_POL) | \
      GD32_CMP0_DF)
#endif

/* CMP1.  In window mode its non-inverting input is the one of CMP0. */

#ifdef CONFIG_GD32H7_CMP1
#  ifdef CONFIG_GD32H7_CMP_WINDOW
#    define GD32_CMP1_INP      0
#    define GD32_CMP1_INP_PIN  0
#    define GD32_CMP1_WNDEN    CMP_CS_WNDEN
#  else
#    define GD32_CMP1_INP      CONFIG_GD32H7_CMP1_INP
#    if CONFIG_GD32H7_CMP1_INP == 0
#      define GD32_CMP1_INP_PIN  GPIO_CMP1_IP0
#    else
#      define GD32_CMP1_INP_PIN  GPIO_CMP1_IP1
#    endif
#    define GD32_CMP1_WNDEN    0
#  endif

#  if CONFIG_GD32H7_CMP1_INM == 6
#    define GD32_CMP1_INM_PIN  GPIO_CMP1_IM6
#  elif CONFIG_GD32H7_CMP1_INM == 7
#    define GD32_CMP1_INM_PIN  GPIO_CMP1_IM7
#  else
#    define GD32_CMP1_INM_PIN  0
#  endif

#  ifdef GPIO_CMP1_OUT
#    define GD32_CMP1_OUT_PIN  GPIO_CMP1_OUT
#  else
#    define GD32_CMP1_OUT_PIN  0
#  endif

#  ifdef CONFIG_GD32H7_GD32H77X_78X
#    define GD32_CMP1_DF \
       GD32_CMP_DF(CONFIG_GD32H7_CMP1_DFSCDIV, CONFIG_GD32H7_CMP1_DFSNUM)
#  else
#    define GD32_CMP1_DF  0
#  endif

#  define GD32_CMP1_CSVAL \
     (GD32_CMP_CS(GD32_CMP1_INP, CONFIG_GD32H7_CMP1_INM, \
                  CONFIG_GD32H7_CMP1_HYST, CONFIG_GD32H7_CMP1_MODE, \
                  CONFIG_GD32H7_CMP1_BLANK, CONFIG_GD32H7_CMP1_POL) | \
      GD32_CMP1_DF | GD32_CMP1_WNDEN)
#endif

/* In window mode CMP1 compares the non-inverting input of CMP0, selected
 * by CMP0PSEL.
 */

#ifdef CONFIG_GD32H7_CMP_WINDOW
#  if CONFIG_GD32H7_CMP0_INP == 0
#    define GD32_CMP_WINDOW_PIN  GPIO_CMP0_IP0
#  else
#    define GD32_CMP_WINDOW_PIN  GPIO_CMP0_IP1
#  endif
#endif

#define GD32_CMP_NUNITS  2

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gd32_cmp_s
{
  FAR const struct comp_callback_s *cb; /* Upper half callback */
  uint32_t cs;                          /* CMPx_CS without EN and LK */
  uint32_t inp;                         /* Non-inverting input pin or 0 */
  uint32_t inm;                         /* Inverting input pin or 0 */
  uint32_t out;                         /* Output pin or 0 */
  uint8_t  cmp;                         /* 0 or 1 */
  bool     rising;                      /* Notify the rising edges */
  bool     falling;                     /* Notify the falling edges */
  bool     lock;                        /* Lock CMPx_CS once enabled */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int  gd32_cmp_bind(FAR struct comp_dev_s *dev,
                          FAR const struct comp_callback_s *callback);
static int  gd32_cmp_setup(FAR struct comp_dev_s *dev);
static void gd32_cmp_shutdown(FAR struct comp_dev_s *dev);
static int  gd32_cmp_read(FAR struct comp_dev_s *dev);
static int  gd32_cmp_ioctl(FAR struct comp_dev_s *dev, int cmd,
                           unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct comp_ops_s g_cmpops =
{
  .ao_bind     = gd32_cmp_bind,
  .ao_setup    = gd32_cmp_setup,
  .ao_shutdown = gd32_cmp_shutdown,
  .ao_read     = gd32_cmp_read,
  .ao_ioctl    = gd32_cmp_ioctl,
};

/* Shared output pin (CMP_MUX_OUT) of each bit of CMP_SR */

static const uint16_t g_cmp_muxpins[] =
{
  GPIO_CFG_PORT_A | GPIO_CFG_PIN(6),  GPIO_CFG_PORT_A | GPIO_CFG_PIN(8),
  GPIO_CFG_PORT_B | GPIO_CFG_PIN(12), GPIO_CFG_PORT_E | GPIO_CFG_PIN(6),
  GPIO_CFG_PORT_E | GPIO_CFG_PIN(15), GPIO_CFG_PORT_G | GPIO_CFG_PIN(2),
  GPIO_CFG_PORT_G | GPIO_CFG_PIN(3),  GPIO_CFG_PORT_G | GPIO_CFG_PIN(4),
  GPIO_CFG_PORT_K | GPIO_CFG_PIN(0),  GPIO_CFG_PORT_K | GPIO_CFG_PIN(1),
  GPIO_CFG_PORT_K | GPIO_CFG_PIN(2),
};

#ifdef CONFIG_GD32H7_CMP0
static struct gd32_cmp_s g_cmp0priv =
{
  .cs      = GD32_CMP0_CSVAL,
  .inp     = GD32_CMP0_INP_PIN,
  .inm     = GD32_CMP0_INM_PIN,
  .out     = GD32_CMP0_OUT_PIN,
  .cmp     = 0,
#ifdef CONFIG_GD32H7_CMP0_RISING
  .rising  = true,
#endif
#ifdef CONFIG_GD32H7_CMP0_FALLING
  .falling = true,
#endif
#ifdef CONFIG_GD32H7_CMP0_LOCK
  .lock    = true,
#endif
};

static struct comp_dev_s g_cmp0dev =
{
  .ad_ops  = &g_cmpops,
  .ad_priv = &g_cmp0priv,
};
#endif

#ifdef CONFIG_GD32H7_CMP1
static struct gd32_cmp_s g_cmp1priv =
{
  .cs      = GD32_CMP1_CSVAL,
  .inp     = GD32_CMP1_INP_PIN,
  .inm     = GD32_CMP1_INM_PIN,
  .out     = GD32_CMP1_OUT_PIN,
  .cmp     = 1,
#ifdef CONFIG_GD32H7_CMP1_RISING
  .rising  = true,
#endif
#ifdef CONFIG_GD32H7_CMP1_FALLING
  .falling = true,
#endif
#ifdef CONFIG_GD32H7_CMP1_LOCK
  .lock    = true,
#endif
};

static struct comp_dev_s g_cmp1dev =
{
  .ad_ops  = &g_cmpops,
  .ad_priv = &g_cmp1priv,
};
#endif

static FAR struct comp_dev_s * const g_cmpdevs[GD32_CMP_NUNITS] =
{
#ifdef CONFIG_GD32H7_CMP0
  &g_cmp0dev,
#else
  NULL,
#endif
#ifdef CONFIG_GD32H7_CMP1
  &g_cmp1dev,
#else
  NULL,
#endif
};

/* Number of comparators that use the shared interrupt */

static uint8_t g_cmp_irqusers;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_cmp_output
 *
 * Description:
 *   Return the output of a comparator, after the polarity and the
 *   blanking.
 *
 ****************************************************************************/

static inline int gd32_cmp_output(uint8_t cmp)
{
  return (getreg32(GD32H7_CMP_STAT) & CMP_STAT_CMPO(cmp)) != 0 ? 1 : 0;
}

/****************************************************************************
 * Name: gd32_cmp_muxbit
 *
 * Description:
 *   Return the bit of CMP_SR that gives the output pin to CMP0 or CMP1, or
 *   zero if the pin is a dedicated output of the comparator.
 *
 ****************************************************************************/

static uint32_t gd32_cmp_muxbit(uint32_t pinset)
{
  uint32_t portpin = pinset & (GPIO_CFG_PORT_MASK | GPIO_CFG_PIN_MASK);
  size_t i;

  for (i = 0; i < nitems(g_cmp_muxpins); i++)
    {
      if (g_cmp_muxpins[i] == portpin)
        {
          return 1 << i;
        }
    }

  return 0;
}

/****************************************************************************
 * Name: gd32_cmp_interrupt
 *
 * Description:
 *   Interrupt of the EXTI lines 20 (CMP0) and 21 (CMP1).  The NVIC vector
 *   is shared by both comparators.
 *
 ****************************************************************************/

static int gd32_cmp_interrupt(int irq, FAR void *context, FAR void *arg)
{
  FAR struct comp_dev_s *dev;
  FAR struct gd32_cmp_s *priv;
  uint32_t pending;
  int i;

  pending = getreg32(GD32H7_EXTI_PD(0)) & getreg32(GD32H7_EXTI_INTEN(0)) &
            (EXTI_LINE(GD32H7_EXTI_LINE_CMP0) |
             EXTI_LINE(GD32H7_EXTI_LINE_CMP1));

  /* Clear the flags first, so that an edge that arrives while the upper
   * half runs is not lost.
   */

  putreg32(pending, GD32H7_EXTI_PD(0));

  for (i = 0; i < GD32_CMP_NUNITS; i++)
    {
      dev = g_cmpdevs[i];
      if (dev == NULL ||
          (pending & EXTI_LINE(GD32H7_EXTI_LINE_CMP(i))) == 0)
        {
          continue;
        }

      priv = (FAR struct gd32_cmp_s *)dev->ad_priv;
      if (priv->cb != NULL && priv->cb->au_notify != NULL)
        {
          priv->cb->au_notify(dev, (uint8_t)gd32_cmp_output(i));
        }
    }

  return OK;
}

/****************************************************************************
 * Name: gd32_cmp_extiint
 *
 * Description:
 *   Enable or disable the EXTI interrupt of a comparator output.
 *
 ****************************************************************************/

static void gd32_cmp_extiint(FAR struct gd32_cmp_s *priv, bool enable)
{
  uint32_t line = EXTI_LINE(GD32H7_EXTI_LINE_CMP(priv->cmp));
  irqstate_t flags;

  flags = enter_critical_section();

  modifyreg32(GD32H7_EXTI_INTEN(0), line, 0);
  modifyreg32(GD32H7_EXTI_EVEN(0), line, 0);

  if (enable)
    {
      modifyreg32(GD32H7_EXTI_RTEN(0), line, priv->rising ? line : 0);
      modifyreg32(GD32H7_EXTI_FTEN(0), line, priv->falling ? line : 0);
      putreg32(line, GD32H7_EXTI_PD(0));
      modifyreg32(GD32H7_EXTI_INTEN(0), 0, line);

      if (g_cmp_irqusers++ == 0)
        {
          irq_attach(GD32H7_IRQ_CMP0_1, gd32_cmp_interrupt, NULL);
          up_enable_irq(GD32H7_IRQ_CMP0_1);
        }
    }
  else
    {
      modifyreg32(GD32H7_EXTI_RTEN(0), line, 0);
      modifyreg32(GD32H7_EXTI_FTEN(0), line, 0);
      putreg32(line, GD32H7_EXTI_PD(0));

      if (g_cmp_irqusers > 0 && --g_cmp_irqusers == 0)
        {
          up_disable_irq(GD32H7_IRQ_CMP0_1);
          irq_detach(GD32H7_IRQ_CMP0_1);
        }
    }

  leave_critical_section(flags);
}

/****************************************************************************
 * Name: gd32_cmp_bind
 *
 * Description:
 *   Bind the upper half callback, called on the output changes.
 *
 ****************************************************************************/

static int gd32_cmp_bind(FAR struct comp_dev_s *dev,
                         FAR const struct comp_callback_s *callback)
{
  FAR struct gd32_cmp_s *priv = (FAR struct gd32_cmp_s *)dev->ad_priv;

  DEBUGASSERT(priv != NULL);
  priv->cb = callback;
  return OK;
}

/****************************************************************************
 * Name: gd32_cmp_setup
 *
 * Description:
 *   Configure the input and output pins and the comparator, enable it and
 *   the interrupt of its output.  Called by the first open().
 *
 ****************************************************************************/

static int gd32_cmp_setup(FAR struct comp_dev_s *dev)
{
  FAR struct gd32_cmp_s *priv = (FAR struct gd32_cmp_s *)dev->ad_priv;
  uint32_t csaddr = GD32H7_CMP_CS(priv->cmp);
  uint32_t muxbit;
  bool interrupt = priv->rising || priv->falling;

  /* A locked comparator keeps the configuration of the first open() until
   * the next reset: only the interrupt is enabled again.
   */

  if ((getreg32(csaddr) & CMP_CS_LK) == 0)
    {
      /* The input pins must be in analog mode before they are selected */

      if (priv->inp != 0)
        {
          gd32_gpio_config(priv->inp);
        }

      if (priv->inm != 0)
        {
          gd32_gpio_config(priv->inm);
        }

#ifdef CONFIG_GD32H7_CMP_WINDOW
      if (priv->cmp == 1)
        {
          /* CMP1 compares the non-inverting input of CMP0 */

          gd32_gpio_config(GD32_CMP_WINDOW_PIN);
          if ((getreg32(GD32H7_CMP0_CS) & CMP_CS_LK) == 0)
            {
              modifyreg32(GD32H7_CMP0_CS, CMP_CS_PSEL_MASK,
                          (uint32_t)CONFIG_GD32H7_CMP0_INP <<
                          CMP_CS_PSEL_SHIFT);
            }
        }
#endif

      /* Configure with the comparator disabled, then enable it.  CMP1_CS
       * holds the window mode bit, which belongs to its configuration.
       */

      putreg32(priv->cs, csaddr);
      putreg32(priv->cs | CMP_CS_EN, csaddr);
      up_udelay(GD32_CMP_STARTUP_US);

      if (priv->out != 0)
        {
          /* A shared output pin goes to CMP0 or CMP1 through CMP_SR */

          muxbit = gd32_cmp_muxbit(priv->out);
          if (muxbit != 0)
            {
              modifyreg32(GD32H7_CMP_SR, muxbit,
                          priv->cmp == 1 ? muxbit : 0);
            }

          gd32_gpio_config(priv->out);
        }

      if (priv->lock)
        {
          modifyreg32(csaddr, 0, CMP_CS_LK);
        }
    }

  /* The NVIC interrupt of the comparator (CMPxINTEN) only follows the
   * rising edges of the output: use the EXTI line instead, which can
   * follow both edges.
   */

  putreg32(CMP_IFC_CMPIC(priv->cmp), GD32H7_CMP_IFC);

  if (interrupt)
    {
      gd32_cmp_extiint(priv, true);
    }

  ainfo("CMP%d: CS %08" PRIx32 " output %d\n", priv->cmp,
        getreg32(csaddr), gd32_cmp_output(priv->cmp));
  return OK;
}

/****************************************************************************
 * Name: gd32_cmp_shutdown
 *
 * Description:
 *   Disable the interrupt and the comparator.  Called by the last close().
 *   A locked comparator keeps running.
 *
 ****************************************************************************/

static void gd32_cmp_shutdown(FAR struct comp_dev_s *dev)
{
  FAR struct gd32_cmp_s *priv = (FAR struct gd32_cmp_s *)dev->ad_priv;
  uint32_t csaddr = GD32H7_CMP_CS(priv->cmp);

  if (priv->rising || priv->falling)
    {
      gd32_cmp_extiint(priv, false);
    }

  if ((getreg32(csaddr) & CMP_CS_LK) == 0)
    {
      /* Disable the comparator and release the scaler.  The scaler stops
       * when the other comparator does not use it either.
       */

      modifyreg32(csaddr, CMP_CS_EN | CMP_CS_SEN | CMP_CS_BEN, 0);
    }
}

/****************************************************************************
 * Name: gd32_cmp_read
 *
 * Description:
 *   Return the output of the comparator: 1 if the non-inverting input is
 *   above the inverting input (0 with the output inverted).
 *
 ****************************************************************************/

static int gd32_cmp_read(FAR struct comp_dev_s *dev)
{
  FAR struct gd32_cmp_s *priv = (FAR struct gd32_cmp_s *)dev->ad_priv;

  return gd32_cmp_output(priv->cmp);
}

/****************************************************************************
 * Name: gd32_cmp_ioctl
 *
 * Description:
 *   ANIOC_COMP_ENABLE and ANIOC_COMP_DISABLE.  A locked comparator cannot
 *   be disabled.
 *
 ****************************************************************************/

static int gd32_cmp_ioctl(FAR struct comp_dev_s *dev, int cmd,
                          unsigned long arg)
{
  FAR struct gd32_cmp_s *priv = (FAR struct gd32_cmp_s *)dev->ad_priv;
  uint32_t csaddr = GD32H7_CMP_CS(priv->cmp);
  uint32_t regval = getreg32(csaddr);

  switch (cmd)
    {
      case ANIOC_COMP_ENABLE:
        if ((regval & CMP_CS_EN) != 0)
          {
            return OK;
          }

        if ((regval & CMP_CS_LK) != 0)
          {
            return -EPERM;
          }

        modifyreg32(csaddr, 0, CMP_CS_EN);
        up_udelay(GD32_CMP_STARTUP_US);

        if (priv->lock)
          {
            modifyreg32(csaddr, 0, CMP_CS_LK);
          }

        return OK;

      case ANIOC_COMP_DISABLE:
        if ((regval & CMP_CS_LK) != 0)
          {
            return -EPERM;
          }

        modifyreg32(csaddr, CMP_CS_EN, 0);
        return OK;

      default:
        aerr("ERROR: Unknown cmd: %d\n", cmd);
        return -ENOTTY;
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_cmp_initialize
 *
 * Description:
 *   Return the comparator device of CMP0 or CMP1, to be registered with
 *   comp_register().
 *
 * Input Parameters:
 *   cmp - The comparator: 0 or 1
 *
 * Returned Value:
 *   The comparator device on success; NULL if the comparator is not
 *   enabled in the configuration.
 *
 ****************************************************************************/

FAR struct comp_dev_s *gd32_cmp_initialize(int cmp)
{
  FAR struct comp_dev_s *dev;

  if (cmp < 0 || cmp >= GD32_CMP_NUNITS || g_cmpdevs[cmp] == NULL)
    {
      aerr("ERROR: CMP%d is not enabled\n", cmp);
      return NULL;
    }

  dev = g_cmpdevs[cmp];

  /* The comparators run on PCLK4 */

  modifyreg32(GD32H7_RCU_APB4EN, 0, RCU_APB4EN_CMPEN);

  return dev;
}

#endif /* CONFIG_GD32H7_CMP */
