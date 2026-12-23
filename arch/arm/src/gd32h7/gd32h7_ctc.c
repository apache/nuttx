/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_ctc.c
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

#include <stdbool.h>
#include <stdint.h>
#include <poll.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/fs/fs.h>
#include <nuttx/mutex.h>
#include <nuttx/semaphore.h>

#include <arch/board/board.h>
#include <arch/chip/ctc.h>

#include "arm_internal.h"
#include "gd32h7_gpio.h"
#include "hardware/gd32h7_ctc.h"
#include "hardware/gd32h7_rcu.h"
#include "gd32h7_ctc.h"

#ifdef CONFIG_GD32H7_CTC

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define CTC_NPOLLWAITERS     2

/* The trimmed clock */

#define CTC_IRC48M_FREQ      48000000

/* Status bits reported as events */

#define CTC_STAT_EVENTS      (CTC_STAT_CKOKIF | CTC_STAT_CKWARNIF | \
                              CTC_STAT_ERRIF | CTC_STAT_EREFIF | \
                              CTC_STAT_CKERR | CTC_STAT_REFMISS | \
                              CTC_STAT_TRIMERR)

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gd32h7_ctc_s
{
  mutex_t          lock;       /* Serializes the commands */
  sem_t            waitsem;    /* Wakes CTCIOC_WAIT */
  uint32_t         events;     /* Events seen since the last read */
  uint32_t         intmask;    /* Interrupts enabled while running */
  int              nwaiters;   /* Threads in CTCIOC_WAIT */
  bool             init;       /* Clock on, interrupt attached */
  struct pollfd_s *fds[CTC_NPOLLWAITERS];
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int gd32h7_ctc_ioctl(struct file *filep, int cmd, unsigned long arg);
static int gd32h7_ctc_poll(struct file *filep, struct pollfd_s *fds,
                           bool setup);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct gd32h7_ctc_s g_ctc =
{
  .lock    = NXMUTEX_INITIALIZER,
  .waitsem = SEM_INITIALIZER(0),
};

static const struct file_operations g_ctc_fops =
{
  .ioctl = gd32h7_ctc_ioctl,
  .poll  = gd32h7_ctc_poll,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32h7_ctc_interrupt
 ****************************************************************************/

static int gd32h7_ctc_interrupt(int irq, void *context, void *arg)
{
  struct gd32h7_ctc_s *priv = arg;
  uint32_t stat;

  stat = getreg32(GD32H7_CTC_STAT);
  putreg32(stat & CTC_CTL0_INTMASK, GD32H7_CTC_INTC);

  priv->events |= stat & CTC_STAT_EVENTS;

  while (priv->nwaiters > 0)
    {
      priv->nwaiters--;
      nxsem_post(&priv->waitsem);
    }

  poll_notify(priv->fds, CTC_NPOLLWAITERS, POLLIN);
  return OK;
}

/****************************************************************************
 * Name: gd32h7_ctc_readstatus
 *
 * Description:
 *   Fill in the status and clear the events seen.
 *
 ****************************************************************************/

static void gd32h7_ctc_readstatus(struct gd32h7_ctc_s *priv,
                                  struct ctc_status_s *status)
{
  irqstate_t flags;
  uint32_t ctl0;
  uint32_t stat;

  flags = enter_critical_section();
  ctl0 = getreg32(GD32H7_CTC_CTL0);
  stat = getreg32(GD32H7_CTC_STAT);

  /* Flags of events that do not interrupt are read here */

  putreg32(stat & CTC_CTL0_INTMASK & ~priv->intmask, GD32H7_CTC_INTC);
  status->events = priv->events | (stat & CTC_STAT_EVENTS);
  priv->events = 0;
  leave_critical_section(flags);

  status->trim   = (ctl0 & CTC_CTL0_TRIMVALUE_MASK) >>
                   CTC_CTL0_TRIMVALUE_SHIFT;
  status->down   = (stat & CTC_STAT_REFDIR) != 0;
  status->refcap = (stat & CTC_STAT_REFCAP_MASK) >> CTC_STAT_REFCAP_SHIFT;
}

/****************************************************************************
 * Name: gd32h7_ctc_configure
 ****************************************************************************/

static int gd32h7_ctc_configure(struct gd32h7_ctc_s *priv,
                                const struct ctc_config_s *cfg)
{
  uint32_t reload;
  uint32_t limit;
  uint32_t fref;
  uint32_t regval;

  if (cfg == NULL || cfg->prescaler > CTC_PSC_MAX ||
      (cfg->refsel != CTC_REFSEL_GPIO && cfg->refsel != CTC_REFSEL_LXTAL) ||
      (cfg->events & ~CTC_CTL0_INTMASK) != 0)
    {
      return -EINVAL;
    }

  if ((getreg32(GD32H7_CTC_CTL0) & CTC_CTL0_CNTEN) != 0)
    {
      return -EBUSY;
    }

  reload = cfg->reload;
  limit  = cfg->limit;
  if (cfg->reffreq != 0)
    {
      /* One reference period in IRC48M cycles, and a limit of half a trim
       * step (57 kHz, 0.12 %) of it.
       */

      fref = cfg->reffreq >> cfg->prescaler;
      if (fref == 0)
        {
          return -EINVAL;
        }

      reload = (CTC_IRC48M_FREQ + fref / 2) / fref;
      limit  = (reload * 6 + 5000) / 10000;
      reload--;
      if (limit == 0)
        {
          limit = 1;
        }
    }

  if (reload == 0 || reload > 0xffff || limit == 0 || limit > 0xff)
    {
      return -ERANGE;
    }

#ifdef GPIO_CTC_SYNC
  if (cfg->refsel == CTC_REFSEL_GPIO)
    {
      gd32_gpio_config(GPIO_CTC_SYNC);
    }
#endif

  regval = (reload << CTC_CTL1_RLVALUE_SHIFT) |
           (limit << CTC_CTL1_CKLIM_SHIFT) |
           ((uint32_t)cfg->prescaler << CTC_CTL1_REFPSC_SHIFT) |
           ((uint32_t)cfg->refsel << CTC_CTL1_REFSEL_SHIFT);
  if (cfg->falling)
    {
      regval |= CTC_CTL1_REFPOL;
    }

  putreg32(regval, GD32H7_CTC_CTL1);
  modifyreg32(GD32H7_CTC_CTL0, CTC_CTL0_AUTOTRIM,
              cfg->autotrim ? CTC_CTL0_AUTOTRIM : 0);
  priv->intmask = cfg->events;
  return OK;
}

/****************************************************************************
 * Name: gd32h7_ctc_wait
 ****************************************************************************/

static int gd32h7_ctc_wait(struct gd32h7_ctc_s *priv,
                           struct ctc_status_s *status)
{
  irqstate_t flags;
  int ret;

  for (; ; )
    {
      flags = enter_critical_section();
      if ((priv->events & (priv->intmask | CTC_STAT_CKERR |
                           CTC_STAT_REFMISS | CTC_STAT_TRIMERR)) != 0)
        {
          leave_critical_section(flags);
          break;
        }

      if ((getreg32(GD32H7_CTC_CTL0) & CTC_CTL0_CNTEN) == 0 ||
          priv->intmask == 0)
        {
          leave_critical_section(flags);
          return -EAGAIN;
        }

      priv->nwaiters++;
      ret = nxsem_wait(&priv->waitsem);
      if (ret < 0)
        {
          if (priv->nwaiters > 0)
            {
              priv->nwaiters--;
            }

          leave_critical_section(flags);
          return ret;
        }

      leave_critical_section(flags);
    }

  gd32h7_ctc_readstatus(priv, status);
  return OK;
}

/****************************************************************************
 * Name: gd32h7_ctc_ioctl
 ****************************************************************************/

static int gd32h7_ctc_ioctl(struct file *filep, int cmd, unsigned long arg)
{
  struct gd32h7_ctc_s *priv = filep->f_inode->i_private;
  int ret;

  /* The wait must not hold the lock */

  if (cmd == CTCIOC_WAIT)
    {
      if (arg == 0)
        {
          return -EINVAL;
        }

      return gd32h7_ctc_wait(priv, (struct ctc_status_s *)(uintptr_t)arg);
    }

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  switch (cmd)
    {
      case CTCIOC_CONFIGURE:
        ret = gd32h7_ctc_configure(priv,
                              (const struct ctc_config_s *)(uintptr_t)arg);
        break;

      case CTCIOC_START:
        putreg32(CTC_CTL0_INTMASK, GD32H7_CTC_INTC);
        priv->events = 0;
        modifyreg32(GD32H7_CTC_CTL0, CTC_CTL0_INTMASK,
                    priv->intmask | CTC_CTL0_CNTEN);
        break;

      case CTCIOC_STOP:
        {
          irqstate_t flags = enter_critical_section();

          /* Release the waiters: they see the counter stopped */

          modifyreg32(GD32H7_CTC_CTL0, CTC_CTL0_INTMASK | CTC_CTL0_CNTEN,
                      0);
          while (priv->nwaiters > 0)
            {
              priv->nwaiters--;
              nxsem_post(&priv->waitsem);
            }

          leave_critical_section(flags);
        }
        break;

      case CTCIOC_SETTRIM:
        if (arg > CTC_TRIM_MAX)
          {
            ret = -EINVAL;
          }
        else if ((getreg32(GD32H7_CTC_CTL0) & CTC_CTL0_AUTOTRIM) != 0)
          {
            ret = -EBUSY;
          }
        else
          {
            modifyreg32(GD32H7_CTC_CTL0, CTC_CTL0_TRIMVALUE_MASK,
                        arg << CTC_CTL0_TRIMVALUE_SHIFT);
          }
        break;

      case CTCIOC_SWPULSE:
        modifyreg32(GD32H7_CTC_CTL0, 0, CTC_CTL0_SWREFPUL);
        break;

      case CTCIOC_GETSTATUS:
        if (arg == 0)
          {
            ret = -EINVAL;
          }
        else
          {
            gd32h7_ctc_readstatus(priv,
                                  (struct ctc_status_s *)(uintptr_t)arg);
          }
        break;

      default:
        ret = -ENOTTY;
        break;
    }

  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Name: gd32h7_ctc_poll
 ****************************************************************************/

static int gd32h7_ctc_poll(struct file *filep, struct pollfd_s *fds,
                           bool setup)
{
  struct gd32h7_ctc_s *priv = filep->f_inode->i_private;
  irqstate_t flags;
  int ret = OK;
  int i;

  flags = enter_critical_section();
  if (setup)
    {
      for (i = 0; i < CTC_NPOLLWAITERS; i++)
        {
          if (priv->fds[i] == NULL)
            {
              priv->fds[i] = fds;
              fds->priv    = &priv->fds[i];
              break;
            }
        }

      if (i >= CTC_NPOLLWAITERS)
        {
          fds->priv = NULL;
          ret = -EBUSY;
        }
      else if (priv->events != 0)
        {
          poll_notify(&fds, 1, POLLIN);
        }
    }
  else if (fds->priv != NULL)
    {
      struct pollfd_s **slot = (struct pollfd_s **)fds->priv;

      *slot     = NULL;
      fds->priv = NULL;
    }

  leave_critical_section(flags);
  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32h7_ctc_register
 ****************************************************************************/

int gd32h7_ctc_register(const char *path)
{
  struct gd32h7_ctc_s *priv = &g_ctc;
  int ret;

  if (!priv->init)
    {
      /* The CTC counts IRC48M cycles: turn it on if nobody has */

      modifyreg32(GD32H7_RCU_ADDCTL0, 0, RCU_ADDCTL0_IRC48MEN);
      while ((getreg32(GD32H7_RCU_ADDCTL0) & RCU_ADDCTL0_IRC48MSTB) == 0)
        {
        }

      modifyreg32(GD32H7_RCU_APB1EN, 0, RCU_APB1EN_CTCEN);

      ret = irq_attach(GD32H7_IRQ_CTC, gd32h7_ctc_interrupt, priv);
      if (ret < 0)
        {
          return ret;
        }

      up_enable_irq(GD32H7_IRQ_CTC);
      priv->init = true;
    }

  return register_driver(path, &g_ctc_fops, 0666, priv);
}

#endif /* CONFIG_GD32H7_CTC */
