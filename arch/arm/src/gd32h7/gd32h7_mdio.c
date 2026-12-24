/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_mdio.c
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

/* The MDIO slave receives the clause 45 frames of an MDIO host.  The host
 * sends the register address in an address frame and then writes or reads
 * the register.  For a read, the data must be in TDATA at least 3 MDC
 * cycles before the turnaround of the read frame, so the interrupt handler
 * prepares it from a table of registers as soon as the address frame
 * ends, and again after every read and write.  The writes of the host go
 * to the same table, and the frames are queued for read().
 *
 * Bits 0-9 of the status register are cleared when it is read, so the
 * handler reads it once per interrupt.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <fcntl.h>
#include <poll.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/fs/fs.h>
#include <nuttx/mutex.h>
#include <nuttx/semaphore.h>
#include <nuttx/spinlock.h>

#include <arch/board/board.h>
#include <arch/chip/mdio.h>

#include "chip.h"
#include "arm_internal.h"
#include "gd32h7_gpio.h"
#include "gd32h7_mdio.h"
#include "hardware/gd32h7_rcu.h"
#include "hardware/gd32h7_mdio.h"

#ifdef CONFIG_GD32H7_MDIO

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifndef GPIO_MDIO_MDC
#  error "GPIO_MDIO_MDC must be defined in board.h"
#endif

#ifndef GPIO_MDIO_MDIO
#  error "GPIO_MDIO_MDIO must be defined in board.h"
#endif

#define MDIO_NREGS        CONFIG_GD32H7_MDIO_NREGS
#define MDIO_BASEADDR     CONFIG_GD32H7_MDIO_BASEADDR
#define MDIO_NEVENTS      CONFIG_GD32H7_MDIO_NEVENTS
#define MDIO_NPOLLWAITERS CONFIG_GD32H7_MDIO_NPOLLWAITERS

#define MDIO_ERRORS       (MDIO_INT_TANM | MDIO_INT_TO | MDIO_INT_UDR | \
                           MDIO_INT_OVR)
#define MDIO_INTERRUPTS   (MDIO_INT_WRFRM | MDIO_INT_ADDRFRM | \
                           MDIO_INT_RDINCFRM | MDIO_INT_RDFRM | MDIO_ERRORS)

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gd32_mdio_s
{
  mutex_t    lock;                 /* Serializes the ioctl calls */
  spinlock_t spinlock;             /* Protects the state of the handler */
  sem_t      waitsem;              /* Readers waiting for a frame */
  bool       configured;           /* MDIOIOC_CONFIGURE done */
  uint8_t    events;               /* MDIO_EVENT_* queued */
  uint8_t    nwaiters;             /* Readers waiting on waitsem */
  uint16_t   addr;                 /* Register address set by the host */
  uint16_t   tdata;                /* Data prepared for the next read */
  uint32_t   status;               /* MDIO_STATUS_* since the last read */
  uint16_t   head;                 /* Oldest frame of the queue */
  uint16_t   count;                /* Frames in the queue */
  struct mdio_frame_s last;        /* Last frame for this slave */
  struct mdio_frame_s queue[MDIO_NEVENTS];
  uint16_t   regs[MDIO_NREGS];     /* Registers served to the host */
  FAR struct pollfd_s *fds[MDIO_NPOLLWAITERS];
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static ssize_t mdio_read(FAR struct file *filep, FAR char *buffer,
                         size_t buflen);
static int mdio_ioctl(FAR struct file *filep, int cmd, unsigned long arg);
static int mdio_poll(FAR struct file *filep, FAR struct pollfd_s *fds,
                     bool setup);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct file_operations g_mdio_fops =
{
  .read  = mdio_read,
  .ioctl = mdio_ioctl,
  .poll  = mdio_poll,
};

static struct gd32_mdio_s g_mdio =
{
  .lock    = NXMUTEX_INITIALIZER,
  .waitsem = SEM_INITIALIZER(0),
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: mdio_regindex
 *
 * Description:
 *   The index of a register in the table, or -1 if it is not in it.
 *
 ****************************************************************************/

static int mdio_regindex(uint16_t addr)
{
  uint32_t index = (uint32_t)addr - MDIO_BASEADDR;

  /* An address below MDIO_BASEADDR wraps to a large index */

  return index < MDIO_NREGS ? (int)index : -1;
}

/****************************************************************************
 * Name: mdio_prepare
 *
 * Description:
 *   Put the register at the address of the host in TDATA, for the next
 *   read frame.  A register outside the table is left to MDIOIOC_SETTDATA.
 *   Called with the spinlock held.
 *
 ****************************************************************************/

static void mdio_prepare(FAR struct gd32_mdio_s *priv)
{
  int index = mdio_regindex(priv->addr);

  if (index >= 0)
    {
      priv->tdata = priv->regs[index];
      putreg32(priv->tdata, GD32H7_MDIO_TDATA);
    }
}

/****************************************************************************
 * Name: mdio_frame
 *
 * Description:
 *   Record a frame as the last one and queue it if its kind is chosen.
 *   Called with the spinlock held.  Returns true if it was queued.
 *
 ****************************************************************************/

static bool mdio_frame(FAR struct gd32_mdio_s *priv, uint8_t type,
                       uint32_t rfrm, uint16_t data)
{
  struct mdio_frame_s frame;

  frame.type     = type;
  frame.phyaddr  = (rfrm & MDIO_RFRM_RPHY_MASK) >> MDIO_RFRM_RPHY_SHIFT;
  frame.devaddr  = (rfrm & MDIO_RFRM_RDEV_MASK) >> MDIO_RFRM_RDEV_SHIFT;
  frame.reserved = 0;
  frame.addr     = priv->addr;
  frame.data     = data;

  if (type != MDIO_FRAME_ERROR)
    {
      priv->last = frame;
    }

  if ((priv->events & MDIO_EVENT(type)) == 0)
    {
      return false;
    }

  if (priv->count >= MDIO_NEVENTS)
    {
      priv->status |= MDIO_STATUS_LOST;
      return false;
    }

  priv->queue[(priv->head + priv->count) % MDIO_NEVENTS] = frame;
  priv->count++;
  return true;
}

/****************************************************************************
 * Name: mdio_interrupt
 ****************************************************************************/

static int mdio_interrupt(int irq, FAR void *context, FAR void *arg)
{
  FAR struct gd32_mdio_s *priv = arg;
  irqstate_t flags;
  uint32_t stat;
  uint32_t rfrm;
  uint32_t errors;
  uint16_t data = 0;
  bool queued = false;

  /* Read once: bits 0-9 are cleared by the read */

  stat = getreg32(GD32H7_MDIO_STAT);
  rfrm = getreg32(GD32H7_MDIO_RFRM);

  flags = spin_lock_irqsave(&priv->spinlock);

  /* A write goes to the register of the previous address frame.  Reading
   * RDATA also clears RBNE and OVR.
   */

  if ((stat & (MDIO_INT_WRFRM | MDIO_INT_OVR)) != 0)
    {
      data = getreg32(GD32H7_MDIO_RDATA) & MDIO_DATA_MASK;
    }

  if ((stat & MDIO_INT_WRFRM) != 0)
    {
      int index = mdio_regindex(priv->addr);

      if (index >= 0)
        {
          priv->regs[index] = data;
          mdio_prepare(priv);
        }

      queued |= mdio_frame(priv, MDIO_FRAME_WRITE, rfrm, data);
    }

  if ((stat & MDIO_INT_ADDRFRM) != 0)
    {
      priv->addr = getreg32(GD32H7_MDIO_RADDR) & MDIO_DATA_MASK;
      mdio_prepare(priv);
      queued |= mdio_frame(priv, MDIO_FRAME_ADDRESS, rfrm, priv->addr);
    }

  /* A read sends TDATA once: prepare it again for the next read */

  if ((stat & MDIO_INT_RDFRM) != 0)
    {
      queued |= mdio_frame(priv, MDIO_FRAME_READ, rfrm, priv->tdata);
      mdio_prepare(priv);
    }

  /* The address increment of a post read increment frame is left to the
   * software.
   */

  if ((stat & MDIO_INT_RDINCFRM) != 0)
    {
      queued |= mdio_frame(priv, MDIO_FRAME_READINC, rfrm, priv->tdata);
      priv->addr++;
      mdio_prepare(priv);
    }

  errors = stat & MDIO_ERRORS;
  if (errors != 0)
    {
      priv->status |= errors;
      queued |= mdio_frame(priv, MDIO_FRAME_ERROR, rfrm, errors);

      /* The frame logic has to be reset after a timeout */

      if ((stat & MDIO_INT_TO) != 0)
        {
          modifyreg32(GD32H7_MDIO_CTL, 0, MDIO_CTL_SWRST);
          mdio_prepare(priv);
        }
    }

  if (queued)
    {
      while (priv->nwaiters > 0)
        {
          priv->nwaiters--;
          nxsem_post(&priv->waitsem);
        }

      poll_notify(priv->fds, MDIO_NPOLLWAITERS, POLLIN);
    }

  spin_unlock_irqrestore(&priv->spinlock, flags);
  return OK;
}

/****************************************************************************
 * Name: mdio_read
 *
 * Description:
 *   Return the queued frames, as many as fit in the buffer, waiting for
 *   one unless O_NONBLOCK is set.
 *
 ****************************************************************************/

static ssize_t mdio_read(FAR struct file *filep, FAR char *buffer,
                         size_t buflen)
{
  FAR struct gd32_mdio_s *priv = filep->f_inode->i_private;
  size_t nframes = buflen / sizeof(struct mdio_frame_s);
  irqstate_t flags;
  size_t n;
  int ret;

  if (buffer == NULL || nframes == 0)
    {
      return -EINVAL;
    }

  for (; ; )
    {
      flags = spin_lock_irqsave(&priv->spinlock);

      for (n = 0; n < nframes && priv->count > 0; n++)
        {
          memcpy(buffer + n * sizeof(struct mdio_frame_s),
                 &priv->queue[priv->head], sizeof(struct mdio_frame_s));
          priv->head = (priv->head + 1) % MDIO_NEVENTS;
          priv->count--;
        }

      if (n > 0)
        {
          spin_unlock_irqrestore(&priv->spinlock, flags);
          return n * sizeof(struct mdio_frame_s);
        }

      if ((filep->f_oflags & O_NONBLOCK) != 0)
        {
          spin_unlock_irqrestore(&priv->spinlock, flags);
          return -EAGAIN;
        }

      priv->nwaiters++;
      spin_unlock_irqrestore(&priv->spinlock, flags);

      ret = nxsem_wait(&priv->waitsem);
      if (ret < 0)
        {
          flags = spin_lock_irqsave(&priv->spinlock);
          if (priv->nwaiters > 0)
            {
              priv->nwaiters--;
            }

          spin_unlock_irqrestore(&priv->spinlock, flags);
          return ret;
        }
    }
}

/****************************************************************************
 * Name: mdio_poll
 ****************************************************************************/

static int mdio_poll(FAR struct file *filep, FAR struct pollfd_s *fds,
                     bool setup)
{
  FAR struct gd32_mdio_s *priv = filep->f_inode->i_private;
  irqstate_t flags;
  int ret = OK;
  int i;

  flags = spin_lock_irqsave(&priv->spinlock);

  if (setup)
    {
      for (i = 0; i < MDIO_NPOLLWAITERS; i++)
        {
          if (priv->fds[i] == NULL)
            {
              priv->fds[i] = fds;
              fds->priv    = &priv->fds[i];
              break;
            }
        }

      if (i >= MDIO_NPOLLWAITERS)
        {
          fds->priv = NULL;
          ret       = -EBUSY;
        }
      else if (priv->count > 0)
        {
          poll_notify(&fds, 1, POLLIN);
        }
    }
  else if (fds->priv != NULL)
    {
      *(FAR struct pollfd_s **)fds->priv = NULL;
      fds->priv = NULL;
    }

  spin_unlock_irqrestore(&priv->spinlock, flags);
  return ret;
}

/****************************************************************************
 * Name: mdio_configure
 ****************************************************************************/

static int mdio_configure(FAR struct gd32_mdio_s *priv,
                          FAR const struct mdio_config_s *cfg)
{
  irqstate_t flags;

  if (cfg == NULL || cfg->phyaddr > 0x1f || cfg->physel > 0x1f ||
      cfg->devaddr > 0x1f)
    {
      return -EINVAL;
    }

  up_disable_irq(GD32H7_IRQ_MDIO);
  putreg32(0, GD32H7_MDIO_INTEN);

  /* Reset the frame logic; the registers keep their values.  ROVEN of the
   * GD32H77x/78x keeps its reset value.
   */

  modifyreg32(GD32H7_MDIO_CTL, MDIO_CTL_PHYB,
              MDIO_CTL_SWRST | (cfg->phy3bit ? MDIO_CTL_PHYB : 0));
  putreg32(MDIO_CFG_PHYSW(cfg->phyaddr) | MDIO_CFG_EPHYSEL(cfg->physel) |
           MDIO_CFG_EDEVADD(cfg->devaddr), GD32H7_MDIO_CFG);
  putreg32(cfg->timeout != 0 ?
           MDIO_TO_TOCNT(cfg->timeout) | MDIO_TO_TOEN : 0, GD32H7_MDIO_TO);

  /* Drop what the slave received before */

  (void)getreg32(GD32H7_MDIO_STAT);
  (void)getreg32(GD32H7_MDIO_RDATA);

  flags = spin_lock_irqsave(&priv->spinlock);

  priv->events = cfg->events;
  priv->head   = 0;
  priv->count  = 0;
  priv->status = 0;
  priv->addr   = getreg32(GD32H7_MDIO_RADDR) & MDIO_DATA_MASK;
  memset(&priv->last, 0, sizeof(priv->last));
  mdio_prepare(priv);

  spin_unlock_irqrestore(&priv->spinlock, flags);

  putreg32(MDIO_INTERRUPTS, GD32H7_MDIO_INTEN);
  up_enable_irq(GD32H7_IRQ_MDIO);

  priv->configured = true;
  return OK;
}

/****************************************************************************
 * Name: mdio_ioctl
 ****************************************************************************/

static int mdio_ioctl(FAR struct file *filep, int cmd, unsigned long arg)
{
  FAR struct gd32_mdio_s *priv = filep->f_inode->i_private;
  irqstate_t flags;
  int index;
  int ret;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  switch (cmd)
    {
      case MDIOIOC_CONFIGURE:
        ret = mdio_configure(priv,
                        (FAR const struct mdio_config_s *)(uintptr_t)arg);
        break;

      case MDIOIOC_SETREG:
      case MDIOIOC_GETREG:
        {
          FAR struct mdio_reg_s *reg =
            (FAR struct mdio_reg_s *)(uintptr_t)arg;

          index = reg != NULL ? mdio_regindex(reg->addr) : -1;
          if (index < 0)
            {
              ret = -EINVAL;
              break;
            }

          flags = spin_lock_irqsave(&priv->spinlock);

          if (cmd == MDIOIOC_GETREG)
            {
              reg->value = priv->regs[index];
            }
          else
            {
              priv->regs[index] = reg->value;
              if (priv->configured && priv->addr == reg->addr)
                {
                  mdio_prepare(priv);
                }
            }

          spin_unlock_irqrestore(&priv->spinlock, flags);
        }
        break;

      case MDIOIOC_SETTDATA:
        flags = spin_lock_irqsave(&priv->spinlock);
        priv->tdata = (uint16_t)arg;
        putreg32(priv->tdata, GD32H7_MDIO_TDATA);
        spin_unlock_irqrestore(&priv->spinlock, flags);
        break;

      case MDIOIOC_GETFRAME:
        {
          FAR struct mdio_frame_s *frame =
            (FAR struct mdio_frame_s *)(uintptr_t)arg;

          if (frame == NULL)
            {
              ret = -EINVAL;
              break;
            }

          flags = spin_lock_irqsave(&priv->spinlock);
          *frame = priv->last;
          spin_unlock_irqrestore(&priv->spinlock, flags);
        }
        break;

      case MDIOIOC_GETPHYADDR:
        {
          FAR uint8_t *phyaddr = (FAR uint8_t *)(uintptr_t)arg;
          uint32_t cfg = getreg32(GD32H7_MDIO_CFG);
          uint32_t pins = getreg32(GD32H7_MDIO_PIN) & MDIO_PIN_PHYPIN_MASK;
          uint32_t sel = (cfg & MDIO_CFG_EPHYSEL_MASK) >>
                         MDIO_CFG_EPHYSEL_SHIFT;
          uint32_t sw = (cfg & MDIO_CFG_PHYSW_MASK) >> MDIO_CFG_PHYSW_SHIFT;

          if (phyaddr == NULL)
            {
              ret = -EINVAL;
              break;
            }

          *phyaddr = (uint8_t)(((pins & ~sel) | (sw & sel)) & 0x1f);
        }
        break;

      case MDIOIOC_GETSTATUS:
        {
          FAR uint32_t *status = (FAR uint32_t *)(uintptr_t)arg;

          if (status == NULL)
            {
              ret = -EINVAL;
              break;
            }

          flags = spin_lock_irqsave(&priv->spinlock);
          *status = priv->status;
          priv->status = 0;
          spin_unlock_irqrestore(&priv->spinlock, flags);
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
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_mdio_register
 ****************************************************************************/

int gd32_mdio_register(FAR const char *path)
{
  int ret;

  modifyreg32(GD32H7_RCU_APB1EN, 0, RCU_APB1EN_MDIOEN);
  modifyreg32(GD32H7_RCU_APB1RST, 0, RCU_APB1RST_MDIORST);
  modifyreg32(GD32H7_RCU_APB1RST, RCU_APB1RST_MDIORST, 0);

  gd32_gpio_config(GPIO_MDIO_MDC);
  gd32_gpio_config(GPIO_MDIO_MDIO);
#ifdef GPIO_MDIO_A0
  gd32_gpio_config(GPIO_MDIO_A0);
#endif
#ifdef GPIO_MDIO_A1
  gd32_gpio_config(GPIO_MDIO_A1);
#endif
#ifdef GPIO_MDIO_A2
  gd32_gpio_config(GPIO_MDIO_A2);
#endif
#ifdef GPIO_MDIO_A3
  gd32_gpio_config(GPIO_MDIO_A3);
#endif
#ifdef GPIO_MDIO_A4
  gd32_gpio_config(GPIO_MDIO_A4);
#endif

  spin_lock_init(&g_mdio.spinlock);

  ret = irq_attach(GD32H7_IRQ_MDIO, mdio_interrupt, &g_mdio);
  if (ret < 0)
    {
      return ret;
    }

  ret = register_driver(path, &g_mdio_fops, 0666, &g_mdio);
  if (ret < 0)
    {
      irq_detach(GD32H7_IRQ_MDIO);
    }

  return ret;
}

#endif /* CONFIG_GD32H7_MDIO */
