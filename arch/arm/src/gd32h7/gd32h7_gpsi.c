/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_gpsi.c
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
#include <sys/types.h>
#include <errno.h>
#include <fcntl.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <nuttx/arch.h>
#include <nuttx/cache.h>
#include <nuttx/clock.h>
#include <nuttx/fs/fs.h>
#include <nuttx/irq.h>
#include <nuttx/mutex.h>
#include <nuttx/semaphore.h>
#include <arch/board/board.h>
#include <arch/chip/gpsi.h>

#include "arm_internal.h"
#include "chip.h"
#include "hardware/gd32h7_dma.h"
#include "hardware/gd32h7_gpsi.h"
#include "hardware/gd32h7_pinmap.h"
#include "hardware/gd32h7_rcu.h"
#include "gd32h7_dma.h"
#include "gd32h7_gpio.h"
#include "gd32h7_gpsi.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The board.h file provides:
 *
 *   BOARD_GPSI_GPIOS  Comma separated list of the pins: GPIO_DCI_PIXCLK_*
 *                     for GPSI_PDCK, GPIO_DCI_D0_* to GPIO_DCI_D15_* for
 *                     the data, and the pins of GPSI_DE and GPSI_RDY
 */

#ifndef BOARD_GPSI_GPIOS
#  error "BOARD_GPSI_GPIOS is not defined in board.h"
#endif

#define GPSI_BUFSIZE   CONFIG_GD32H7_GPSI_BUFSIZE

/* Bytes of one DMA transfer of 32-bit words */

#define GPSI_MAXBYTES  ((DMA_CHCNT_MASK & ~7) * sizeof(uint32_t))

#define GPSI_DMA_CTL   (DMA_CHCTL_MNAGA | DMA_CHCTL_PWIDTH_32BIT | \
                        DMA_CHCTL_MWIDTH_32BIT | DMA_CHCTL_PBURST_SINGLE | \
                        DMA_CHCTL_MBURST_SINGLE | DMA_CHCTL_PRIO_HIGH)

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gd32_gpsi_s
{
  mutex_t              lock;      /* One transfer at a time */
  sem_t                done;      /* Posted at the end of a transfer */
  DMA_HANDLE           dma;       /* Channel of the DCI/GPSI request */
  struct gpsi_config_s cfg;       /* Current configuration */
  uint8_t              crefs;     /* Number of opens */
  volatile bool        busy;      /* A transfer is in progress */
  volatile bool        failed;    /* Overrun, underrun or DMA error */
  volatile bool        aborted;   /* GPSIIOC_ABORT */
  uint32_t             errors;    /* Overruns or underruns */
  uint32_t             last;      /* Bytes of the last transfer */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int     gd32_gpsi_open(FAR struct file *filep);
static int     gd32_gpsi_close(FAR struct file *filep);
static ssize_t gd32_gpsi_read(FAR struct file *filep, FAR char *buffer,
                              size_t buflen);
static ssize_t gd32_gpsi_write(FAR struct file *filep,
                               FAR const char *buffer, size_t buflen);
static int     gd32_gpsi_ioctl(FAR struct file *filep, int cmd,
                               unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct file_operations g_gpsi_fops =
{
  .open  = gd32_gpsi_open,
  .close = gd32_gpsi_close,
  .read  = gd32_gpsi_read,
  .write = gd32_gpsi_write,
  .ioctl = gd32_gpsi_ioctl,
};

static const uint32_t g_gpsi_gpios[] =
{
  BOARD_GPSI_GPIOS
};

static struct gd32_gpsi_s g_gpsi =
{
  .lock = NXMUTEX_INITIALIZER,
  .done = SEM_INITIALIZER(0),
};

/* Bounce buffer for the user buffers that the DMA cannot use directly */

static uint8_t g_gpsi_buf[GPSI_BUFSIZE] aligned_data(ARCH_DCACHE_LINESIZE);

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_gpsi_ctl
 *
 * Description:
 *   The value of the control register for the current configuration, with
 *   the interface and its DMA requests disabled.  The clock polarity
 *   follows gpsi_init() of the GD32 firmware library.
 *
 ****************************************************************************/

static uint32_t gd32_gpsi_ctl(FAR const struct gpsi_config_s *cfg)
{
  bool rising = (cfg->flags & GPSI_FLAG_CKRISING) != 0;
  uint32_t ctl = GPSI_CTL_SIGCFG(cfg->sig);

  if (cfg->dir == GPSI_DIR_TX)
    {
      ctl |= GPSI_CTL_DIRSEL;
      rising = !rising;
    }

  if (rising)
    {
      ctl |= GPSI_CTL_CKPL;
    }

  if ((cfg->flags & GPSI_FLAG_DEHIGH) != 0)
    {
      ctl |= GPSI_CTL_DPL;
    }

  if ((cfg->flags & GPSI_FLAG_RDYHIGH) != 0)
    {
      ctl |= GPSI_CTL_RPL;
    }

  ctl |= cfg->width == GPSI_WIDTH_16 ? GPSI_CTL_GPSIF_16LINES :
                                       GPSI_CTL_GPSIF_8LINES;
  return ctl;
}

/****************************************************************************
 * Name: gd32_gpsi_halt
 *
 * Description:
 *   Stop the interface, which empties its FIFO, and the DMA channel.
 *
 ****************************************************************************/

static void gd32_gpsi_halt(FAR struct gd32_gpsi_s *priv)
{
  putreg32(0, GD32H7_GPSI_INTEN);
  modifyreg32(GD32H7_GPSI_CTL, GPSI_CTL_GPSIEN | GPSI_CTL_DMAEN, 0);
  gd32_dma_stop(priv->dma);
  putreg32(GPSI_INT_OU, GD32H7_GPSI_INTC);
}

/****************************************************************************
 * Name: gd32_gpsi_dma_callback
 ****************************************************************************/

static void gd32_gpsi_dma_callback(DMA_HANDLE handle, uint8_t status,
                                   FAR void *arg)
{
  FAR struct gd32_gpsi_s *priv = arg;

  if (!priv->busy)
    {
      return;
    }

  if ((status & DMA_STATUS_ERROR) != 0)
    {
      priv->failed = true;
    }

  priv->busy = false;
  nxsem_post(&priv->done);
}

/****************************************************************************
 * Name: gd32_gpsi_interrupt
 *
 * Description:
 *   FIFO overrun in the receive mode, underrun in the transmit mode.  The
 *   GPSI has the interrupt vector of the DCI.
 *
 ****************************************************************************/

static int gd32_gpsi_interrupt(int irq, FAR void *context, FAR void *arg)
{
  FAR struct gd32_gpsi_s *priv = arg;
  uint32_t flags = getreg32(GD32H7_GPSI_MINTF);

  putreg32(flags, GD32H7_GPSI_INTC);

  if ((flags & GPSI_INT_OU) != 0)
    {
      priv->errors++;
      if (priv->busy)
        {
          priv->failed = true;
          priv->busy   = false;
          nxsem_post(&priv->done);
        }
    }

  return OK;
}

/****************************************************************************
 * Name: gd32_gpsi_transfer
 *
 * Description:
 *   Move one block between the data register and buf by DMA, and wait for
 *   its end.
 *
 * Returned Value:
 *   The number of bytes moved, or a negated errno value if none.
 *
 ****************************************************************************/

static ssize_t gd32_gpsi_transfer(FAR struct gd32_gpsi_s *priv,
                                  FAR uint8_t *buf, size_t len)
{
  struct gd32_dma_config_s dma;
  uint32_t ctl = gd32_gpsi_ctl(&priv->cfg);
  bool tx = priv->cfg.dir == GPSI_DIR_TX;
  size_t moved;
  int ret;

  dma.paddr = GD32H7_GPSI_DATA;
  dma.maddr = (uintptr_t)buf;
  dma.ndata = len / sizeof(uint32_t);
  dma.ctl   = GPSI_DMA_CTL | (tx ? DMA_CHCTL_TM_M2P : DMA_CHCTL_TM_P2M);
  dma.fctl  = 0;

  /* No dirty line of the D-cache may go over a received block, and a sent
   * block must be in the memory.
   */

  up_clean_dcache((uintptr_t)buf, (uintptr_t)buf + len);

  ret = gd32_dma_setup(priv->dma, &dma);
  if (ret < 0)
    {
      return ret;
    }

  nxsem_reset(&priv->done, 0);
  priv->failed  = false;
  priv->aborted = false;
  priv->busy    = true;

  putreg32(ctl, GD32H7_GPSI_CTL);
  putreg32(GPSI_INT_OU, GD32H7_GPSI_INTC);
  gd32_dma_start(priv->dma, gd32_gpsi_dma_callback, priv, false);
  putreg32(GPSI_INT_OU, GD32H7_GPSI_INTEN);
  putreg32(ctl | GPSI_CTL_DMAEN | GPSI_CTL_GPSIEN, GD32H7_GPSI_CTL);

  if (priv->cfg.timeout == 0)
    {
      ret = nxsem_wait(&priv->done);
    }
  else
    {
      ret = nxsem_tickwait(&priv->done, MSEC2TICK(priv->cfg.timeout));
    }

  priv->busy = false;

  /* This also lets the DMA write the words that it still holds */

  gd32_gpsi_halt(priv);
  moved = len - gd32_dma_residual(priv->dma) * sizeof(uint32_t);

  if (!tx)
    {
      up_invalidate_dcache((uintptr_t)buf, (uintptr_t)buf + len);
    }

  priv->last = moved;

  if (priv->failed)
    {
      return moved > 0 ? (ssize_t)moved : -EIO;
    }

  if (priv->aborted && moved == 0)
    {
      return -EINTR;
    }

  if (ret < 0 && moved == 0)
    {
      return ret;
    }

  return moved;
}

/****************************************************************************
 * Name: gd32_gpsi_direct
 *
 * Description:
 *   Tell whether the DMA can use a user buffer directly: it must be within
 *   reach of the DMA and made of whole lines of the D-cache.
 *
 ****************************************************************************/

static bool gd32_gpsi_direct(FAR const void *buf, size_t len)
{
  return ((uintptr_t)buf & (ARCH_DCACHE_LINESIZE - 1)) == 0 &&
         (len & (ARCH_DCACHE_LINESIZE - 1)) == 0 &&
         gd32_dma_capable((uintptr_t)buf, len);
}

/****************************************************************************
 * Name: gd32_gpsi_open
 ****************************************************************************/

static int gd32_gpsi_open(FAR struct file *filep)
{
  FAR struct gd32_gpsi_s *priv = filep->f_inode->i_private;
  int ret;
  int i;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  if (priv->crefs == UINT8_MAX)
    {
      ret = -EMFILE;
      goto out;
    }

  if (priv->crefs == 0)
    {
      priv->dma = gd32_dma_channel_alloc(DMAMUX_REQ_DCI);
      if (priv->dma == NULL)
        {
          ret = -EBUSY;
          goto out;
        }

      ret = irq_attach(GD32H7_IRQ_DCI, gd32_gpsi_interrupt, priv);
      if (ret < 0)
        {
          gd32_dma_channel_free(priv->dma);
          priv->dma = NULL;
          goto out;
        }

      for (i = 0; i < nitems(g_gpsi_gpios); i++)
        {
          gd32_gpio_config(g_gpsi_gpios[i]);
        }

      modifyreg32(GD32H7_RCU_AHB2EN, 0, RCU_AHB2EN_GPSIEN);
      modifyreg32(GD32H7_RCU_AHB2RST, 0, RCU_AHB2RST_DCIRST);
      modifyreg32(GD32H7_RCU_AHB2RST, RCU_AHB2RST_DCIRST, 0);

      priv->cfg.dir     = GPSI_DIR_RX;
      priv->cfg.width   = GPSI_WIDTH_8;
      priv->cfg.sig     = GPSI_SIG_NONE;
      priv->cfg.flags   = 0;
      priv->cfg.timeout = CONFIG_GD32H7_GPSI_TIMEOUT;
      priv->errors      = 0;
      priv->last        = 0;

      putreg32(gd32_gpsi_ctl(&priv->cfg), GD32H7_GPSI_CTL);
      up_enable_irq(GD32H7_IRQ_DCI);
    }

  priv->crefs++;

out:
  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Name: gd32_gpsi_close
 ****************************************************************************/

static int gd32_gpsi_close(FAR struct file *filep)
{
  FAR struct gd32_gpsi_s *priv = filep->f_inode->i_private;
  int ret;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  if (priv->crefs > 0 && --priv->crefs == 0)
    {
      up_disable_irq(GD32H7_IRQ_DCI);
      gd32_gpsi_halt(priv);
      irq_detach(GD32H7_IRQ_DCI);
      putreg32(0, GD32H7_GPSI_CTL);
      modifyreg32(GD32H7_RCU_AHB2EN, RCU_AHB2EN_GPSIEN, 0);

      gd32_dma_channel_free(priv->dma);
      priv->dma = NULL;
    }

  nxmutex_unlock(&priv->lock);
  return OK;
}

/****************************************************************************
 * Name: gd32_gpsi_rw
 *
 * Description:
 *   Common part of read() and write(): a block of at most one DMA transfer,
 *   in the user buffer or in the bounce buffer.
 *
 ****************************************************************************/

static ssize_t gd32_gpsi_rw(FAR struct gd32_gpsi_s *priv, uint8_t dir,
                            FAR char *buffer, size_t buflen)
{
  ssize_t ret;
  size_t len;

  if (buffer == NULL)
    {
      return -EINVAL;
    }

  len = MIN(buflen, GPSI_MAXBYTES) & ~(sizeof(uint32_t) - 1);
  if (len == 0)
    {
      return -EINVAL;
    }

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  if (priv->cfg.dir != dir)
    {
      ret = -EPERM;
    }
  else if (gd32_gpsi_direct(buffer, len))
    {
      ret = gd32_gpsi_transfer(priv, (FAR uint8_t *)buffer, len);
    }
  else
    {
      len = MIN(len, GPSI_BUFSIZE);
      if (dir == GPSI_DIR_TX)
        {
          memcpy(g_gpsi_buf, buffer, len);
        }

      ret = gd32_gpsi_transfer(priv, g_gpsi_buf, len);
      if (ret > 0 && dir == GPSI_DIR_RX)
        {
          memcpy(buffer, g_gpsi_buf, ret);
        }
    }

  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Name: gd32_gpsi_read
 ****************************************************************************/

static ssize_t gd32_gpsi_read(FAR struct file *filep, FAR char *buffer,
                              size_t buflen)
{
  return gd32_gpsi_rw(filep->f_inode->i_private, GPSI_DIR_RX, buffer,
                      buflen);
}

/****************************************************************************
 * Name: gd32_gpsi_write
 ****************************************************************************/

static ssize_t gd32_gpsi_write(FAR struct file *filep,
                               FAR const char *buffer, size_t buflen)
{
  return gd32_gpsi_rw(filep->f_inode->i_private, GPSI_DIR_TX,
                      (FAR char *)buffer, buflen);
}

/****************************************************************************
 * Name: gd32_gpsi_ioctl
 ****************************************************************************/

static int gd32_gpsi_ioctl(FAR struct file *filep, int cmd,
                           unsigned long arg)
{
  FAR struct gd32_gpsi_s *priv = filep->f_inode->i_private;
  FAR struct gpsi_config_s *cfg;
  FAR struct gpsi_status_s *status;
  irqstate_t flags;
  int ret;

  switch (cmd)
    {
      case GPSIIOC_ABORT:
        flags = enter_critical_section();
        if (priv->busy)
          {
            priv->aborted = true;
            priv->busy    = false;
            nxsem_post(&priv->done);
          }

        leave_critical_section(flags);
        return OK;

      case GPSIIOC_GETSTATUS:
        status = (FAR struct gpsi_status_s *)(uintptr_t)arg;
        if (status == NULL)
          {
            return -EINVAL;
          }

        status->fifo   = getreg32(GD32H7_GPSI_STAT) &
                         (GPSI_STAT_4BRF | GPSI_STAT_1BRF | GPSI_STAT_2BRF);
        status->errors = priv->errors;
        status->last   = priv->last;
        status->busy   = priv->busy ? 1 : 0;
        return OK;

      default:
        break;
    }

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  switch (cmd)
    {
      case GPSIIOC_SETCONFIG:
        cfg = (FAR struct gpsi_config_s *)(uintptr_t)arg;
        if (cfg == NULL || cfg->dir > GPSI_DIR_TX ||
            (cfg->width != GPSI_WIDTH_8 && cfg->width != GPSI_WIDTH_16) ||
            cfg->sig > GPSI_SIG_BIDIR_DE ||
            (cfg->flags & ~(GPSI_FLAG_CKRISING | GPSI_FLAG_DEHIGH |
                            GPSI_FLAG_RDYHIGH)) != 0)
          {
            ret = -EINVAL;
            break;
          }

        priv->cfg = *cfg;
        putreg32(gd32_gpsi_ctl(&priv->cfg), GD32H7_GPSI_CTL);
        break;

      case GPSIIOC_GETCONFIG:
        cfg = (FAR struct gpsi_config_s *)(uintptr_t)arg;
        if (cfg == NULL)
          {
            ret = -EINVAL;
            break;
          }

        *cfg = priv->cfg;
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
 * Name: gd32_gpsi_register
 *
 * Description:
 *   Register the GPSI character driver.
 *
 ****************************************************************************/

int gd32_gpsi_register(FAR const char *path)
{
  if (!gd32_dma_capable((uintptr_t)g_gpsi_buf, sizeof(g_gpsi_buf)))
    {
      return -ENOMEM;
    }

  return register_driver(path, &g_gpsi_fops, 0666, &g_gpsi);
}
