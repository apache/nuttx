/****************************************************************************
 * drivers/usbip/usbip_stub_dev.c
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

#include <debug.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>

#include <nuttx/fs/fs.h>
#include <nuttx/kthread.h>
#include <nuttx/mutex.h>
#include <nuttx/net/net.h>
#include <nuttx/semaphore.h>
#include <nuttx/usb/usbip.h>

#include "usbip_common.h"
#include "usbip_stub.h"

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int usbip_stub_ioctl(FAR struct file *filep, int cmd,
                            unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct file_operations g_usbip_stub_fops =
{
  NULL,               /* open */
  NULL,               /* close */
  NULL,               /* read */
  NULL,               /* write */
  NULL,               /* seek */
  usbip_stub_ioctl,   /* ioctl */
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: usbip_stub_ioctl
 ****************************************************************************/

static int usbip_stub_ioctl(FAR struct file *filep, int cmd,
                            unsigned long arg)
{
  FAR struct usbip_stub_dev_s *dev;
  int ret;

  switch (cmd)
    {
      case USBIPIOC_STUB_NDEVS:
        {
          FAR int *ndevs = (FAR int *)arg;

          if (ndevs == NULL)
            {
              return -EINVAL;
            }

          *ndevs = CONFIG_USBIP_STUB_NDEVS;
          ret    = OK;
        }
        break;

      case USBIPIOC_STUB_DEVINFO:
        {
          FAR struct usbip_devinfo_s *info =
                                (FAR struct usbip_devinfo_s *)arg;

          if (info == NULL)
            {
              return -EINVAL;
            }

          ret = usbip_stub_devinfo(info);
        }
        break;

      case USBIPIOC_STUB_START:
        ret = arg > UINT16_MAX ? -EINVAL : usbip_stub_start(arg);
        break;

      case USBIPIOC_STUB_UNEXPORT:
        {
          FAR struct usbip_busid_s *busid =
                                (FAR struct usbip_busid_s *)arg;

          if (busid == NULL)
            {
              return -EINVAL;
            }

          dev = usbip_stub_finddev(busid->busid);
          if (dev == NULL)
            {
              return -ENODEV;
            }

          ret = usbip_stub_unexport(dev);
        }
        break;

      default:
        ret = -ENOTTY;
        break;
    }

  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: usbip_stub_export
 ****************************************************************************/

int usbip_stub_export(FAR struct usbip_stub_dev_s *dev,
                      FAR struct socket *conn)
{
  FAR char *argv[2];
  char arg1[16];
  int ret;
  int i;

  /* The lock is held until the export is complete, so that an unexport
   * never sees a half-initialized one.
   */

  nxmutex_lock(&g_usbip_stub.lock);

  if (!dev->connected || dev->exported)
    {
      nxmutex_unlock(&g_usbip_stub.lock);
      uerr("ERROR: %s is not exportable\n", dev->busid);
      return dev->connected ? -EBUSY : -ENODEV;
    }

  ret = psock_dup2(conn, &dev->psock);
  if (ret < 0)
    {
      nxmutex_unlock(&g_usbip_stub.lock);
      uerr("ERROR: psock_dup2 failed: %d\n", ret);
      return ret;
    }

  ret = usbip_xfermode(&dev->psock);
  if (ret < 0)
    {
      psock_close(&dev->psock);
      nxmutex_unlock(&g_usbip_stub.lock);
      uerr("ERROR: Socket setup failed: %d\n", ret);
      return ret;
    }

  sq_init(&dev->freeq);
  sq_init(&dev->pendq);
  sq_init(&dev->inflq);

  for (i = 0; i < CONFIG_USBIP_STUB_NXFERS; i++)
    {
      dev->xfers[i].buffer = NULL;
      dev->xfers[i].iso    = NULL;
      sq_addlast(&dev->xfers[i].entry, &dev->freeq);
    }

  memset(&dev->ep0, 0, sizeof(dev->ep0));
  dev->ep0.ep = dev->usbclass.hport->ep0;

  nxsem_reset(&dev->worksem, 0);
  dev->shutdown = false;
  dev->exported = true;
  dev->nworkers = 0;
  dev->bufbytes = 0;

  snprintf(arg1, sizeof(arg1), "%d", (int)(dev - g_usbip_stub.devs));
  argv[0] = arg1;
  argv[1] = NULL;

  /* The control endpoint's worker; the RX thread adds one per endpoint */

  ret = usbip_stub_addworker(dev);
  if (ret < 0)
    {
      goto errout_with_workers;
    }

  ret = kthread_create("usbip_stub_rx", CONFIG_USBIP_STUB_PRIO,
                       CONFIG_USBIP_STUB_STACKSIZE,
                       usbip_stub_rxthread, argv);
  if (ret < 0)
    {
      uerr("ERROR: Failed to start the RX thread: %d\n", ret);
      goto errout_with_workers;
    }

  nxmutex_unlock(&g_usbip_stub.lock);

  uinfo("Exported %s\n", dev->busid);
  return OK;

errout_with_workers:
  dev->shutdown = true;

  for (i = 0; i < dev->nworkers; i++)
    {
      nxsem_post(&dev->worksem);
    }

  for (; dev->nworkers > 0; dev->nworkers--)
    {
      nxsem_wait_uninterruptible(&dev->workerdone);
    }

  psock_close(&dev->psock);
  dev->exported = false;
  nxmutex_unlock(&g_usbip_stub.lock);
  return ret;
}

/****************************************************************************
 * Name: usbip_stub_addworker
 ****************************************************************************/

int usbip_stub_addworker(FAR struct usbip_stub_dev_s *dev)
{
  FAR char *argv[2];
  char arg1[16];
  int ret;

  snprintf(arg1, sizeof(arg1), "%d", (int)(dev - g_usbip_stub.devs));
  argv[0] = arg1;
  argv[1] = NULL;

  ret = kthread_create("usbip_stub_wk", CONFIG_USBIP_STUB_WORKER_PRIO,
                       CONFIG_USBIP_STUB_STACKSIZE, usbip_stub_worker, argv);
  if (ret < 0)
    {
      uerr("ERROR: Failed to start a worker: %d\n", ret);
      return ret;
    }

  dev->nworkers++;
  return OK;
}

/****************************************************************************
 * Name: usbip_stub_cancel
 ****************************************************************************/

void usbip_stub_cancel(FAR struct usbip_stub_dev_s *dev, bool all)
{
  int dir;
  int i;

  for (dir = 0; dir < 2; dir++)
    {
      for (i = 0; i < USBIP_STUB_MAXEP; i++)
        {
          FAR struct usbip_stub_ep_s *epinfo = dev->eps[dir][i];

          if (epinfo == NULL)
            {
              continue;
            }

          /* Under 'lock', so that the transfer is still the one meant */

          nxmutex_lock(&dev->lock);
          if (epinfo->busy && (all || epinfo->cancelled))
            {
              DRVR_CANCEL(dev->usbclass.hport->drvr, epinfo->ep);
            }

          nxmutex_unlock(&dev->lock);
        }
    }
}

/****************************************************************************
 * Name: usbip_stub_teardown
 *
 * Description:
 *   Reap the workers, drain the queues, close the socket and mark the
 *   device free.  Runs on the RX thread, as the last thing it does.
 *
 ****************************************************************************/

void usbip_stub_teardown(FAR struct usbip_stub_dev_s *dev)
{
  FAR struct usbip_stub_xfer_s *xfer;
  int i;

  /* Unblock a worker that is sending a reply */

  psock_shutdown(&dev->psock, SHUT_RDWR);

  /* A cancel that lands just before a worker enters its transfer has no
   * effect, so it is repeated until every worker is out.
   */

  usbip_stub_cancel(dev, true);

  for (i = 0; i < dev->nworkers; i++)
    {
      nxsem_post(&dev->worksem);
    }

  while (dev->nworkers > 0)
    {
      if (nxsem_tickwait_uninterruptible(&dev->workerdone,
                                         USBIP_STUB_REAP_TICKS) < 0)
        {
          usbip_stub_cancel(dev, true);
          continue;
        }

      dev->nworkers--;
    }

  /* Free anything still queued */

  nxmutex_lock(&dev->lock);

  while ((xfer = (FAR struct usbip_stub_xfer_s *)
                sq_remfirst(&dev->pendq)) != NULL)
    {
      usbip_stub_xferfree(dev, xfer);
    }

  nxmutex_unlock(&dev->lock);

  usbip_stub_resetalt(dev);

  /* The waiters are released under the lock that guards 'exported': a new
   * export must not start before this one is gone.
   */

  nxmutex_lock(&g_usbip_stub.lock);

  psock_close(&dev->psock);
  dev->exported = false;

  while (dev->nwaiters > 0)
    {
      nxsem_post(&dev->rxdone);
      dev->nwaiters--;
    }

  nxmutex_unlock(&g_usbip_stub.lock);

  uinfo("Unexported %s\n", dev->busid);
}

/****************************************************************************
 * Name: usbip_stub_unexport
 ****************************************************************************/

int usbip_stub_unexport(FAR struct usbip_stub_dev_s *dev)
{
  nxmutex_lock(&g_usbip_stub.lock);

  if (!dev->exported)
    {
      nxmutex_unlock(&g_usbip_stub.lock);
      return OK;
    }

  /* Force the RX thread out of the socket; it runs the teardown and
   * releases every waiter.
   */

  dev->nwaiters++;
  dev->shutdown = true;
  psock_shutdown(&dev->psock, SHUT_RDWR);

  nxmutex_unlock(&g_usbip_stub.lock);

  nxsem_wait_uninterruptible(&dev->rxdone);
  return OK;
}

/****************************************************************************
 * Name: usbip_stub_devinit
 ****************************************************************************/

int usbip_stub_devinit(void)
{
  int ret;

  ret = register_driver(USBIP_STUB_DEVPATH, &g_usbip_stub_fops, 0666, NULL);
  if (ret < 0)
    {
      uerr("ERROR: Failed to register %s: %d\n",
           USBIP_STUB_DEVPATH, ret);
    }

  return ret;
}
