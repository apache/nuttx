/****************************************************************************
 * drivers/usbip/usbip_stub.c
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

#include <assert.h>
#include <debug.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>

#include <nuttx/kmalloc.h>
#include <nuttx/mutex.h>
#include <nuttx/semaphore.h>
#include <nuttx/usb/usb.h>
#include <nuttx/usb/usbhost.h>
#include <nuttx/usb/usbip.h>

#include "usbip_common.h"
#include "usbip_stub.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The synthetic bus number all exported devices appear on */

#define USBIP_STUB_BUSNUM  1

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static FAR struct usbhost_class_s *
usbip_stub_create(FAR struct usbhost_hubport_s *hport,
                  FAR const struct usbhost_id_s *id);
static int usbip_stub_connect(FAR struct usbhost_class_s *usbclass,
                              FAR const uint8_t *configdesc, int desclen);
static int usbip_stub_disconnected(FAR struct usbhost_class_s *usbclass);

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* The wildcard registration: nids == 0 makes this the lowest-priority
 * fallback, claiming only devices that no specific class driver wants.
 */

static struct usbhost_registry_s g_usbip_stub_registry =
{
  NULL,               /* flink */
  usbip_stub_create,  /* create */
  0,                  /* nids: wildcard fallback tier */
  NULL                /* id */
};

/****************************************************************************
 * Public Data
 ****************************************************************************/

struct usbip_stub_s g_usbip_stub;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: usbip_stub_readdevdesc
 *
 * Description:
 *   Read the device descriptor of the bound device: the enumerator does
 *   not pass its copy on to the class.
 *
 ****************************************************************************/

static int usbip_stub_readdevdesc(FAR struct usbip_stub_dev_s *dev)
{
  FAR struct usbhost_hubport_s *hport = dev->usbclass.hport;
  FAR struct usb_ctrlreq_s *ctrlreq;
  FAR uint8_t *buffer;
  size_t maxlen;
  int ret;

  ret = DRVR_ALLOC(hport->drvr, (FAR uint8_t **)&ctrlreq, &maxlen);
  if (ret < 0)
    {
      return ret;
    }

  ret = DRVR_ALLOC(hport->drvr, &buffer, &maxlen);
  if (ret < 0)
    {
      DRVR_FREE(hport->drvr, (FAR uint8_t *)ctrlreq);
      return ret;
    }

  ctrlreq->type = USB_REQ_DIR_IN | USB_REQ_RECIPIENT_DEVICE;
  ctrlreq->req  = USB_REQ_GETDESCRIPTOR;
  ctrlreq->value[0] = 0;
  ctrlreq->value[1] = USB_DESC_TYPE_DEVICE;
  ctrlreq->index[0] = 0;
  ctrlreq->index[1] = 0;
  ctrlreq->len[0]   = USB_SIZEOF_DEVDESC;
  ctrlreq->len[1]   = 0;

  ret = DRVR_CTRLIN(hport->drvr, hport->ep0, ctrlreq, buffer);
  if (ret >= 0)
    {
      memcpy(&dev->devdesc, buffer, USB_SIZEOF_DEVDESC);
    }

  DRVR_FREE(hport->drvr, buffer);
  DRVR_FREE(hport->drvr, (FAR uint8_t *)ctrlreq);
  return ret;
}

/****************************************************************************
 * Name: usbip_stub_create
 *
 * Description:
 *   The registry create() method.  A repeated create on the same hub port
 *   returns the existing instance: USB/IP exports whole devices, never
 *   single interfaces.
 *
 ****************************************************************************/

static FAR struct usbhost_class_s *
usbip_stub_create(FAR struct usbhost_hubport_s *hport,
                  FAR const struct usbhost_id_s *id)
{
  FAR struct usbip_stub_dev_s *dev = NULL;
  int i;

  nxmutex_lock(&g_usbip_stub.lock);

  for (i = 0; i < CONFIG_USBIP_STUB_NDEVS; i++)
    {
      if (!g_usbip_stub.devs[i].inuse)
        {
          if (dev == NULL)
            {
              dev = &g_usbip_stub.devs[i];
            }
        }
      else if (g_usbip_stub.devs[i].usbclass.hport == hport)
        {
          nxmutex_unlock(&g_usbip_stub.lock);
          return &g_usbip_stub.devs[i].usbclass;
        }
    }

  if (dev == NULL)
    {
      nxmutex_unlock(&g_usbip_stub.lock);
      uerr("ERROR: No free export slot\n");
      return NULL;
    }

  dev->inuse     = true;
  dev->connected = false;
  dev->exported  = false;
  dev->cfgdesc   = NULL;
  dev->nwaiters  = 0;
  memset(dev->eps, 0, sizeof(dev->eps));
  memset(dev->alt, 0, sizeof(dev->alt));

  dev->usbclass.hport        = hport;
  dev->usbclass.connect      = usbip_stub_connect;
  dev->usbclass.disconnected = usbip_stub_disconnected;

  nxmutex_unlock(&g_usbip_stub.lock);
  return &dev->usbclass;
}

/****************************************************************************
 * Name: usbip_stub_connect
 *
 * Description:
 *   The class connect() method.  Idempotent: only the first call for a
 *   device does the work.
 *
 ****************************************************************************/

static int usbip_stub_connect(FAR struct usbhost_class_s *usbclass,
                              FAR const uint8_t *configdesc, int desclen)
{
  FAR struct usbip_stub_dev_s *dev =
                              (FAR struct usbip_stub_dev_s *)usbclass;
  int ret;

  DEBUGASSERT(usbclass != NULL && configdesc != NULL && desclen > 0);

  if (dev->connected)
    {
      return OK;
    }

  dev->cfgdesc = kmm_malloc(desclen);
  if (dev->cfgdesc == NULL)
    {
      return -ENOMEM;
    }

  memcpy(dev->cfgdesc, configdesc, desclen);
  dev->cfglen = desclen;

  ret = usbip_stub_readdevdesc(dev);
  if (ret < 0)
    {
      uerr("ERROR: Failed to read the device descriptor: %d\n", ret);
      kmm_free(dev->cfgdesc);
      dev->cfgdesc = NULL;
      return ret;
    }

  /* The bus ID is built from the slot, not the function address: devices
   * on different host controllers can share an address.
   */

  nxmutex_lock(&g_usbip_stub.lock);

  snprintf(dev->busid, sizeof(dev->busid), "%d-%d", USBIP_STUB_BUSNUM,
           (int)(dev - g_usbip_stub.devs) + 1);

  dev->connected = true;
  nxmutex_unlock(&g_usbip_stub.lock);

  uinfo("Exportable device %s: %04x:%04x\n", dev->busid,
        GETUINT16(dev->devdesc.vendor), GETUINT16(dev->devdesc.product));
  return OK;
}

/****************************************************************************
 * Name: usbip_stub_release
 *
 * Description:
 *   Tear down any export and release the slot of a device that is gone.
 *   Runs on the low priority work queue.
 *
 ****************************************************************************/

static void usbip_stub_release(FAR void *arg)
{
  FAR struct usbip_stub_dev_s *dev = arg;
  FAR struct usbhost_hubport_s *hport = dev->usbclass.hport;
  int i;

  /* Hide the device first so that it cannot be exported again while it
   * is being released.
   */

  nxmutex_lock(&g_usbip_stub.lock);

  if (!dev->inuse)
    {
      nxmutex_unlock(&g_usbip_stub.lock);
      return;
    }

  dev->connected = false;
  nxmutex_unlock(&g_usbip_stub.lock);

  usbip_stub_unexport(dev);

  for (i = 0; i < USBIP_STUB_MAXEP; i++)
    {
      int dir;

      for (dir = 0; dir < 2; dir++)
        {
          FAR struct usbip_stub_ep_s *epinfo = dev->eps[dir][i];

          if (epinfo != NULL)
            {
              DRVR_EPFREE(hport->drvr, epinfo->ep);
              kmm_free(epinfo);
              dev->eps[dir][i] = NULL;
            }
        }
    }

  nxmutex_lock(&g_usbip_stub.lock);

  kmm_free(dev->cfgdesc);
  dev->cfgdesc = NULL;
  dev->inuse   = false;
  nxmutex_unlock(&g_usbip_stub.lock);

  DRVR_DISCONNECT(hport->drvr, hport);
  usbhost_devaddr_destroy(hport, hport->funcaddr);
  hport->funcaddr = 0;

  uinfo("Device %s disconnected\n", dev->busid);
}

/****************************************************************************
 * Name: usbip_stub_disconnected
 *
 * Description:
 *   The class disconnected() method.  Some host controllers call it from
 *   interrupt context, so it only stops new exports and leaves the
 *   teardown to the work queue.  The enumerator also calls it on a failed
 *   connect.
 *
 ****************************************************************************/

static int usbip_stub_disconnected(FAR struct usbhost_class_s *usbclass)
{
  FAR struct usbip_stub_dev_s *dev =
                              (FAR struct usbip_stub_dev_s *)usbclass;

  dev->connected = false;

  if (work_available(&dev->gonework))
    {
      work_queue(LPWORK, &dev->gonework, usbip_stub_release, dev, 0);
    }

  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: usbip_stub_finddev
 ****************************************************************************/

FAR struct usbip_stub_dev_s *usbip_stub_finddev(FAR const char *busid)
{
  FAR struct usbip_stub_dev_s *dev = NULL;
  int i;

  nxmutex_lock(&g_usbip_stub.lock);

  for (i = 0; i < CONFIG_USBIP_STUB_NDEVS; i++)
    {
      if (g_usbip_stub.devs[i].connected &&
          strncmp(g_usbip_stub.devs[i].busid, busid, USBIP_BUSID_SIZE) == 0)
        {
          dev = &g_usbip_stub.devs[i];
          break;
        }
    }

  nxmutex_unlock(&g_usbip_stub.lock);
  return dev;
}

/****************************************************************************
 * Name: usbip_stub_devinfo
 ****************************************************************************/

int usbip_stub_devinfo(FAR struct usbip_devinfo_s *info)
{
  FAR struct usbip_stub_dev_s *dev;
  FAR const uint8_t *desc;
  int remaining;
  int nifs = 0;

  if (info->index < 0 || info->index >= CONFIG_USBIP_STUB_NDEVS)
    {
      return -EINVAL;
    }

  nxmutex_lock(&g_usbip_stub.lock);

  dev = &g_usbip_stub.devs[info->index];
  if (!dev->connected)
    {
      nxmutex_unlock(&g_usbip_stub.lock);
      return -ENODEV;
    }

  snprintf(info->dev.path, sizeof(info->dev.path), "%s/%s",
           USBIP_STUB_DEVPATH, dev->busid);
  strlcpy(info->dev.busid, dev->busid, sizeof(info->dev.busid));

  info->dev.busnum    = USBIP_STUB_BUSNUM;
  info->dev.devnum    = info->index + 1;
  info->dev.speed     = dev->usbclass.hport->speed;
  info->dev.idvendor  = GETUINT16(dev->devdesc.vendor);
  info->dev.idproduct = GETUINT16(dev->devdesc.product);
  info->dev.bcddevice = GETUINT16(dev->devdesc.device);
  info->dev.dclass    = dev->devdesc.classid;
  info->dev.dsubclass = dev->devdesc.subclass;
  info->dev.dproto    = dev->devdesc.protocol;
  info->dev.ncfgs     = dev->devdesc.nconfigs;
  info->dev.cfgvalue  = ((FAR struct usb_cfgdesc_s *)dev->cfgdesc)->cfgvalue;
  info->exported      = dev->exported;

  desc      = dev->cfgdesc;
  remaining = dev->cfglen;

  while (remaining >= 2 && desc[0] >= 2 && desc[0] <= remaining)
    {
      if (desc[1] == USB_DESC_TYPE_INTERFACE &&
          desc[0] >= USB_SIZEOF_IFDESC)
        {
          FAR const struct usb_ifdesc_s *ifdesc =
                                  (FAR const struct usb_ifdesc_s *)desc;

          /* Count only alternate setting zero */

          if (ifdesc->alt == 0 && nifs < USBIP_MAX_IFACES)
            {
              info->dev.ifs[nifs].iclass    = ifdesc->classid;
              info->dev.ifs[nifs].isubclass = ifdesc->subclass;
              info->dev.ifs[nifs].iproto    = ifdesc->protocol;
              nifs++;
            }
        }

      remaining -= desc[0];
      desc      += desc[0];
    }

  info->dev.nifs = nifs;
  nxmutex_unlock(&g_usbip_stub.lock);
  return OK;
}

/****************************************************************************
 * Name: usbip_stub_initialize
 ****************************************************************************/

int usbip_stub_initialize(void)
{
  int ret;
  int i;

  nxmutex_init(&g_usbip_stub.lock);

  for (i = 0; i < CONFIG_USBIP_STUB_NDEVS; i++)
    {
      FAR struct usbip_stub_dev_s *dev = &g_usbip_stub.devs[i];

      nxmutex_init(&dev->txlock);
      nxmutex_init(&dev->lock);
      nxsem_init(&dev->worksem, 0, 0);
      nxsem_init(&dev->rxdone, 0, 0);
      nxsem_init(&dev->workerdone, 0, 0);
    }

  ret = usbip_stub_devinit();
  if (ret < 0)
    {
      return ret;
    }

  ret = usbhost_registerclass(&g_usbip_stub_registry);
  if (ret < 0)
    {
      uerr("ERROR: usbhost_registerclass failed: %d\n", ret);
      unregister_driver(USBIP_STUB_DEVPATH);
      return ret;
    }

  uinfo("USB/IP stub ready with %d device slots\n",
        CONFIG_USBIP_STUB_NDEVS);
  return OK;
}
