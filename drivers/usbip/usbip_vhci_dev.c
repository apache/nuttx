/****************************************************************************
 * drivers/usbip/usbip_vhci_dev.c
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

#include <nuttx/fs/fs.h>
#include <nuttx/usb/usbip.h>

#include "usbip_common.h"
#include "usbip_vhci.h"

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int usbip_vhci_ioctl(FAR struct file *filep, int cmd,
                            unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct file_operations g_usbip_vhci_fops =
{
  NULL,               /* open */
  NULL,               /* close */
  NULL,               /* read */
  NULL,               /* write */
  NULL,               /* seek */
  usbip_vhci_ioctl,   /* ioctl */
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: usbip_vhci_ioctl
 ****************************************************************************/

static int usbip_vhci_ioctl(FAR struct file *filep, int cmd,
                            unsigned long arg)
{
  int ret;

  switch (cmd)
    {
      case USBIPIOC_VHCI_ATTACH:
        {
          FAR struct usbip_attach_s *attach =
                                (FAR struct usbip_attach_s *)arg;

          if (attach == NULL)
            {
              return -EINVAL;
            }

          ret = usbip_vhci_attach(attach);
        }
        break;

      case USBIPIOC_VHCI_DETACH:
        {
          FAR struct usbip_detach_s *detach =
                                (FAR struct usbip_detach_s *)arg;

          if (detach == NULL)
            {
              return -EINVAL;
            }

          ret = usbip_vhci_detach(detach->port);
        }
        break;

      case USBIPIOC_VHCI_NPORTS:
        {
          FAR int *nports = (FAR int *)arg;

          if (nports == NULL)
            {
              return -EINVAL;
            }

          *nports = CONFIG_USBIP_VHCI_NPORTS;
          ret     = OK;
        }
        break;

      case USBIPIOC_VHCI_PORTINFO:
        {
          FAR struct usbip_portinfo_s *info =
                                (FAR struct usbip_portinfo_s *)arg;

          if (info == NULL)
            {
              return -EINVAL;
            }

          ret = usbip_vhci_portinfo(info);
        }
        break;

      case USBIPIOC_VHCI_DEVLIST:
        {
          FAR struct usbip_devlist_s *list =
                                (FAR struct usbip_devlist_s *)arg;

          if (list == NULL || list->maxdevs < 0 ||
              (list->maxdevs > 0 && list->devs == NULL))
            {
              return -EINVAL;
            }

          ret = usbip_vhci_devlist(list);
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
 * Name: usbip_vhci_devinit
 ****************************************************************************/

int usbip_vhci_devinit(void)
{
  int ret;

  ret = register_driver(USBIP_VHCI_DEVPATH, &g_usbip_vhci_fops, 0666, NULL);
  if (ret < 0)
    {
      uerr("ERROR: Failed to register %s: %d\n",
           USBIP_VHCI_DEVPATH, ret);
    }

  return ret;
}
