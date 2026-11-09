/****************************************************************************
 * drivers/usbhost/usbhost_procfs.c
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

#include <assert.h>
#include <debug.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include <nuttx/fs/procfs.h>
#include <nuttx/kmalloc.h>
#include <nuttx/list.h>
#include <nuttx/mutex.h>
#include <nuttx/usb/usb.h>
#include <nuttx/usb/usbhost.h>

#include "usbhost_procfs.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Seven tiers of three-digit port numbers plus separators */

#define USBHOST_PROCFS_PATHLEN    32
#define USBHOST_PROCFS_NAMELEN    (5 + USBHOST_PROCFS_PATHLEN)
#define USBHOST_PROCFS_NATTRS     21

#ifdef CONFIG_USBHOST_PROCFS_STRINGS
#  define USBHOST_PROCFS_STRLEN   (CONFIG_USBHOST_PROCFS_STRLEN + 1)
#  define USBHOST_PROCFS_LANGID   0x0409
#  define USBHOST_PROCFS_NSTRINGS 3
#endif

#define USBHOST_PROCFS_OFFSET(f)   offsetof(struct usbhost_procfs_dev_s, f)

/* Attribute types.  Below USBHOST_PROCFS_UINT8 the attribute is a string:
 * USBHOST_PROCFS_STR for one in the record, otherwise the offset of its
 * string index in the device descriptor.
 */

#define USBHOST_PROCFS_STR         0
#define USBHOST_PROCFS_STRINDEX(f) offsetof(struct usb_devdesc_s, f)
#define USBHOST_PROCFS_UINT8       254
#define USBHOST_PROCFS_UINT16      255

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* The attribute values are kept in the record; the procfs entries read
 * them in place.
 */

struct usbhost_procfs_dev_s
{
  struct list_node node;
  char name[USBHOST_PROCFS_NAMELEN];         /* "<bus>-<devpath>" */
  char devpath[USBHOST_PROCFS_PATHLEN];
  char version[8];                           /* bcdUSB as "%2x.%02x" */
  char speed[8];                             /* In Mbit/s */
  uint8_t busnum;
  uint8_t devnum;
  uint8_t classid;
  uint8_t subclass;
  uint8_t protocol;
  uint8_t mxpacketsize;
  uint8_t nconfigs;
  uint8_t cfgvalue;
  uint8_t ninterfaces;
  uint8_t cfgattr;
  uint16_t vendor;
  uint16_t product;
  uint16_t device;
  uint16_t maxpower;                         /* In mA */
  FAR struct procfs_entry_s *attrs[USBHOST_PROCFS_NATTRS];
  int nattrs;                                /* Entries used in attrs */
#ifdef CONFIG_USBHOST_PROCFS_STRINGS
  char str[USBHOST_PROCFS_NSTRINGS][USBHOST_PROCFS_STRLEN];
#endif
  size_t desclen;
  uint8_t desc[1];                           /* Device + config descriptor */
};

struct usbhost_procfs_attr_s
{
  FAR const char *name;                      /* Attribute file name */
  FAR const char *fmt;                       /* Its format in Linux sysfs */
  uint8_t type;                              /* USBHOST_PROCFS_* */
  uint16_t offset;                           /* Value in the record */
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* The attributes with the names and value formats of Linux sysfs */

static const struct usbhost_procfs_attr_s g_usbhost_procfs_attrs[] =
{
  { "busnum",              "%u\n",   USBHOST_PROCFS_UINT8,
    USBHOST_PROCFS_OFFSET(busnum) },
  { "devnum",              "%u\n",   USBHOST_PROCFS_UINT8,
    USBHOST_PROCFS_OFFSET(devnum) },
  { "devpath",             NULL,     USBHOST_PROCFS_STR,
    USBHOST_PROCFS_OFFSET(devpath) },
  { "speed",               NULL,     USBHOST_PROCFS_STR,
    USBHOST_PROCFS_OFFSET(speed) },
  { "version",             NULL,     USBHOST_PROCFS_STR,
    USBHOST_PROCFS_OFFSET(version) },
  { "idVendor",            "%04x\n", USBHOST_PROCFS_UINT16,
    USBHOST_PROCFS_OFFSET(vendor) },
  { "idProduct",           "%04x\n", USBHOST_PROCFS_UINT16,
    USBHOST_PROCFS_OFFSET(product) },
  { "bcdDevice",           "%04x\n", USBHOST_PROCFS_UINT16,
    USBHOST_PROCFS_OFFSET(device) },
  { "bDeviceClass",        "%02x\n", USBHOST_PROCFS_UINT8,
    USBHOST_PROCFS_OFFSET(classid) },
  { "bDeviceSubClass",     "%02x\n", USBHOST_PROCFS_UINT8,
    USBHOST_PROCFS_OFFSET(subclass) },
  { "bDeviceProtocol",     "%02x\n", USBHOST_PROCFS_UINT8,
    USBHOST_PROCFS_OFFSET(protocol) },
  { "bMaxPacketSize0",     "%u\n",   USBHOST_PROCFS_UINT8,
    USBHOST_PROCFS_OFFSET(mxpacketsize) },
  { "bNumConfigurations",  "%u\n",   USBHOST_PROCFS_UINT8,
    USBHOST_PROCFS_OFFSET(nconfigs) },
  { "bConfigurationValue", "%u\n",   USBHOST_PROCFS_UINT8,
    USBHOST_PROCFS_OFFSET(cfgvalue) },
  { "bNumInterfaces",      "%2u\n",  USBHOST_PROCFS_UINT8,
    USBHOST_PROCFS_OFFSET(ninterfaces) },
  { "bmAttributes",        "%2x\n",  USBHOST_PROCFS_UINT8,
    USBHOST_PROCFS_OFFSET(cfgattr) },
  { "bMaxPower",           "%umA\n", USBHOST_PROCFS_UINT16,
    USBHOST_PROCFS_OFFSET(maxpower) },
#ifdef CONFIG_USBHOST_PROCFS_STRINGS
  { "manufacturer",        NULL,     USBHOST_PROCFS_STRINDEX(imfgr),
    USBHOST_PROCFS_OFFSET(str[0]) },
  { "product",             NULL,     USBHOST_PROCFS_STRINDEX(iproduct),
    USBHOST_PROCFS_OFFSET(str[1]) },
  { "serial",              NULL,     USBHOST_PROCFS_STRINDEX(serno),
    USBHOST_PROCFS_OFFSET(str[2]) },
#endif
};

static struct list_node g_usbhost_procfs_list =
  LIST_INITIAL_VALUE(g_usbhost_procfs_list);
static mutex_t g_usbhost_procfs_lock = NXMUTEX_INITIALIZER;

/* Indexed by USB_SPEED_*, in the units of the Linux sysfs speed attribute */

static FAR const char * const g_usbhost_procfs_speeds[] =
{
  "unknown", "1.5", "12", "480", "480", "5000", "10000"
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static uint16_t usbhost_procfs_getle16(FAR const uint8_t *val)
{
  return (uint16_t)val[1] << 8 | val[0];
}

/****************************************************************************
 * Name: usbhost_procfs_path
 ****************************************************************************/

static FAR const char *
usbhost_procfs_path(FAR struct usbhost_procfs_dev_s *dev,
                    FAR const char *attr, FAR char *path, size_t len)
{
  snprintf(path, len, "usb/%s/%s", dev->name, attr);
  return path;
}

/****************************************************************************
 * Name: usbhost_procfs_keep
 *
 * Description:
 *   Remember an attribute entry so that it is removed with the device.  A
 *   failure to create one only leaves the attribute out.
 *
 ****************************************************************************/

static void usbhost_procfs_keep(FAR struct usbhost_procfs_dev_s *dev,
                                FAR struct procfs_entry_s *entry)
{
  if (entry != NULL)
    {
      DEBUGASSERT(dev->nattrs < USBHOST_PROCFS_NATTRS);
      dev->attrs[dev->nattrs++] = entry;
    }
}

/****************************************************************************
 * Name: usbhost_procfs_blob
 ****************************************************************************/

static void usbhost_procfs_blob(FAR struct usbhost_procfs_dev_s *dev,
                                FAR const char *attr,
                                FAR const void *data, size_t len)
{
  char path[USBHOST_PROCFS_NAMELEN + 32];

  usbhost_procfs_keep(dev, procfs_create_blob(usbhost_procfs_path(dev, attr,
                           path, sizeof(path)), 0444, data, len));
}

#ifdef CONFIG_USBHOST_PROCFS_STRINGS
/****************************************************************************
 * Name: usbhost_procfs_strings
 *
 * Description:
 *   Read the device strings of g_usbhost_procfs_attrs into the record.  The
 *   enumeration data buffer still holds the configuration descriptor the
 *   class driver is about to parse, so a buffer of our own is used.
 *
 ****************************************************************************/

static void usbhost_procfs_strings(FAR struct usbhost_procfs_dev_s *dev,
                                   FAR struct usbhost_hubport_s *hport,
                                   FAR struct usb_ctrlreq_s *ctrlreq,
                                   FAR const struct usb_devdesc_s *devdesc)
{
  FAR uint8_t *buffer;
  size_t buflen;
  size_t i;

  if (DRVR_ALLOC(hport->drvr, &buffer, &buflen) < 0)
    {
      return;
    }

  /* usbhost_getstring() asks for the longest possible descriptor */

  for (i = 0; buflen >= UINT8_MAX && i < nitems(g_usbhost_procfs_attrs);
       i++)
    {
      FAR const struct usbhost_procfs_attr_s *attr =
        &g_usbhost_procfs_attrs[i];

      if (attr->type != USBHOST_PROCFS_STR &&
          attr->type < USBHOST_PROCFS_UINT8)
        {
          FAR char *str = (FAR char *)dev + attr->offset;

          if (usbhost_getstring(hport, ctrlreq, buffer,
                                ((FAR const uint8_t *)devdesc)[attr->type],
                                USBHOST_PROCFS_LANGID, str,
                                USBHOST_PROCFS_STRLEN) < 0)
            {
              str[0] = '\0';
            }
        }
    }

  DRVR_FREE(hport->drvr, buffer);
}
#endif

/****************************************************************************
 * Name: usbhost_procfs_attrs
 *
 * Description:
 *   Publish the attributes of g_usbhost_procfs_attrs.  A device string the
 *   device does not have gets no attribute.
 *
 ****************************************************************************/

static void usbhost_procfs_attrs(FAR struct usbhost_procfs_dev_s *dev)
{
  char path[USBHOST_PROCFS_NAMELEN + 32];
  size_t i;

  for (i = 0; i < nitems(g_usbhost_procfs_attrs); i++)
    {
      FAR const struct usbhost_procfs_attr_s *attr =
        &g_usbhost_procfs_attrs[i];
      FAR void *value = (FAR uint8_t *)dev + attr->offset;
      FAR struct procfs_entry_s *entry = NULL;

      usbhost_procfs_path(dev, attr->name, path, sizeof(path));

      switch (attr->type)
        {
          case USBHOST_PROCFS_UINT8:
            entry = procfs_create_uint8(path, 0444, value, attr->fmt);
            break;

          case USBHOST_PROCFS_UINT16:
            entry = procfs_create_uint16(path, 0444, value, attr->fmt);
            break;

          default:
            if (attr->type == USBHOST_PROCFS_STR ||
                *(FAR const char *)value != '\0')
              {
                entry = procfs_create_str(path, 0444, value, attr->fmt);
              }
            break;
        }

      usbhost_procfs_keep(dev, entry);
    }
}

/****************************************************************************
 * Name: usbhost_procfs_free
 *
 * Description:
 *   Remove the files of a device record and free it.  The caller must hold
 *   g_usbhost_procfs_lock and have unlinked the record.
 *
 ****************************************************************************/

static void usbhost_procfs_free(FAR struct usbhost_procfs_dev_s *dev)
{
  while (dev->nattrs > 0)
    {
      procfs_remove(dev->attrs[--dev->nattrs]);
    }

  kmm_free(dev);
}

/****************************************************************************
 * Name: usbhost_procfs_busnum
 *
 * Description:
 *   Return the one-based bus number of the controller owning hport.
 *
 ****************************************************************************/

static uint8_t usbhost_procfs_busnum(FAR struct usbhost_hubport_s *hport)
{
#ifdef CONFIG_USBHOST_HUB
  while (hport->parent != NULL)
    {
      hport = hport->parent;
    }
#endif

  return ((FAR struct usbhost_roothubport_s *)hport)->bus + 1;
}

/****************************************************************************
 * Name: usbhost_procfs_devpath
 *
 * Description:
 *   Format the dot-separated, one-based port path from the root hub.
 *
 ****************************************************************************/

static void usbhost_procfs_devpath(FAR struct usbhost_hubport_s *hport,
                                   FAR char *buf, size_t buflen)
{
  uint8_t ports[8];
  size_t len = 0;
  int n = 0;

#ifdef CONFIG_USBHOST_HUB
  for (; hport != NULL && n < nitems(ports); hport = hport->parent)
#endif
    {
      ports[n++] = hport->port + 1;
    }

  buf[0] = '\0';
  while (n-- > 0 && len < buflen)
    {
      len += snprintf(buf + len, buflen - len, len > 0 ? ".%u" : "%u",
                      ports[n]);
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: usbhost_procfs_add
 ****************************************************************************/

void usbhost_procfs_add(FAR struct usbhost_hubport_s *hport,
                        FAR struct usb_ctrlreq_s *ctrlreq,
                        FAR const struct usb_devdesc_s *devdesc,
                        FAR const uint8_t *cfgdesc, size_t cfglen)
{
  FAR const struct usb_cfgdesc_s *cfg =
    (FAR const struct usb_cfgdesc_s *)cfgdesc;
  FAR struct usbhost_procfs_dev_s *dev;
  FAR struct usbhost_procfs_dev_s *tmp;
  uint16_t bcd;

  DEBUGASSERT(hport != NULL && devdesc != NULL && cfgdesc != NULL &&
              cfglen >= USB_SIZEOF_CFGDESC);

  dev = kmm_zalloc(sizeof(*dev) + USB_SIZEOF_DEVDESC + cfglen);
  if (dev == NULL)
    {
      uerr("ERROR: no memory for the procfs record\n");
      return;
    }

  dev->busnum       = usbhost_procfs_busnum(hport);
  dev->devnum       = hport->funcaddr;
  dev->classid      = devdesc->classid;
  dev->subclass     = devdesc->subclass;
  dev->protocol     = devdesc->protocol;
  dev->mxpacketsize = devdesc->mxpacketsize;
  dev->nconfigs     = devdesc->nconfigs;
  dev->cfgvalue     = cfg->cfgvalue;
  dev->ninterfaces  = cfg->ninterfaces;
  dev->cfgattr      = cfg->attr;
  bcd               = usbhost_procfs_getle16(devdesc->usb);
  dev->vendor       = usbhost_procfs_getle16(devdesc->vendor);
  dev->product      = usbhost_procfs_getle16(devdesc->product);
  dev->device       = usbhost_procfs_getle16(devdesc->device);

  /* bMaxPower is in 2 mA units, or 8 mA units for SuperSpeed */

  dev->maxpower     = cfg->mxpower * (bcd >= 0x0300 ? 8 : 2);
  dev->desclen      = USB_SIZEOF_DEVDESC + cfglen;
  memcpy(dev->desc, devdesc, USB_SIZEOF_DEVDESC);
  memcpy(dev->desc + USB_SIZEOF_DEVDESC, cfgdesc, cfglen);

  snprintf(dev->version, sizeof(dev->version), "%2x.%02x", bcd >> 8,
           bcd & 0xff);
  strlcpy(dev->speed, hport->speed < nitems(g_usbhost_procfs_speeds) ?
          g_usbhost_procfs_speeds[hport->speed] :
          g_usbhost_procfs_speeds[USB_SPEED_UNKNOWN], sizeof(dev->speed));
  usbhost_procfs_devpath(hport, dev->devpath, sizeof(dev->devpath));
  snprintf(dev->name, sizeof(dev->name), "%u-%s", dev->busnum,
           dev->devpath);

  /* The control transfers stay out of the lock, so that the removal of
   * another device does not wait for them.
   */

#ifdef CONFIG_USBHOST_PROCFS_STRINGS
  usbhost_procfs_strings(dev, hport, ctrlreq, devdesc);
#endif

  nxmutex_lock(&g_usbhost_procfs_lock);

  /* A port reused by a new device drops the stale record of a device that
   * vanished without releasing its address.
   */

  list_for_every_entry(&g_usbhost_procfs_list, tmp,
                       struct usbhost_procfs_dev_s, node)
    {
      if ((tmp->busnum == dev->busnum && tmp->devnum == dev->devnum) ||
          strcmp(tmp->name, dev->name) == 0)
        {
          list_delete(&tmp->node);
          usbhost_procfs_free(tmp);
          break;
        }
    }

  usbhost_procfs_attrs(dev);
  usbhost_procfs_blob(dev, "descriptors", dev->desc, dev->desclen);

  list_add_tail(&g_usbhost_procfs_list, &dev->node);
  nxmutex_unlock(&g_usbhost_procfs_lock);
}

/****************************************************************************
 * Name: usbhost_procfs_remove
 ****************************************************************************/

void usbhost_procfs_remove(FAR struct usbhost_hubport_s *hport,
                           uint8_t devnum)
{
  FAR struct usbhost_procfs_dev_s *dev;
  uint8_t busnum = usbhost_procfs_busnum(hport);

  nxmutex_lock(&g_usbhost_procfs_lock);

  list_for_every_entry(&g_usbhost_procfs_list, dev,
                       struct usbhost_procfs_dev_s, node)
    {
      if (dev->busnum == busnum && dev->devnum == devnum)
        {
          list_delete(&dev->node);
          usbhost_procfs_free(dev);
          break;
        }
    }

  nxmutex_unlock(&g_usbhost_procfs_lock);
}
