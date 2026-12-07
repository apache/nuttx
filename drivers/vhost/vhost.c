/****************************************************************************
 * drivers/vhost/vhost.c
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

#include <nuttx/debug.h>

#include <string.h>
#include <strings.h>

#include <nuttx/fs/fs.h>
#include <nuttx/kmalloc.h>
#include <nuttx/list.h>
#include <nuttx/mutex.h>
#include <nuttx/nuttx.h>
#include <nuttx/percpu.h>
#include <nuttx/queue.h>
#include <nuttx/wqueue.h>
#include <nuttx/vhost/vhost.h>
#include <nuttx/virtio/virtio-ping.h>

#ifdef CONFIG_DRIVERS_VHOST_NET
#  include "vhost-net.h"
#endif

#include "vhost-blk.h"
#include "vhost-can.h"
#include "vhost-crypto.h"
#include "vhost-gpio.h"
#include "vhost-i2c.h"
#include "vhost-ping.h"
#include "vhost-spi.h"
#include "vhost-serial.h"
#include "vhost-rng.h"
#include "vhost-rpmb.h"
#include "vhost-rpmsg.h"
#include "vhost-rtc.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define VHOST_DEFERED_PROBE_PERIOD MSEC2TICK(100)

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct vhost_bus_s
{
  mutex_t           lock;           /* Lock for the list */
  struct dq_queue_s device;         /* Wait match vhost device list */
  struct dq_queue_s defered_device; /* Deferred vhost device list */
  struct dq_queue_s driver;         /* Vhost driver list */
  struct work_s     defered_work;   /* Deferred probe work */
};

struct vhost_device_item_s
{
  struct dq_entry_s    node;    /* List node */
  struct vhost_device *device;  /* Pointer to the vhost device */
  struct vhost_driver *driver;  /* Pointer to the vhost driver that
                                 * matched with current vhost device
                                 */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int vhost_dev_ioctl(FAR struct file *filep, int cmd,
                           unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct file_operations g_vhost_dev_ops =
{
  NULL,             /* open */
  NULL,             /* close */
  NULL,             /* read */
  NULL,             /* write */
  NULL,             /* seek */
  vhost_dev_ioctl,  /* ioctl */
};

static DEFINE_PER_CPU_BMP(struct vhost_bus_s, g_vhost_bus) =
{
  .lock = NXMUTEX_INITIALIZER,
};
#define g_vhost_bus this_cpu_var_bmp(g_vhost_bus)

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: vhost_dump_device
 ****************************************************************************/

static int vhost_dump_device(FAR struct vhost_device_item_s *item,
                             FAR const char *name)
{
  FAR struct vhost_device *hdev = item->device;
  FAR const char *dev_name;
  unsigned int i;

  dev_name = virtio_dev_name(hdev->id.device);
  dev_name = dev_name == NULL ? "unknown" : dev_name;

  /* Apply type filter if specified, "all" means no filter */

  if (strcasecmp(name, "all") != 0 && strcasecmp(dev_name, name) != 0)
    {
      return 0;
    }

  _emerg("  [%s] id=%" PRIu32 " hdev=%p driver=%p priv=%p\n",
         dev_name, hdev->id.device, hdev, item->driver, hdev->priv);

  /* Call driver-specific dump if available */

  if (item->driver && item->driver->dump)
    {
      item->driver->dump(hdev);
    }

  /* Dump virtqueue information */

  for (i = 0; i < hdev->vrings_num; i++)
    {
      virtqueue_dump(hdev->vrings_info[i].vq);
    }

  return 1;
}

/****************************************************************************
 * Name: vhost_dump
 ****************************************************************************/

static void vhost_dump(FAR const char *name)
{
  FAR struct vhost_device_item_s *item;
  int count = 0;
  int ret;

  _emerg("VHost devices:\n");

  name = name == NULL ? "all" : name;
  ret = nxmutex_lock(&g_vhost_bus.lock);
  if (ret < 0)
    {
      _emerg("  Failed to acquire lock\n");
      return;
    }

  dq_for_every_entry(&g_vhost_bus.device, item,
                     struct vhost_device_item_s, node)
    {
      count += vhost_dump_device(item, name);
    }

  dq_for_every_entry(&g_vhost_bus.defered_device, item,
                     struct vhost_device_item_s, node)
    {
      count += vhost_dump_device(item, name);
    }

  if (count == 0)
    {
      _emerg("  No devices of type '%s' found\n", name);
    }

  nxmutex_unlock(&g_vhost_bus.lock);
}

/****************************************************************************
 * Name: vhost_dev_ioctl
 ****************************************************************************/

static int vhost_dev_ioctl(FAR struct file *filep, int cmd,
                           unsigned long arg)
{
  int ret = -ENOTTY;

  switch (cmd)
    {
      case VHOSTIOC_DUMP:
        vhost_dump((FAR const char *)(uintptr_t)arg);
        ret = OK;
        break;

#ifdef CONFIG_DRIVERS_VHOST_PING
      case VHOSTIOC_PING:
        ret = vhost_ping((FAR const struct vhost_ping_s *)
                         (uintptr_t)arg);
        break;
#endif

      default:
        break;
    }

  return ret;
}

/****************************************************************************
 * Name: vhost_status_driver_ok
 ****************************************************************************/

static bool vhost_status_driver_ok(FAR struct vhost_device *hdev)
{
  bool driver_ok = false;
  uint8_t status;
  int ret;

  ret = vhost_get_status(hdev, &status);
  if (ret)
    {
      return driver_ok;
    }

  /* Busy wait until the remote is ready */

  if (status & VIRTIO_CONFIG_STATUS_NEEDS_RESET)
    {
      vhost_set_status(hdev, 0);
    }
  else if (status & VIRTIO_CONFIG_STATUS_DRIVER_OK)
    {
      driver_ok = true;
    }

  return driver_ok;
}

/****************************************************************************
 * Name: vhost_defered_probe_work
 ****************************************************************************/

static void vhost_defered_probe_work(FAR void *arg)
{
  FAR struct vhost_device_item_s *item;
  FAR struct vhost_device_item_s *tmp;
  FAR struct vhost_driver *driver;

  nxmutex_lock(&g_vhost_bus.lock);

  dq_for_every_entry_safe(&g_vhost_bus.defered_device, item, tmp,
                          struct vhost_device_item_s, node)
    {
      if (!vhost_status_driver_ok(item->device))
        {
          vhosterr("device is not ok device=%p\n", item->device);
          continue;
        }

      /* Vhost device (virtio driver) status has been OK, move it to the
       * normal device list
       */

      dq_rem(&item->node, &g_vhost_bus.defered_device);
      dq_addlast(&item->node, &g_vhost_bus.device);
      dq_for_every_entry(&g_vhost_bus.driver, driver,
                         struct vhost_driver, node)
        {
          if (item->device->id.device == driver->device)
            {
              item->device->priv = driver;
              if (driver->probe(item->device) >= 0)
                {
                  vhosterr("device probe success device=%p\n", item->device);
                  item->driver = driver;
                  break;
                }
            }
        }
    }

  if (!dq_empty(&g_vhost_bus.defered_device))
    {
      work_queue(LPWORK, &g_vhost_bus.defered_work, vhost_defered_probe_work,
                 NULL, VHOST_DEFERED_PROBE_PERIOD);
    }

  nxmutex_unlock(&g_vhost_bus.lock);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: vhost_get_vq_buf
 ****************************************************************************/

int vhost_get_vq_buffers(FAR struct virtqueue *vq,
                         FAR struct virtqueue_buf *vb, size_t vbsize,
                         FAR size_t *vbcnt)
{
  FAR void *buf;
  uint16_t head;
  uint16_t idx;
  uint32_t len;
  size_t i;

  DEBUGASSERT(vb != NULL && vbsize >= 1 && vbcnt != NULL);

  buf = virtqueue_get_first_avail_buffer(vq, &head, &len);
  if (buf == NULL)
    {
      return -ENOMEM;
    }

  vb[0].buf = buf;
  vb[0].len = len;

  for (i = 1, idx = head; ; i++)
    {
      buf = virtqueue_get_next_avail_buffer(vq, idx, &idx, &len);
      if (buf == NULL)
        {
          break;
        }
      else if (i >= vbsize)
        {
          vhosterr("vbsize %zu is not enough\n", vbsize);
          return -EINVAL;
        }

      vb[i].buf = buf;
      vb[i].len = len;
    }

  *vbcnt = i;
  return head;
}

/****************************************************************************
 * Name: vhost_get_vq_buffers_pa
 *
 * Description:
 *   Like vhost_get_vq_buffers(), but returns the untranslated 64-bit
 *   descriptor addresses instead of CPU pointers.  Needed when the peer
 *   driver posts buffers beyond the CPU's directly addressable range
 *   (the pointer-based API would silently truncate the address).
 *
 *   The caller completes the chain with virtqueue_add_consumed_buffer()
 *   using the returned head index, exactly as with the pointer API.
 *
 ****************************************************************************/

int vhost_get_vq_buffers_pa(FAR struct virtqueue *vq,
                            FAR struct vhost_buf_s *vb, size_t vbsize,
                            FAR size_t *vbcnt)
{
  uint16_t head;
  uint16_t idx;
  size_t i = 0;

  DEBUGASSERT(vb != NULL && vbsize >= 1 && vbcnt != NULL);

  atomic_thread_fence(memory_order_acquire);

  /* The avail ring is written by the peer driver.  On systems without
   * hardware coherency between the two sides the vring memory must be
   * mapped non-cacheable (or otherwise synchronized) for these reads to
   * observe the peer's updates.
   */

  if (vq->vq_available_idx == vq->vq_ring.avail->idx)
    {
      return -ENOMEM;
    }

  head = vq->vq_ring.avail->ring[vq->vq_available_idx++ &
                                 (vq->vq_nentries - 1)];

  for (idx = head; ; )
    {
      if (i >= vbsize || i >= vq->vq_nentries)
        {
          /* Chain longer than the caller's array (or malformed and
           * looping): complete it untouched so the ring slot returns to
           * the peer rather than leaking, and report the drop.
           */

          vhosterr("descriptor chain exceeds vbsize %zu, dropped\n",
                   vbsize);
          virtqueue_add_consumed_buffer(vq, head, 0);
          return -EINVAL;
        }

      vb[i].addr = vq->vq_ring.desc[idx].addr;
      vb[i].len  = vq->vq_ring.desc[idx].len;
      i++;

      if (!(vq->vq_ring.desc[idx].flags & VRING_DESC_F_NEXT))
        {
          break;
        }

      idx = vq->vq_ring.desc[idx].next;
    }

  *vbcnt = i;
  return head;
}

/****************************************************************************
 * Name: vhost_foreach_device
 ****************************************************************************/

int vhost_foreach_device(uint32_t id, vhost_foreach_t handler,
                         FAR void *arg)
{
  FAR struct vhost_device_item_s *item;
  int ret;

  DEBUGASSERT(handler != NULL);

  ret = nxmutex_lock(&g_vhost_bus.lock);
  if (ret < 0)
    {
      return ret;
    }

  /* Only the probed list is walked: a deferred device has no driver yet, so
   * hdev->priv does not hold a driver context.
   */

  dq_for_every_entry(&g_vhost_bus.device, item,
                     struct vhost_device_item_s, node)
    {
      if (item->driver == NULL || item->device->id.device != id)
        {
          continue;
        }

      ret = handler(item->device, arg);
      if (ret < 0)
        {
          break;
        }
    }

  nxmutex_unlock(&g_vhost_bus.lock);
  return ret;
}

/****************************************************************************
 * Name: vhost_register_driver
 ****************************************************************************/

int vhost_register_driver(FAR struct vhost_driver *driver)
{
  FAR struct vhost_device_item_s *item;
  int ret;

  DEBUGASSERT(driver != NULL && driver->probe != NULL &&
              driver->remove != NULL);

  ret = nxmutex_lock(&g_vhost_bus.lock);
  if (ret < 0)
    {
      return ret;
    }

  /* Add the driver to the vhost_bus driver list */

  dq_addlast(&driver->node, &g_vhost_bus.driver);

  /* Match all the devices has registered in the vhost_bus */

  dq_for_every_entry(&g_vhost_bus.device, item, struct vhost_device_item_s,
                     node)
    {
      if (item->driver == NULL && driver->device == item->device->id.device)
        {
          /* If found the device in the device list, call driver probe,
           * if probe success, assign item->driver to indicate the device
           * matched.
           */

          item->device->priv = driver;
          if (driver->probe(item->device) >= 0)
            {
              item->driver = driver;
            }
        }
    }

  nxmutex_unlock(&g_vhost_bus.lock);
  return ret;
}

/****************************************************************************
 * Name: vhost_unregister_driver
 ****************************************************************************/

int vhost_unregister_driver(FAR struct vhost_driver *driver)
{
  FAR struct vhost_device_item_s *item;
  int ret;

  DEBUGASSERT(driver != NULL);

  ret = nxmutex_lock(&g_vhost_bus.lock);
  if (ret < 0)
    {
      return ret;
    }

  /* Find all the devices matched with driver in device list */

  dq_for_every_entry(&g_vhost_bus.device, item, struct vhost_device_item_s,
                     node)
    {
      if (item->driver == driver)
        {
          /* 1. Call driver remove function;
           * 2. Mark item->driver NULL to indicate the device unmatched;
           */

          driver->remove(item->device);
          item->driver = NULL;
        }
    }

  /* Remove the driver from the driver list */

  dq_rem(&driver->node, &g_vhost_bus.driver);

  nxmutex_unlock(&g_vhost_bus.lock);
  return ret;
}

/****************************************************************************
 * Name: vhost_register_device
 ****************************************************************************/

int vhost_register_device(FAR struct vhost_device *device)
{
  FAR struct vhost_device_item_s *item;
  FAR struct vhost_driver *driver;
  int ret;

  item = kmm_zalloc(sizeof(*item));
  if (item == NULL)
    {
      return -ENOMEM;
    }

  item->device = device;

  ret = nxmutex_lock(&g_vhost_bus.lock);
  if (ret < 0)
    {
      kmm_free(item);
      return ret;
    }

  /* 1. Add device to deferred device list if virtio driver not OK;
   * 2. Add device to the normal device list and try to probe the driver
   *    if virtio driver has been OK.
   */

  if (!vhost_status_driver_ok(device))
    {
      dq_addlast(&item->node, &g_vhost_bus.defered_device);
      if (dq_is_singular(&g_vhost_bus.defered_device))
        {
          work_queue(LPWORK, &g_vhost_bus.defered_work,
                      vhost_defered_probe_work, NULL,
                      VHOST_DEFERED_PROBE_PERIOD);
        }
    }
  else
    {
      dq_addlast(&item->node, &g_vhost_bus.device);

      /* Match the driver has registered in the vhost_bus */

      dq_for_every_entry(&g_vhost_bus.driver, driver, struct vhost_driver,
                         node)
        {
          if (driver->device == device->id.device)
            {
              /* If found the driver in the driver list, call driver probe,
               * if probe success, assign item->driver to indicate the device
               * matched.
               */

              device->priv = driver;
              if (driver->probe(device) >= 0)
                {
                  item->driver = driver;
                }

              break;
            }
        }
    }

  nxmutex_unlock(&g_vhost_bus.lock);
  return ret;
}

/****************************************************************************
 * Name: vhost_unregister_device
 ****************************************************************************/

int vhost_unregister_device(FAR struct vhost_device *device)
{
  FAR struct vhost_device_item_s *item;
  int ret;

  ret = nxmutex_lock(&g_vhost_bus.lock);
  if (ret < 0)
    {
      return ret;
    }

  /* Find the device in device list */

  dq_for_every_entry(&g_vhost_bus.device, item, struct vhost_device_item_s,
                     node)
    {
      if (item->device == device)
        {
          /* Call driver remove */

          if (item->driver)
            {
              item->driver->remove(item->device);
            }

          /* Remove the device from the device list and free memory */

          dq_rem(&item->node, &g_vhost_bus.device);
          kmm_free(item);
          goto out;
        }
    }

  dq_for_every_entry(&g_vhost_bus.defered_device, item,
                     struct vhost_device_item_s, node)
    {
      if (item->device == device)
        {
          dq_rem(&item->node, &g_vhost_bus.defered_device);
          kmm_free(item);
          goto out;
        }
    }

out:
  nxmutex_unlock(&g_vhost_bus.lock);
  return ret;
}

/****************************************************************************
 * Name: vhost_register_drivers
 ****************************************************************************/

void vhost_register_drivers(void)
{
  struct metal_init_params params = METAL_INIT_DEFAULTS;
  int ret;

  ret = metal_init(&params);
  if (ret < 0)
    {
      vhosterr("metal_init failed, ret=%d\n", ret);
    }

#ifdef CONFIG_DRIVERS_VHOST_NET
  ret = vhost_register_net_driver();
  if (ret < 0)
    {
      vhosterr("vhost_register_net_driver failed, ret=%d\n", ret);
    }
#endif

  /* Register vhost character device */

  ret = register_driver("/dev/vhost", &g_vhost_dev_ops, 0200, NULL);
  if (ret < 0)
    {
      vhosterr("register_driver /dev/vhost failed, ret=%d\n", ret);
    }

#ifdef CONFIG_DRIVERS_VHOST_BLK
  ret = vhost_register_blk_driver();
  if (ret < 0)
    {
      vhosterr("vhost_register_blk_driver failed, ret=%d\n", ret);
    }
#endif

#ifdef CONFIG_DRIVERS_VHOST_CAN
  ret = vhost_register_can_driver();
  if (ret < 0)
    {
      vhosterr("vhost_register_can_driver failed, ret=%d\n", ret);
    }
#endif

#ifdef CONFIG_DRIVERS_VHOST_I2C
  ret = vhost_register_i2c_driver();
  if (ret < 0)
    {
      vhosterr("vhost_register_i2c_driver failed, ret=%d\n", ret);
    }
#endif

#ifdef CONFIG_DRIVERS_VHOST_SPI
  ret = vhost_register_spi_driver();
  if (ret < 0)
    {
      vhosterr("vhost_register_spi_driver failed, ret=%d\n", ret);
    }
#endif

#ifdef CONFIG_DRIVERS_VHOST_GPIO
  ret = vhost_register_gpio_driver();
  if (ret < 0)
    {
      vhosterr("vhost_register_gpio_driver failed, ret=%d\n", ret);
    }
#endif

#ifdef CONFIG_DRIVERS_VHOST_RPMB
  ret = vhost_register_rpmb_driver();
  if (ret < 0)
    {
      vhosterr("vhost_register_rpmb_driver failed, ret=%d\n", ret);
    }
#endif

#ifdef CONFIG_DRIVERS_VHOST_PING
  ret = vhost_register_ping_driver();
  if (ret < 0)
    {
      vhosterr("vhost_register_ping_driver failed, ret=%d\n", ret);
    }
#endif

#ifdef CONFIG_DRIVERS_VHOST_RNG
  ret = vhost_register_rng_driver();
  if (ret < 0)
    {
      vhosterr("vhost_register_rng_driver failed, ret=%d\n", ret);
    }
#endif

#ifdef CONFIG_DRIVERS_VHOST_CRYPTO
  ret = vhost_register_crypto_driver();
  if (ret < 0)
    {
      vhosterr("vhost_register_crypto_driver failed, ret=%d\n", ret);
    }
#endif

#ifdef CONFIG_DRIVERS_VHOST_RTC
  ret = vhost_register_rtc_driver();
  if (ret < 0)
    {
      vhosterr("vhost_register_rtc_driver failed, ret=%d\n", ret);
    }
#endif

#ifdef CONFIG_DRIVERS_VHOST_RPMSG
  ret = vhost_register_rpmsg_driver();
  if (ret < 0)
    {
      vhosterr("vhost_register_rpmsg_driver failed, ret=%d\n", ret);
    }
#endif

#ifdef CONFIG_DRIVERS_VHOST_SERIAL
  ret = vhost_register_serial_driver();
  if (ret < 0)
    {
      vhosterr("vhost_register_serial_driver failed, ret=%d\n", ret);
    }
#endif

  UNUSED(ret);
}
