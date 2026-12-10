/****************************************************************************
 * arch/sim/src/sim/posix/sim_libusb.c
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

#include <errno.h>
#include <sys/types.h>
#include <sys/ioctl.h>

#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <syslog.h>
#include <unistd.h>
#include <fcntl.h>
#include <stdint.h>
#include <pthread.h>

#include <linux/usb/ch9.h>
#include <libusb-1.0/libusb.h>

#include "sim_internal.h"
#include "sim_hostusbhost.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define ERROR(fmt, ...) \
        syslog(LOG_ERR, "sim_libusb: " fmt "\n", ##__VA_ARGS__)
#define INFO(fmt, ...) \
        syslog(LOG_INFO, "sim_libusb: " fmt "\n", ##__VA_ARGS__)
#define DEBUG(fmt, ...)

#define HOST_LIBUSB_EP_NUM(addr)   ((addr) & USB_ENDPOINT_NUMBER_MASK)
#define HOST_LIBUSB_EP_DIR(addr)   ((addr) & USB_ENDPOINT_DIR_MASK)

/* Class and vendor requests are issued synchronously from the class driver's
 * thread, so they must not wait forever for a device that never answers.
 */

#define HOST_LIBUSB_CTRL_TIMEOUT_MS  5000
#define HOST_LIBUSB_NINTERFACES(c) ((c)->bNumInterfaces)
#define HOST_LIBUSB_IFCLASS(i)     ((i)->bInterfaceClass)
#define HOST_LIBUSB_IFSUBCLASS(i)  ((i)->bInterfaceSubClass)

#ifdef CONFIG_SIM_USB_VID
#  define USB_VID               CONFIG_SIM_USB_VID
#else
#  define USB_VID               0x18d1
#endif

#ifdef CONFIG_SIM_USB_PID
#  define USB_PID               CONFIG_SIM_USB_PID
#else
#  define USB_PID               0x4e11
#endif

#define HOST_LIBUSB_FIFO_NUM    8

#define HOST_LIBUSB_FIFO_USED(fifo) \
  ((fifo)->write - (fifo)->read)
#define HOST_LIBUSB_FIFO_PUSH(fifo) \
  ((fifo)->write++)
#define HOST_LIBUSB_FIFO_POP(fifo) \
  ((fifo)->read++)

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct host_libusb_fifo_s
{
  uint16_t                    read;
  uint16_t                    write;
  struct host_usb_datareq_s  *datareq[HOST_LIBUSB_FIFO_NUM];
};

struct host_libusb_hostdev_s
{
  libusb_device                    *priv;
  libusb_device_handle             *handle;
  struct libusb_device_descriptor   dev_desc;
  struct libusb_config_descriptor **config_desc;
  libusb_hotplug_callback_handle    callback_handle;
  struct host_libusb_fifo_s         completed;
  pthread_t                         handle_thread;
  bool                              connected;
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

static libusb_context *g_libusb_context;
static struct host_libusb_hostdev_s g_libusb_dev;
static libusb_device **g_libusb_dev_list;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static void host_libusb_fifoinit(struct host_libusb_fifo_s *fifo)
{
  fifo->write = 0;
  fifo->read = 0;
}

static struct host_usb_datareq_s *
host_libusb_fifopop(struct host_libusb_fifo_s *fifo)
{
  struct host_usb_datareq_s *datareq;
  uint16_t r_idx;

  if (HOST_LIBUSB_FIFO_USED(fifo) == 0)
    {
      return NULL;
    }

  r_idx = fifo->read & (HOST_LIBUSB_FIFO_NUM - 1);

  datareq = fifo->datareq[r_idx];

  fifo->read++;

  return datareq;
}

static bool host_libusb_fifopush(struct host_libusb_fifo_s *fifo,
                                 struct host_usb_datareq_s *datareq)
{
  uint16_t w_idx;

  if (HOST_LIBUSB_FIFO_USED(fifo) == HOST_LIBUSB_FIFO_NUM)
    {
      ERROR("USB get fifo fail");
      return false;
    }

  w_idx = fifo->write & (HOST_LIBUSB_FIFO_NUM - 1);

  fifo->datareq[w_idx] = datareq;

  fifo->write++;

  return true;
}

static void
host_libusb_getctrlreq(struct usb_ctrlrequest *libusb_req,
                       const struct host_usb_ctrlreq_s *host_req)
{
  libusb_req->bRequestType = host_req->type;
  libusb_req->bRequest = host_req->req;
  libusb_req->wValue = host_req->value;
  libusb_req->wIndex = host_req->index;
  libusb_req->wLength = host_req->len;
}

static void host_libusb_ep0transfer_cb(struct libusb_transfer *transfer)
{
  struct host_libusb_hostdev_s *dev = &g_libusb_dev;
  struct host_usb_datareq_s *datareq;
  uint8_t *buffer;

  if (!transfer)
    {
      ERROR("host_libusb_ep0transfer_cb() fail: %s\n",
            host_uninterruptible(libusb_strerror,
            LIBUSB_ERROR_INVALID_PARAM));
      return;
    }

  datareq = (struct host_usb_datareq_s *)transfer->user_data;

  buffer = host_uninterruptible(libusb_control_transfer_get_data, transfer);

  if (transfer->status == LIBUSB_TRANSFER_COMPLETED)
    {
      datareq->success = true;
      datareq->xfer += transfer->actual_length;
      memcpy(datareq->data, buffer, transfer->actual_length);
    }
  else
    {
      datareq->success = false;
    }

  host_uninterruptible_no_return(free, buffer - LIBUSB_CONTROL_SETUP_SIZE);

  host_libusb_fifopush(&dev->completed, datareq);
  host_uninterruptible_no_return(libusb_free_transfer, transfer);
}

static void host_libusb_bulktransfer_cb(struct libusb_transfer *transfer)
{
  struct host_libusb_hostdev_s *dev = &g_libusb_dev;
  struct host_usb_datareq_s *datareq;

  if (!transfer)
    {
      ERROR("host_libusb_bulktransfer_cb() fail: %s\n",
            host_uninterruptible(libusb_strerror,
            LIBUSB_ERROR_INVALID_PARAM));
      return;
    }

  datareq = (struct host_usb_datareq_s *)transfer->user_data;

  if (transfer->status != LIBUSB_TRANSFER_COMPLETED)
    {
      datareq->success = false;
      goto transfer_end;
    }

  datareq->xfer += transfer->actual_length;
  if ((datareq->xfer >= datareq->len) ||
      (datareq->addr & USB_DIR_IN) != 0)
    {
      datareq->success = true;
      goto transfer_end;
    }

  host_uninterruptible_no_return(libusb_fill_bulk_transfer,
                                 transfer, dev->handle, datareq->addr,
                                 datareq->data + datareq->xfer,
                                 datareq->len - datareq->xfer,
                                 host_libusb_bulktransfer_cb,
                                 datareq, 0);
  if (host_uninterruptible(libusb_submit_transfer, transfer) !=
      LIBUSB_SUCCESS)
    {
      datareq->success = false;
      goto transfer_end;
    }

  return;

transfer_end:
  host_libusb_fifopush(&dev->completed, datareq);
  host_uninterruptible_no_return(libusb_free_transfer, transfer);
}

static void host_libusb_inttransfer_cb(struct libusb_transfer *transfer)
{
  struct host_libusb_hostdev_s *dev = &g_libusb_dev;
  struct host_usb_datareq_s *datareq;

  if (!transfer)
    {
      ERROR("host_libusb_inttransfer_cb() fail: %s\n",
            host_uninterruptible(libusb_strerror,
            LIBUSB_ERROR_INVALID_PARAM));
      return;
    }

  datareq = (struct host_usb_datareq_s *)transfer->user_data;

  if (transfer->status == LIBUSB_TRANSFER_COMPLETED)
    {
      datareq->success = true;
      datareq->xfer += transfer->actual_length;
    }
  else
    {
      datareq->success = false;
    }

  host_libusb_fifopush(&dev->completed, datareq);
  host_uninterruptible_no_return(libusb_free_transfer, transfer);
}

#ifndef CONFIG_USBHOST_ISOC_DISABLE
static void host_libusb_isotransfer_cb(struct libusb_transfer *transfer)
{
  struct host_libusb_hostdev_s *dev = &g_libusb_dev;
  struct libusb_iso_packet_descriptor *packet;
  struct host_usb_datareq_s *datareq;
  size_t length;
  int i;

  if (transfer == NULL)
    {
      ERROR("host_libusb_isotransfer_cb() fail: %s\n",
            host_uninterruptible(libusb_strerror,
            LIBUSB_ERROR_INVALID_PARAM));
      return;
    }

  datareq = (struct host_usb_datareq_s *)transfer->user_data;

  if (transfer->status != LIBUSB_TRANSFER_COMPLETED)
    {
      DEBUG("isochronous transfer failed: %d\n", transfer->status);
      datareq->success = false;
    }
  else
    {
      /* Report the length of every packet separately: a class driver cannot
       * recover the packet boundaries from the total, and a packet may be
       * short or empty.
       */

      datareq->success = true;

      for (i = 0; i < transfer->num_iso_packets; i++)
        {
          packet = &transfer->iso_packet_desc[i];
          length = packet->status == LIBUSB_TRANSFER_COMPLETED ?
                                          packet->actual_length : 0;

          if (datareq->pktlen != NULL && i < datareq->npackets)
            {
              datareq->pktlen[i] = length;
            }

          datareq->xfer += length;
        }
    }

  /* Completion is reported through the same queue as every other transfer
   * type, so that the class driver's callback runs on a NuttX thread rather
   * than on the libusb event thread.
   */

  host_libusb_fifopush(&dev->completed, datareq);

  host_uninterruptible_no_return(libusb_free_transfer, transfer);
}
#endif

static int host_libusb_ep0submit(struct host_libusb_hostdev_s *dev,
                                 struct usb_ctrlrequest *ctrlreq,
                                 struct host_usb_datareq_s *datareq,
                                 bool dirin, int timeout)
{
  struct libusb_transfer *transfer;
  uint8_t *buffer;
  int ret = LIBUSB_SUCCESS;

  if (!dev->handle)
    {
      ERROR("host_libusb_ep0submit() fail: %s\n",
            host_uninterruptible(libusb_strerror, LIBUSB_ERROR_NO_DEVICE));
      return LIBUSB_ERROR_NO_DEVICE;
    }

  buffer = host_uninterruptible(malloc,
               LIBUSB_CONTROL_SETUP_SIZE + ctrlreq->wLength);
  if (!buffer)
    {
      ERROR("control data buffer malloc() fail: %s\n",
            host_uninterruptible(libusb_strerror, LIBUSB_ERROR_NO_MEM));
      return LIBUSB_ERROR_NO_MEM;
    }

  host_uninterruptible_no_return(libusb_fill_control_setup,
                                 buffer, ctrlreq->bRequestType,
                                 ctrlreq->bRequest, ctrlreq->wValue,
                                 ctrlreq->wIndex, ctrlreq->wLength);

  /* An OUT transfer carries the payload the class driver handed over */

  if (!dirin && ctrlreq->wLength > 0)
    {
      memcpy(buffer + LIBUSB_CONTROL_SETUP_SIZE, datareq->data,
             ctrlreq->wLength);
    }

  transfer = host_uninterruptible(libusb_alloc_transfer, 0);
  if (!transfer)
    {
      ERROR("libusb_alloc_transfer() fail: %s\n",
            host_uninterruptible(libusb_strerror, LIBUSB_ERROR_NO_MEM));
      ret = LIBUSB_ERROR_NO_MEM;
      goto err_with_buffer;
    }

  host_uninterruptible_no_return(libusb_fill_control_transfer,
                                 transfer, dev->handle, buffer,
                                 host_libusb_ep0transfer_cb,
                                 datareq, timeout);

  ret = host_uninterruptible(libusb_submit_transfer, transfer);
  if (ret != LIBUSB_SUCCESS)
    {
      goto err_with_transfer;
    }

  return LIBUSB_SUCCESS;

err_with_transfer:
  host_uninterruptible_no_return(libusb_free_transfer, transfer);

err_with_buffer:
  host_uninterruptible_no_return(free, buffer);

  return ret;
}

static int host_libusb_ep0inhandle(struct host_libusb_hostdev_s *dev,
                                   struct usb_ctrlrequest *ctrlreq,
                                   struct host_usb_datareq_s *datareq,
                                   int timeout)
{
  return host_libusb_ep0submit(dev, ctrlreq, datareq, true, timeout);
}

static int host_libusb_ep0outhandle(struct host_libusb_hostdev_s *dev,
                                    struct usb_ctrlrequest *ctrlreq,
                                    struct host_usb_datareq_s *datareq,
                                    bool *submitted)
{
  int ret = LIBUSB_SUCCESS;

  *submitted = false;

  if (!dev->handle)
    {
      ERROR("host_libusb_control_request() fail: %s\n",
            host_uninterruptible(libusb_strerror, LIBUSB_ERROR_NO_DEVICE));
      return LIBUSB_ERROR_NO_DEVICE;
    }

  if ((ctrlreq->bRequestType & USB_TYPE_MASK) != USB_TYPE_STANDARD)
    {
      /* Class and vendor requests carry the payload of the class driver: a
       * UVC camera is configured through SET_CUR requests on its video
       * control interface, for instance.  Submit them like every other
       * transfer in this file, so that a device which never answers leaves
       * the calling thread waiting on its own request instead of blocking
       * the lock every other transfer needs.
       */

      ret = host_libusb_ep0submit(dev, ctrlreq, datareq, false,
                                  HOST_LIBUSB_CTRL_TIMEOUT_MS);
      if (ret == LIBUSB_SUCCESS)
        {
          *submitted = true;
        }
      else
        {
          ERROR("control transfer submit failed: %s\n",
                host_uninterruptible(libusb_strerror, ret));
        }

      return ret;
    }

  switch (ctrlreq->bRequest)
    {
      case USB_REQ_SET_CONFIGURATION:
        {
          struct libusb_config_descriptor *config = NULL;
          int cfg = -1;
          int i;

          /* Switching configuration fails once an interface is claimed or
           * while usbfs holds the device, so only switch when the requested
           * configuration is not active yet.
           */

          ret = host_uninterruptible(libusb_get_configuration, dev->handle,
                                     &cfg);
          if (ret == LIBUSB_SUCCESS && cfg != ctrlreq->wValue)
            {
              ret = host_uninterruptible(libusb_set_configuration,
                                         dev->handle, ctrlreq->wValue);
              if (ret != LIBUSB_SUCCESS &&
                  ret != LIBUSB_ERROR_NOT_FOUND &&
                  ret != LIBUSB_ERROR_BUSY)
                {
                  ERROR("set_configuration() failed: %s\n",
                        host_uninterruptible(libusb_strerror, ret));
                  break;
                }
            }

          /* Claim every interface of the active configuration: a class
           * driver that switches alternate settings on an interface other
           * than interface0 gets LIBUSB_ERROR_NOT_FOUND from SET_INTERFACE
           * otherwise.  The kernel drivers were already released by the
           * automatic detach enabled in host_usbhost_open().
           */

          ret = host_uninterruptible(libusb_get_active_config_descriptor,
                                     dev->priv, &config);
          if (ret != LIBUSB_SUCCESS || config == NULL)
            {
              ERROR("get_active_config_descriptor() failed: %s\n",
                    host_uninterruptible(libusb_strerror, ret));
              break;
            }

          for (i = 0; i < HOST_LIBUSB_NINTERFACES(config); i++)
            {
              ret = host_uninterruptible(libusb_claim_interface, dev->handle,
                                         i);
              if (ret != LIBUSB_SUCCESS)
                {
                  ERROR("claim_interface(%d) failed: %s\n", i,
                        host_uninterruptible(libusb_strerror, ret));
                }
            }

          host_uninterruptible_no_return(libusb_free_config_descriptor,
                                         config);
          ret = LIBUSB_SUCCESS;
        }
        break;
      case USB_REQ_SET_INTERFACE:
        host_uninterruptible_no_return(libusb_claim_interface, dev->handle,
                                       ctrlreq->wIndex);
        ret = host_uninterruptible(libusb_set_interface_alt_setting,
                                   dev->handle, ctrlreq->wIndex,
                                   ctrlreq->wValue);
        if (ret != LIBUSB_SUCCESS)
          {
            ERROR("set_interface_alt_setting(%d, %d) failed: %s\n",
                  ctrlreq->wIndex, ctrlreq->wValue,
                  host_uninterruptible(libusb_strerror, ret));
          }
        break;
      default:
        break;
    }

  return ret;
}

static int
host_libusb_bulktransfer(struct host_libusb_hostdev_s *dev, uint8_t addr,
                         struct host_usb_datareq_s *datareq)
{
  struct libusb_transfer *transfer;
  int ret = LIBUSB_SUCCESS;

  transfer = host_uninterruptible(libusb_alloc_transfer, 0);
  if (!transfer)
    {
      ERROR("libusb_alloc_transfer() fail: %s\n",
            host_uninterruptible(libusb_strerror, LIBUSB_ERROR_NO_MEM));
      return LIBUSB_ERROR_NO_MEM;
    }

  host_uninterruptible_no_return(libusb_fill_bulk_transfer,
                                 transfer, dev->handle, addr,
                                 datareq->data, datareq->len,
                                 host_libusb_bulktransfer_cb,
                                 datareq, 0);
  ret = host_uninterruptible(libusb_submit_transfer, transfer);
  if (ret != LIBUSB_SUCCESS)
    {
      host_uninterruptible_no_return(libusb_free_transfer, transfer);
    }

  return ret;
}

static int
host_libusb_inttransfer(struct host_libusb_hostdev_s *dev, uint8_t addr,
                        struct host_usb_datareq_s *datareq)
{
  struct libusb_transfer *transfer;
  int ret = LIBUSB_SUCCESS;

  transfer = host_uninterruptible(libusb_alloc_transfer, 0);
  if (!transfer)
    {
      ERROR("libusb_alloc_transfer() fail: %s\n",
            host_uninterruptible(libusb_strerror, LIBUSB_ERROR_NO_MEM));
      return LIBUSB_ERROR_NO_MEM;
    }

  host_uninterruptible_no_return(libusb_fill_interrupt_transfer,
                                 transfer, dev->handle, addr,
                                 datareq->data, datareq->len,
                                 host_libusb_inttransfer_cb,
                                 datareq, 0);
  ret = host_uninterruptible(libusb_submit_transfer, transfer);
  if (ret != LIBUSB_SUCCESS)
    {
      host_uninterruptible_no_return(libusb_free_transfer, transfer);
    }

  return ret;
}

#ifndef CONFIG_USBHOST_ISOC_DISABLE
static int
host_libusb_isotransfer(struct host_libusb_hostdev_s *dev, uint8_t addr,
                        struct host_usb_datareq_s *datareq)
{
  struct libusb_transfer *transfer;
  int max_packet_size;
  int num_iso_pack;
  int ret;

  max_packet_size = datareq->maxpacketsize;
  num_iso_pack = (datareq->len + max_packet_size - 1) / max_packet_size;
  transfer = host_uninterruptible(libusb_alloc_transfer, num_iso_pack);
  if (transfer == NULL)
    {
      ERROR("libusb_alloc_transfer() fail: %s\n",
            host_uninterruptible(libusb_strerror,
            LIBUSB_ERROR_NO_MEM));
      return LIBUSB_ERROR_NO_MEM;
    }

  host_uninterruptible_no_return(libusb_fill_iso_transfer,
                                 transfer, dev->handle, addr,
                                 datareq->data, datareq->len,
                                 num_iso_pack, host_libusb_isotransfer_cb,
                                 datareq, 0);
  host_uninterruptible_no_return(libusb_set_iso_packet_lengths,
                                 transfer, max_packet_size);

  ret = host_uninterruptible(libusb_submit_transfer, transfer);
  if (ret != LIBUSB_SUCCESS)
    {
      host_uninterruptible_no_return(libusb_free_transfer, transfer);
    }

  return ret;
}
#endif

static void *host_libusb_event_handle(void *arg)
{
  while (1)
    {
      host_uninterruptible_no_return(libusb_handle_events,
                                     g_libusb_context);
    }

  return NULL;
}

#ifdef CONFIG_SIM_USB_MATCHBYCLASS
/* Match the device class first, then the interface classes: a composite
 * device (class 0xef with IAD, a UVC camera for instance) only carries the
 * class of its functions in the interface descriptors.
 */

static bool host_libusb_matchclass(libusb_device *dev,
                                   struct libusb_device_descriptor *desc)
{
  struct libusb_config_descriptor *config = NULL;
  const struct libusb_interface_descriptor *ifdesc;
  bool match = false;
  int i;

  if (desc->bDeviceClass == CONFIG_SIM_USB_CLASS &&
      desc->bDeviceSubClass == CONFIG_SIM_USB_SUBCLASS)
    {
      return true;
    }

  if (host_uninterruptible(libusb_get_active_config_descriptor,
                           dev, &config) != LIBUSB_SUCCESS ||
      config == NULL)
    {
      return false;
    }

  for (i = 0; i < HOST_LIBUSB_NINTERFACES(config); i++)
    {
      if (config->interface[i].num_altsetting > 0)
        {
          ifdesc = &config->interface[i].altsetting[0];
          if (HOST_LIBUSB_IFCLASS(ifdesc) == CONFIG_SIM_USB_CLASS &&
              HOST_LIBUSB_IFSUBCLASS(ifdesc) == CONFIG_SIM_USB_SUBCLASS)
            {
              match = true;
              break;
            }
        }
    }

  host_uninterruptible_no_return(libusb_free_config_descriptor, config);
  return match;
}
#endif

static bool host_libusb_connectdevice(void)
{
  int dev_cnt;
  int i;

  dev_cnt = host_uninterruptible(libusb_get_device_list,
                                 g_libusb_context,
                                 &g_libusb_dev_list);
  if (dev_cnt < 0)
    {
      ERROR("libusb_get_device_list() failed: %s\n",
            host_uninterruptible(libusb_strerror, dev_cnt));
      return false;
    }

  for (i = 0; i < dev_cnt; i++)
    {
      libusb_device *dev = g_libusb_dev_list[i];
      struct libusb_device_descriptor dev_desc;
      int ret = host_uninterruptible(libusb_get_device_descriptor,
                                     dev, &dev_desc);

      if (ret != LIBUSB_SUCCESS)
        {
          ERROR("libusb_get_device_descriptor() failed: %s\n",
                host_uninterruptible(libusb_strerror, ret));
          continue;
        }

      if (dev_desc.bDeviceClass == LIBUSB_CLASS_HUB)
        {
          continue;
        }

#ifdef CONFIG_SIM_USB_MATCHBYCLASS
      if (host_libusb_matchclass(dev, &dev_desc))
#else
      if (dev_desc.idVendor == USB_VID ||
          dev_desc.idProduct == USB_PID)
#endif
        {
          g_libusb_dev.priv = dev;
          memcpy(&g_libusb_dev.dev_desc, &dev_desc,
                 sizeof(struct libusb_device_descriptor));
          return true;
        }
    }

  host_uninterruptible_no_return(libusb_free_device_list,
                                 g_libusb_dev_list, 1);
  g_libusb_dev_list = NULL;
  return false;
}

static int host_libusb_hotplug_callback(libusb_context *ctx,
                                        libusb_device *device,
                                        libusb_hotplug_event event,
                                        void *user_data)
{
  struct host_libusb_hostdev_s *dev = &g_libusb_dev;

  INFO("Hotplug event: %d\n", event);

  if (event == LIBUSB_HOTPLUG_EVENT_DEVICE_ARRIVED)
    {
      dev->connected = true;
    }
  else
    {
      dev->connected = false;
    }

  return LIBUSB_SUCCESS;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

int host_usbhost_ep0trans(struct host_usb_ctrlreq_s *ctrlreq,
                          struct host_usb_datareq_s *datareq)
{
  struct host_libusb_hostdev_s *dev = &g_libusb_dev;
  struct usb_ctrlrequest libusb_ctrlreq;
  int ret;

  host_libusb_getctrlreq(&libusb_ctrlreq, ctrlreq);

  if (!(libusb_ctrlreq.bRequestType & USB_DIR_IN))
    {
      bool submitted = false;

      ret = host_libusb_ep0outhandle(dev, &libusb_ctrlreq, datareq,
                                     &submitted);

      /* A class or vendor request completes through its callback; a
       * standard one is finished here.
       */

      if (!submitted)
        {
          datareq->success = (ret != LIBUSB_SUCCESS) ? false : true;
          host_libusb_fifopush(&dev->completed, datareq);
        }
    }
  else
    {
      ret = host_libusb_ep0inhandle(dev, &libusb_ctrlreq,
                                    datareq, 0);
      if (ret != LIBUSB_SUCCESS)
        {
          datareq->success = false;
          host_libusb_fifopush(&dev->completed, datareq);
        }
    }

  return ret;
}

int host_usbhost_eptrans(struct host_usb_datareq_s *datareq)
{
  struct host_libusb_hostdev_s *dev = &g_libusb_dev;
  int ret = LIBUSB_SUCCESS;

  switch (datareq->xfrtype & USB_ENDPOINT_XFERTYPE_MASK)
    {
      case USB_ENDPOINT_XFER_BULK:
        ret = host_libusb_bulktransfer(dev, datareq->addr, datareq);
        break;
      case USB_ENDPOINT_XFER_INT:
        ret = host_libusb_inttransfer(dev, datareq->addr, datareq);
        break;
#ifndef CONFIG_USBHOST_ISOC_DISABLE
      case USB_ENDPOINT_XFER_ISOC:
        ret = host_libusb_isotransfer(dev, datareq->addr, datareq);
        break;
#endif
      default:
        ERROR("Unsupported transfer type");
        ret = LIBUSB_ERROR_NOT_SUPPORTED;
        break;
    }

  return ret;
}

int host_usbhost_open(void)
{
  struct host_libusb_hostdev_s *dev = &g_libusb_dev;
  uint8_t cnt;
  int ret;

  if (!dev->priv)
    {
      if (!host_libusb_connectdevice())
        {
          ERROR("host_libusb_connectdevice() failed\n");
          goto err_out;
        }
    }

  ret = host_uninterruptible(libusb_open, dev->priv, &dev->handle);
  if (ret != LIBUSB_SUCCESS)
    {
      ERROR("libusb_open() failed: %s\n",
            host_uninterruptible(libusb_strerror, ret));
      goto err_out;
    }

  ret = host_uninterruptible(libusb_set_auto_detach_kernel_driver,
                             dev->handle, 1);
  if (ret != LIBUSB_SUCCESS)
    {
      ERROR("libusb_set_auto_detach_kernel_driver() failed: %s\n",
            host_uninterruptible(libusb_strerror, ret));
      goto err_out;
    }

  dev->config_desc = (struct libusb_config_descriptor **)
                      host_uninterruptible(calloc,
                      dev->dev_desc.bNumConfigurations,
                      sizeof(struct libusb_config_descriptor *));
  if (!dev->config_desc)
    {
      ERROR("host_libusb_devinit() malloc failed: %s\n",
            host_uninterruptible(libusb_strerror, LIBUSB_ERROR_NO_MEM));
      ret = LIBUSB_ERROR_NO_MEM;
      goto err_out;
    }

  for (cnt = 0; cnt < dev->dev_desc.bNumConfigurations; cnt++)
    {
      ret = host_uninterruptible(libusb_get_config_descriptor,
                                 dev->priv, cnt,
                                 &dev->config_desc[cnt]);
      if (ret != LIBUSB_SUCCESS)
        {
          ERROR("libusb_get_config_descriptor() failed: %s\n",
                host_uninterruptible(libusb_strerror, ret));
          goto err_out;
        }
    }

  host_libusb_fifoinit(&dev->completed);

  return LIBUSB_SUCCESS;

err_out:
  host_usbhost_close();
  return ret;
}

void host_usbhost_close(void)
{
  struct host_libusb_hostdev_s *dev = &g_libusb_dev;

  dev->priv = NULL;

  if (dev->config_desc)
    {
      int i;

      for (i = 0; i < dev->dev_desc.bNumConfigurations; i++)
        {
          if (dev->config_desc[i])
            {
              host_uninterruptible_no_return(libusb_free_config_descriptor,
                                             dev->config_desc[i]);
            }
        }

      host_uninterruptible_no_return(free, dev->config_desc);
      dev->config_desc = NULL;
    }

  if (dev->handle)
    {
      host_uninterruptible_no_return(libusb_close, dev->handle);
      dev->handle = NULL;
    }

  if (g_libusb_dev_list)
    {
      host_uninterruptible_no_return(libusb_free_device_list,
                                     g_libusb_dev_list, 1);
      g_libusb_dev_list = NULL;
    }
}

struct host_usb_datareq_s *host_usbhost_getcomplete(void)
{
  struct host_libusb_hostdev_s *dev = &g_libusb_dev;

  return host_libusb_fifopop(&dev->completed);
}

bool host_usbhost_getconnstate(void)
{
  return g_libusb_dev.connected;
}

int host_usbhost_init(void)
{
  int ret;

  ret = host_uninterruptible(libusb_init, &g_libusb_context);
  if (ret < 0)
    {
      ERROR("libusb_init() failed: %s\n",
            host_uninterruptible(libusb_strerror, ret));
      return ret;
    }

  /* The hotplug filter only sees the device descriptor, so with class
   * matching every device is reported and host_libusb_connectdevice()
   * picks the one that matches.
   */

#ifdef CONFIG_SIM_USB_MATCHBYCLASS
  ret = host_uninterruptible(libusb_hotplug_register_callback,
          g_libusb_context,
          (libusb_hotplug_event) (LIBUSB_HOTPLUG_EVENT_DEVICE_LEFT |
          LIBUSB_HOTPLUG_EVENT_DEVICE_ARRIVED),
          (libusb_hotplug_flag) 0, LIBUSB_HOTPLUG_MATCH_ANY,
          LIBUSB_HOTPLUG_MATCH_ANY, LIBUSB_HOTPLUG_MATCH_ANY,
          host_libusb_hotplug_callback, NULL, NULL);
#else
  ret = host_uninterruptible(libusb_hotplug_register_callback,
          g_libusb_context,
          (libusb_hotplug_event) (LIBUSB_HOTPLUG_EVENT_DEVICE_LEFT |
          LIBUSB_HOTPLUG_EVENT_DEVICE_ARRIVED),
          (libusb_hotplug_flag) 0, USB_VID, USB_PID,
          LIBUSB_HOTPLUG_MATCH_ANY, host_libusb_hotplug_callback,
          NULL, NULL);
#endif
  if (ret != LIBUSB_SUCCESS)
    {
      ERROR("libusb_hotplug_register_callback() failed: %s\n",
            host_uninterruptible(libusb_strerror, ret));
      return ret;
    }

  g_libusb_dev.connected = host_libusb_connectdevice();

  ret = host_uninterruptible(pthread_create,
                             &g_libusb_dev.handle_thread,
                             NULL,
                             host_libusb_event_handle,
                             NULL);
  if (ret < 0)
    {
      ERROR("pthread_create() failed\n");
      return LIBUSB_ERROR_INVALID_PARAM;
    }

  return LIBUSB_SUCCESS;
}
