/****************************************************************************
 * drivers/usbip/usbip_stub.h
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

#ifndef __DRIVERS_USBIP_USBIP_STUB_H
#define __DRIVERS_USBIP_USBIP_STUB_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stdint.h>

#include <nuttx/mutex.h>
#include <nuttx/net/net.h>
#include <nuttx/queue.h>
#include <nuttx/semaphore.h>
#include <nuttx/usb/usb.h>
#include <nuttx/usb/usbhost.h>
#include <nuttx/usb/usbip.h>
#include <nuttx/wqueue.h>

#include "usbip_common.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Locking rules:
 *
 * 1. 'lock' guards the transfer queues and the 'busy', 'cancelled' and
 *    'replying' flags.  It is not held across a socket or DRVR_ call.
 * 2. 'txlock' is held across the send of a reply so that its header and
 *    payload reach the wire as one unit.
 * 3. A worker claims a transfer only when its endpoint is not busy, and
 *    releases the endpoint once the reply is chosen.  So at most one
 *    transfer on 'inflq' per endpoint is not yet 'replying'.
 * 4. The endpoint cache is touched by the RX thread only while exported.
 */

/* Endpoint number range */

#define USBIP_STUB_MAXEP     16

/* Interfaces whose alternate setting is tracked */

#define USBIP_STUB_MAXIF     16

/* Room in front of a transfer buffer for the reply header.  A whole number
 * of cache lines, as is the alignment, so that the host controller can use
 * the data area directly.
 */

#define USBIP_STUB_HEADROOM  64

/* Isochronous packet descriptors received in one piece */

#define USBIP_STUB_ISOCHUNK  8

/* Most isochronous packets accepted in one transfer */

#define USBIP_STUB_MAXISO    1024

/* Interval at which the teardown repeats its cancel while reaping */

#define USBIP_STUB_REAP_TICKS MSEC2TICK(100)

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* One endpoint of an exported device */

struct usbip_stub_ep_s
{
  usbhost_ep_t ep;                    /* The host controller's endpoint */
  bool     busy;                      /* True: a worker runs a transfer */
  bool     cancelled;                 /* True: that transfer was cancelled */
  bool     isoc;                      /* True: isochronous */
  uint16_t maxpacket;                 /* wMaxPacketSize */
};

/* One USBIP_CMD_SUBMIT in flight through the worker pool */

struct usbip_stub_xfer_s
{
  sq_entry_t entry;                   /* freeq, pendq or inflq */
  uint32_t seqnum;                    /* Sequence number of the CMD_SUBMIT */
  uint32_t devid;                     /* Echoed back in the reply */
  uint32_t direction;                 /* USBIP_DIR_* */
  uint32_t ep;                        /* Endpoint number */
  uint32_t cancelseq;                 /* CMD_UNLINK sequence number, or 0 */
  FAR struct usbip_stub_ep_s *epinfo; /* Target endpoint */
  struct usb_ctrlreq_s setup;         /* Control setup packet */
  FAR uint8_t *buffer;                /* Data, after room for a header */
  size_t   buflen;                    /* Requested transfer length */
  volatile bool cancelled;            /* True: answer with RET_UNLINK */
  bool     replying;                  /* True: the reply has been chosen */
  bool     zlp;                       /* True: end on a short packet */
  uint16_t npackets;                  /* Isochronous packets, else 0 */
  FAR struct usbip_iso_s *iso;        /* One entry per packet */
};

/* One exportable device, which is also the class instance bound to it */

struct usbip_stub_dev_s
{
  struct usbhost_class_s usbclass;    /* Must be first: cast target */

  bool     inuse;                     /* True: slot is allocated */
  volatile bool connected;            /* True: descriptors are cached */
  bool     exported;                  /* True: a peer owns the device */
  volatile bool shutdown;             /* True: export is being torn down */

  /* Cached identity, valid while 'connected' */

  struct usb_devdesc_s devdesc;
  FAR uint8_t *cfgdesc;               /* Full configuration descriptor */
  int      cfglen;                    /* Length of cfgdesc */
  char     busid[USBIP_BUSID_SIZE];   /* Exported bus ID */

  /* Endpoints: EP0, and the others indexed [dirin][epno], allocated on
   * the first CMD_SUBMIT that addresses them and released when their
   * interface changes its alternate setting.
   */

  struct usbip_stub_ep_s ep0;
  uint8_t  alt[USBIP_STUB_MAXIF];     /* Alternate setting in use */
  FAR struct usbip_stub_ep_s *eps[2][USBIP_STUB_MAXEP];

  /* Export plumbing */

  struct socket psock;                /* Clone of the client connection */
  mutex_t  txlock;                    /* Serializes reply emission */
  mutex_t  lock;                      /* Guards queues and transfer flags */
  sq_queue_t freeq;                   /* Unused transfer containers */
  sq_queue_t pendq;                   /* Decoded, awaiting a worker */
  sq_queue_t inflq;                   /* Claimed by a worker */
  struct usbip_stub_xfer_s xfers[CONFIG_USBIP_STUB_NXFERS];
  sem_t    worksem;                   /* Wakes the workers */
  sem_t    rxdone;                    /* Posted once per unexport waiter */
  int      nwaiters;                  /* Tasks blocked in unexport */
  sem_t    workerdone;                /* Posted as each worker exits */
  int      nworkers;                  /* Workers currently running */
  size_t   bufbytes;                  /* Buffer bytes of queued transfers */
  struct work_s gonework;             /* Releases the device after unplug */
};

/* The stub driver state */

struct usbip_stub_s
{
  struct usbip_stub_dev_s devs[CONFIG_USBIP_STUB_NDEVS];
  mutex_t lock;                       /* Guards slot and export state */
  bool    serving;                    /* True: the server is running */
};

/****************************************************************************
 * Public Data
 ****************************************************************************/

extern struct usbip_stub_s g_usbip_stub;

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: usbip_stub_finddev
 *
 * Description:
 *   Return the connected device with the given bus ID, or NULL.
 *
 ****************************************************************************/

FAR struct usbip_stub_dev_s *usbip_stub_finddev(FAR const char *busid);

/****************************************************************************
 * Name: usbip_stub_devinfo
 *
 * Description:
 *   Fill in the description of one device slot.
 *
 * Returned Value:
 *   Zero (OK) on success; -ENODEV if the slot is empty.
 *
 ****************************************************************************/

int usbip_stub_devinfo(FAR struct usbip_devinfo_s *info);

/****************************************************************************
 * Name: usbip_stub_export
 *
 * Description:
 *   Clone a client connection into a device and start serving it.
 *
 * Returned Value:
 *   Zero (OK) on success, or a negated errno value.
 *
 ****************************************************************************/

int usbip_stub_export(FAR struct usbip_stub_dev_s *dev,
                      FAR struct socket *conn);

/****************************************************************************
 * Name: usbip_stub_start
 *
 * Description:
 *   Start the server thread that accepts clients and answers their device
 *   list and import requests.  A 'port' of zero selects USBIP_PORT.
 *
 * Returned Value:
 *   Zero (OK) on success, or a negated errno value.
 *
 ****************************************************************************/

int usbip_stub_start(uint16_t port);

/****************************************************************************
 * Name: usbip_stub_addworker
 *
 * Description:
 *   Start one more transfer worker for an exported device.
 *
 * Returned Value:
 *   Zero (OK) on success, or a negated errno value.
 *
 ****************************************************************************/

int usbip_stub_addworker(FAR struct usbip_stub_dev_s *dev);

/****************************************************************************
 * Name: usbip_stub_cancel
 *
 * Description:
 *   Cancel the transfers workers are blocked in: all of them, or only the
 *   cancelled ones.  Called from the RX thread.
 *
 ****************************************************************************/

void usbip_stub_cancel(FAR struct usbip_stub_dev_s *dev, bool all);

/****************************************************************************
 * Name: usbip_stub_resetalt
 *
 * Description:
 *   Return every interface to alternate setting 0, which is what the next
 *   peer takes the device to be in.  Called with no transfer left.
 *
 ****************************************************************************/

void usbip_stub_resetalt(FAR struct usbip_stub_dev_s *dev);

/****************************************************************************
 * Name: usbip_stub_teardown
 *
 * Description:
 *   Reap the workers, drain the queues, close the socket and mark the
 *   device free.  Called by the RX thread as the last thing it does.
 *
 ****************************************************************************/

void usbip_stub_teardown(FAR struct usbip_stub_dev_s *dev);

/****************************************************************************
 * Name: usbip_stub_unexport
 *
 * Description:
 *   Stop serving transfers for a device and close its socket.  Safe to call
 *   when the device is not exported.
 *
 * Returned Value:
 *   Zero (OK) on success, or a negated errno value.
 *
 ****************************************************************************/

int usbip_stub_unexport(FAR struct usbip_stub_dev_s *dev);

/****************************************************************************
 * Name: usbip_stub_rxthread
 *
 * Description:
 *   Entry point of the per-export receive thread.  argv[1] carries the
 *   device slot index in ASCII.
 *
 ****************************************************************************/

int usbip_stub_rxthread(int argc, FAR char *argv[]);

/****************************************************************************
 * Name: usbip_stub_worker
 *
 * Description:
 *   Entry point of a transfer worker thread.  argv[1] carries the device
 *   slot index in ASCII.
 *
 ****************************************************************************/

int usbip_stub_worker(int argc, FAR char *argv[]);

/****************************************************************************
 * Name: usbip_stub_sendhdr
 *
 * Description:
 *   Send one reply header, followed by 'paylen' bytes of payload.  The
 *   payload must be a transfer buffer: the header is built in front of it.
 *
 * Returned Value:
 *   Zero (OK) on success, or a negated errno value.
 *
 ****************************************************************************/

int usbip_stub_sendhdr(FAR struct usbip_stub_dev_s *dev,
                       FAR const struct usbip_hdr_s *hdr,
                       FAR uint8_t *payload, size_t paylen);

/****************************************************************************
 * Name: usbip_stub_xferfree
 *
 * Description:
 *   Free the buffer of a transfer that is on no queue and return its
 *   container.
 *   Must be called with 'lock' held.
 *
 ****************************************************************************/

void usbip_stub_xferfree(FAR struct usbip_stub_dev_s *dev,
                        FAR struct usbip_stub_xfer_s *xfer);

/****************************************************************************
 * Name: usbip_stub_devinit
 *
 * Description:
 *   Register the USBIP_STUB_DEVPATH character device.
 *
 * Returned Value:
 *   Zero (OK) on success, or a negated errno value.
 *
 ****************************************************************************/

int usbip_stub_devinit(void);

#endif /* __DRIVERS_USBIP_USBIP_STUB_H */
