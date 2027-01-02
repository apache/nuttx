/****************************************************************************
 * drivers/usbip/usbip_vhci.h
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

#ifndef __DRIVERS_USBIP_USBIP_VHCI_H
#define __DRIVERS_USBIP_USBIP_VHCI_H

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
#include <nuttx/usb/usbhost.h>
#include <nuttx/usb/usbip.h>

#include "usbip_common.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Locking rules:
 *
 * 1. No lock is held while a class driver callback runs.
 * 2. The lock order is 'txlock' then 'lock'.
 * 3. 'txlock' is held across the send of a PDU so that its header and
 *    payload reach the wire as one unit.  Nothing is held while receiving.
 * 4. A transfer completes on the RX thread, not on the submitting one, so
 *    per-endpoint exclusion is the 'inflight' flag rather than a mutex.
 *
 * An isochronous endpoint is the exception to the one transfer per endpoint
 * rule: class drivers queue several transfers of many packets each, and get
 * one callback per packet.
 */

/* Isochronous packet descriptors sent or received in one piece */

#define USBIP_VHCI_ISOCHUNK   8

/****************************************************************************
 * Public Types
 ****************************************************************************/

struct usbip_vhci_port_s;

/* This is what an opaque usbhost_ep_t refers to */

struct usbip_vhci_ep_s
{
  uint8_t  epno;                      /* Endpoint number, 0..15 */
  bool     dirin;                     /* True: IN endpoint */
  uint8_t  xfrtype;                   /* USB_EP_ATTR_XFER_* */
  uint16_t interval;                  /* Period, in frames or microframes */
  uint16_t maxpacket;                 /* Bytes per isochronous packet */
  bool     inflight;                  /* True: a transfer is outstanding */
  bool     cancelled;                 /* True: the peer took a cancel */
  sem_t    iocsem;                    /* Completion for blocking transfers */
  ssize_t  xfrd;                      /* Result of a blocking transfer */
};

/* A thread in cancel(), waiting for a transfer to complete */

struct usbip_vhci_waiter_s
{
  sem_t    sem;                       /* Posted after the callback ran */
  FAR struct usbip_vhci_waiter_s *next;
};

/* One submitted transfer awaiting a USBIP_RET_SUBMIT */

struct usbip_vhci_xfer_s
{
  sq_entry_t entry;                   /* Free list or pending list */
  uint32_t seqnum;                    /* Sequence number of our CMD_SUBMIT */
  uint32_t cancelseq;                 /* Of our CMD_UNLINK, 0 if none */
  FAR struct usbip_vhci_ep_s *ep;     /* Endpoint this transfer belongs to */
  FAR uint8_t *buffer;                /* Caller's buffer, borrowed */
  size_t buflen;                      /* Length of the caller's buffer */
  usbhost_asynch_t callback;          /* Completion callback */
  FAR void *arg;                      /* Argument for the callback */
  bool     receiving;                 /* True: the RX thread owns 'buffer' */
  bool     sending;                   /* True: the submitter reads 'buffer' */
  uint16_t npackets;                  /* Isochronous packets, else 0 */
  bool     dirin;                     /* True: the reply carries the data */

  /* Threads in cancel() waiting for this transfer to complete */

  FAR struct usbip_vhci_waiter_s *waiters;
};

/* One virtual root hub port.  Each port hosts exactly one imported remote
 * device over one TCP connection.
 */

struct usbip_vhci_port_s
{
  /* This must be the first field: every HCD method receives the driver
   * instance and casts it back to the owning port.
   */

  struct usbhost_driver_s drvr;

  struct usbhost_roothubport_s hport;  /* Root hub port state */
  struct socket psock;                 /* Connection to the server */
  struct usbip_vhci_ep_s ep0;          /* Control endpoint */

  uint32_t devid;                      /* (busnum << 16) | devnum */
  uint32_t seqnum;                     /* Last sequence number used */

  volatile bool connected;             /* True: a device is attached */
  bool     inuse;                      /* True: port slot is allocated */
  bool     attaching;                  /* True: attach still owns the port */
  bool     detaching;                  /* True: detach owns the port */
  volatile bool released;              /* True: no class driver holds it */

  mutex_t  txlock;                     /* Serializes PDU emission */
  mutex_t  lock;                       /* Guards the lists and 'inflight' */
  sq_queue_t pending;                  /* transfers awaiting RET_SUBMIT */
  sq_queue_t free;                     /* Unused transfer containers */
  struct usbip_vhci_xfer_s xfers[CONFIG_USBIP_VHCI_NXFERS];

  sem_t    rxdone;                     /* Posted as the RX thread exits */
  sem_t    relsem;                     /* Posted when 'released' is set */
  FAR struct usbip_iso_s *iso;         /* RX thread's packet descriptors */
  int      niso;                       /* Entries allocated in 'iso' */

  uint16_t vid;                        /* Remote idVendor, informational */
  uint16_t pid;                        /* Remote idProduct, informational */
  char     busid[USBIP_BUSID_SIZE];    /* Remote bus ID, informational */
};

/* The virtual host controller.  All ports share one device address
 * generator, so the ports model one virtual bus rather than N buses.
 */

struct usbip_vhci_s
{
  struct usbip_vhci_port_s ports[CONFIG_USBIP_VHCI_NPORTS];
  struct usbhost_devaddr_s devgen;     /* Shared by every port */
  sem_t   pscsem;                      /* Port status change events */
  mutex_t lock;                        /* Guards port allocation */
};

/****************************************************************************
 * Public Data
 ****************************************************************************/

extern struct usbip_vhci_s g_usbip_vhci;

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: usbip_vhci_attach
 *
 * Description:
 *   Import a remote device onto a free virtual port and announce it to the
 *   USB host stack.  Called from the ioctl handler.
 *
 * Returned Value:
 *   Zero (OK) on success, with 'port' set, or a negated errno value.
 *
 ****************************************************************************/

int usbip_vhci_attach(FAR struct usbip_attach_s *attach);

/****************************************************************************
 * Name: usbip_vhci_import
 *
 * Description:
 *   Connect to a server and complete the import handshake for one device.
 *   On success 'psock' is left connected.
 *
 * Returned Value:
 *   Zero (OK) on success, or a negated errno value.
 *
 ****************************************************************************/

int usbip_vhci_import(FAR struct socket *psock,
                      FAR const struct sockaddr_storage *addr,
                      FAR const char *busid, FAR struct usbip_device_s *dev);

/****************************************************************************
 * Name: usbip_vhci_devlist
 *
 * Description:
 *   Connect to a server and fetch the list of devices it exports.
 *
 * Returned Value:
 *   Zero (OK) on success, or a negated errno value.
 *
 ****************************************************************************/

int usbip_vhci_devlist(FAR struct usbip_devlist_s *list);

/****************************************************************************
 * Name: usbip_vhci_detach
 *
 * Description:
 *   Tear down the device on a virtual port and close its socket.
 *
 * Returned Value:
 *   Zero (OK) on success, or a negated errno value.
 *
 ****************************************************************************/

int usbip_vhci_detach(int portno);

/****************************************************************************
 * Name: usbip_vhci_portinfo
 *
 * Description:
 *   Report the state of one virtual port.
 *
 * Returned Value:
 *   Zero (OK) on success, or a negated errno value.
 *
 ****************************************************************************/

int usbip_vhci_portinfo(FAR struct usbip_portinfo_s *info);

/****************************************************************************
 * Name: usbip_vhci_complete
 *
 * Description:
 *   Retire a transfer and deliver its result to the class driver.  For a
 *   successful isochronous transfer 'iso' gives the result of each packet,
 *   which is delivered in a callback of its own.
 *
 ****************************************************************************/

void usbip_vhci_complete(FAR struct usbip_vhci_port_s *port,
                         FAR struct usbip_vhci_xfer_s *xfer, ssize_t result,
                         FAR const struct usbip_iso_s *iso);

/****************************************************************************
 * Name: usbip_vhci_port_down
 *
 * Description:
 *   Mark a port disconnected, wake the RX thread out of the socket, retire
 *   every pending transfer with -ESHUTDOWN and signal the connection waiter.
 *   Safe to call more than once.  A transfer whose payload the RX thread is
 *   receiving is left for that thread to complete.
 *
 ****************************************************************************/

void usbip_vhci_port_down(FAR struct usbip_vhci_port_s *port);

/****************************************************************************
 * Name: usbip_vhci_rxthread
 *
 * Description:
 *   Entry point of the per-port receive thread.  argv[1] carries the port
 *   number in ASCII.
 *
 ****************************************************************************/

int usbip_vhci_rxthread(int argc, FAR char *argv[]);

/****************************************************************************
 * Name: usbip_vhci_devinit
 *
 * Description:
 *   Register the USBIP_VHCI_DEVPATH character device.
 *
 * Returned Value:
 *   Zero (OK) on success, or a negated errno value.
 *
 ****************************************************************************/

int usbip_vhci_devinit(void);

#endif /* __DRIVERS_USBIP_USBIP_VHCI_H */
