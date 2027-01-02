/****************************************************************************
 * include/nuttx/usb/usbip.h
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

#ifndef __INCLUDE_NUTTX_USB_USBIP_H
#define __INCLUDE_NUTTX_USB_USBIP_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stdint.h>
#include <sys/socket.h>

#include <nuttx/fs/ioctl.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The drivers own the whole USB/IP protocol, including the TCP connection.
 * User space only issues the ioctls below.  All fields of the structures
 * are in host byte order, except the socket addresses.
 */

#define USBIP_VHCI_DEVPATH   "/dev/usbip-vhci"
#define USBIP_STUB_DEVPATH   "/dev/usbip-stub"

/* The well-known USB/IP TCP port */

#define USBIP_PORT           3240

/* String sizes of a device record */

#define USBIP_BUSID_SIZE     32
#define USBIP_PATH_SIZE      256

/* Maximum number of interfaces kept for one device record */

#define USBIP_MAX_IFACES     8

/* Virtual port status values, see struct usbip_portinfo_s */

#define USBIP_PORT_FREE      0
#define USBIP_PORT_INUSE     1

/* /dev/usbip-vhci ioctl commands *******************************************/

/* USBIPIOC_VHCI_ATTACH
 *   Description: Connect to a server and import one of its devices onto a
 *                free virtual port.
 *   Argument:    A pointer to a writable struct usbip_attach_s.  The 'port'
 *                field is returned.
 *
 * USBIPIOC_VHCI_DETACH
 *   Description: Detach the device on a virtual port and close the
 *                connection.
 *   Argument:    A pointer to a read-only struct usbip_detach_s.
 *
 * USBIPIOC_VHCI_NPORTS
 *   Description: Return the number of virtual ports.
 *   Argument:    A pointer to a writable int.
 *
 * USBIPIOC_VHCI_PORTINFO
 *   Description: Return the state of one virtual port.
 *   Argument:    A pointer to a struct usbip_portinfo_s with 'port' set.
 *
 * USBIPIOC_VHCI_DEVLIST
 *   Description: Connect to a server and return the devices it exports.
 *   Argument:    A pointer to a writable struct usbip_devlist_s.
 */

#define USBIPIOC_VHCI_ATTACH    _USBIPIOCWR(0x0001, struct usbip_attach_s)
#define USBIPIOC_VHCI_DETACH    _USBIPIOCW(0x0002, struct usbip_detach_s)
#define USBIPIOC_VHCI_NPORTS    _USBIPIOCR(0x0003, int)
#define USBIPIOC_VHCI_PORTINFO  _USBIPIOCWR(0x0004, struct usbip_portinfo_s)
#define USBIPIOC_VHCI_DEVLIST   _USBIPIOCD(0x0005, _IOC_READ | _IOC_WRITE)

/* /dev/usbip-stub ioctl commands *******************************************/

/* USBIPIOC_STUB_NDEVS
 *   Description: Return the number of exportable device slots.
 *   Argument:    A pointer to a writable int.
 *
 * USBIPIOC_STUB_DEVINFO
 *   Description: Return the description of one exportable device.  Returns
 *                -ENODEV for an empty slot.
 *   Argument:    A pointer to a struct usbip_devinfo_s with 'index' set.
 *
 * USBIPIOC_STUB_START
 *   Description: Start serving the exportable devices to remote clients.
 *   Argument:    The TCP port to listen on, or zero for USBIP_PORT.
 *
 * USBIPIOC_STUB_UNEXPORT
 *   Description: Disconnect the client that imported a device.
 *   Argument:    A pointer to a read-only struct usbip_busid_s.
 */

#define USBIPIOC_STUB_NDEVS     _USBIPIOCR(0x0010, int)
#define USBIPIOC_STUB_DEVINFO   _USBIPIOCWR(0x0011, struct usbip_devinfo_s)
#define USBIPIOC_STUB_START     _USBIPIOC(0x0012)
#define USBIPIOC_STUB_UNEXPORT  _USBIPIOCW(0x0013, struct usbip_busid_s)

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* One interface of a device, see struct usbip_device_s */

struct usbip_interface_s
{
  uint8_t  iclass;                     /* bInterfaceClass */
  uint8_t  isubclass;                  /* bInterfaceSubClass */
  uint8_t  iproto;                     /* bInterfaceProtocol */
};

/* Description of one exportable device */

struct usbip_device_s
{
  char     path[USBIP_PATH_SIZE];      /* Device path on the server */
  char     busid[USBIP_BUSID_SIZE];    /* Bus ID of the device */
  uint32_t busnum;                     /* Bus number */
  uint32_t devnum;                     /* Device number */
  uint32_t speed;                      /* See USB_SPEED_* in usb.h */
  uint16_t idvendor;                   /* idVendor */
  uint16_t idproduct;                  /* idProduct */
  uint16_t bcddevice;                  /* bcdDevice */
  uint8_t  dclass;                     /* bDeviceClass */
  uint8_t  dsubclass;                  /* bDeviceSubClass */
  uint8_t  dproto;                     /* bDeviceProtocol */
  uint8_t  cfgvalue;                   /* bConfigurationValue */
  uint8_t  ncfgs;                      /* bNumConfigurations */
  uint8_t  nifs;                       /* bNumInterfaces */
  struct usbip_interface_s ifs[USBIP_MAX_IFACES];
};

/* Argument to USBIPIOC_VHCI_ATTACH */

struct usbip_attach_s
{
  struct sockaddr_storage addr;        /* IN:  IPv4 or IPv6 server address */
  char     busid[USBIP_BUSID_SIZE];    /* IN:  Bus ID of the device */
  int      port;                       /* OUT: Assigned virtual port */
};

/* Argument to USBIPIOC_VHCI_DEVLIST */

struct usbip_devlist_s
{
  struct sockaddr_storage addr;        /* IN:  IPv4 or IPv6 server address */
  FAR struct usbip_device_s *devs;     /* OUT: Device records */
  int      maxdevs;                    /* IN:  Number of 'devs' entries */
  int      ndevs;                      /* OUT: Number of entries filled */
};

/* Argument to USBIPIOC_VHCI_DETACH */

struct usbip_detach_s
{
  int      port;                       /* IN:  Virtual port to detach */
};

/* Argument to USBIPIOC_VHCI_PORTINFO */

struct usbip_portinfo_s
{
  int      port;                       /* IN:  Virtual port to query */
  uint8_t  status;                     /* OUT: USBIP_PORT_* */
  uint32_t devid;                      /* OUT: (busnum << 16) | devnum */
  uint32_t speed;                      /* OUT: See USB_SPEED_* in usb.h */
  uint16_t vid;                        /* OUT: Remote idVendor */
  uint16_t pid;                        /* OUT: Remote idProduct */
  char     busid[USBIP_BUSID_SIZE];    /* OUT: Remote bus ID */
};

/* Argument to USBIPIOC_STUB_UNEXPORT */

struct usbip_busid_s
{
  char     busid[USBIP_BUSID_SIZE];    /* IN:  Bus ID of the device */
};

/* Argument to USBIPIOC_STUB_DEVINFO */

struct usbip_devinfo_s
{
  int      index;                      /* IN:  0 .. ndevs - 1 */
  bool     exported;                   /* OUT: True: currently exported */
  struct usbip_device_s dev;           /* OUT: Device record */
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#if defined(__cplusplus)
extern "C"
{
#endif

#ifdef CONFIG_USBIP_VHCI
/****************************************************************************
 * Name: usbip_vhci_initialize
 *
 * Description:
 *   Initialize the USB/IP virtual host controller and register the
 *   USBIP_VHCI_DEVPATH character device.
 *
 * Returned Value:
 *   Zero (OK) is returned on success; a negated errno value is returned on
 *   any failure.
 *
 ****************************************************************************/

int usbip_vhci_initialize(void);
#endif

#ifdef CONFIG_USBIP_STUB
/****************************************************************************
 * Name: usbip_stub_initialize
 *
 * Description:
 *   Register the USB/IP stub host class driver and the
 *   USBIP_STUB_DEVPATH character device.
 *
 * Returned Value:
 *   Zero (OK) is returned on success; a negated errno value is returned on
 *   any failure.
 *
 ****************************************************************************/

int usbip_stub_initialize(void);
#endif

#if defined(__cplusplus)
}
#endif

#endif /* __INCLUDE_NUTTX_USB_USBIP_H */
