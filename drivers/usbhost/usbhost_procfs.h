/****************************************************************************
 * drivers/usbhost/usbhost_procfs.h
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

#ifndef __DRIVERS_USBHOST_USBHOST_PROCFS_H
#define __DRIVERS_USBHOST_USBHOST_PROCFS_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>

#include <nuttx/usb/usb.h>
#include <nuttx/usb/usbhost.h>

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef CONFIG_USBHOST_PROCFS

/****************************************************************************
 * Name: usbhost_procfs_add
 *
 * Description:
 *   Record a newly configured device under /proc/usb.  Called from the
 *   enumeration thread before the class driver is bound, so EP0 is not yet
 *   shared with a class driver.
 *
 * Input Parameters:
 *   hport   - The hub port of the device, with funcaddr assigned.
 *   ctrlreq - A control request buffer obtained with DRVR_ALLOC.
 *   devdesc - The device descriptor.
 *   cfgdesc - The complete configuration descriptor.
 *   cfglen  - The length of cfgdesc.
 *
 ****************************************************************************/

void usbhost_procfs_add(FAR struct usbhost_hubport_s *hport,
                        FAR struct usb_ctrlreq_s *ctrlreq,
                        FAR const struct usb_devdesc_s *devdesc,
                        FAR const uint8_t *cfgdesc, size_t cfglen);

/****************************************************************************
 * Name: usbhost_procfs_remove
 *
 * Description:
 *   Drop the record of the device using this address on the bus of hport.
 *
 ****************************************************************************/

void usbhost_procfs_remove(FAR struct usbhost_hubport_s *hport,
                           uint8_t devnum);

#else
#  define usbhost_procfs_add(hport, ctrlreq, devdesc, cfgdesc, cfglen)
#  define usbhost_procfs_remove(hport, devnum)
#endif

#endif /* __DRIVERS_USBHOST_USBHOST_PROCFS_H */
