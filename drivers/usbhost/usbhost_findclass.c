/****************************************************************************
 * drivers/usbhost/usbhost_findclass.c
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

#include <sys/types.h>
#include <stdbool.h>
#include <assert.h>

#include <nuttx/debug.h>
#include <nuttx/irq.h>
#include <nuttx/usb/usb.h>
#include <nuttx/usb/usbhost.h>

#include "usbhost_registry.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: usbhost_idmatch
 *
 * Description:
 *   Check if the class ID matches what the host controller found.
 *
 * Input Parameters:
 *   classid - ID info for the class under consideration.
 *   devid - ID info reported by the device.
 *
 * Returned Value:
 *   TRUE - the class will support this device.
 *
 ****************************************************************************/

static bool usbhost_idmatch(const struct usbhost_id_s *classid,
                            const struct usbhost_id_s *devid)
{
  uinfo("Compare to class:%d subclass:%d protocol:%d vid:%04x pid:%04x\n",
         classid->base, classid->subclass, classid->proto,
         classid->vid, classid->pid);

  /* The base class ID, subclass and protocol have to match up in any event */

  if (devid->base     == classid->base &&
      devid->subclass == classid->subclass &&
      devid->proto    == classid->proto)
    {
      /* If this is a vendor-specific class ID, then the VID and PID have to
       * match as well.
       */

      if (devid->base == USB_CLASS_VENDOR_SPEC)
        {
          /* Vendor specific... do the VID and PID also match? */

          if (devid->vid == classid->vid && devid->pid == classid->pid)
            {
              /* Yes.. then we have a match */

              return true;
            }
        }
      else
        {
          /* Not vendor specific?  Then we have a match */

          return true;
        }
    }

  /* No match.. not supported */

  return false;
}

/****************************************************************************
 * Name: usbhost_findclass_internal
 *
 * Description:
 *   Common implementation of the registry search.  When 'wildcard' is true,
 *   a registry entry with nids == 0 is remembered as a lowest-priority
 *   "match anything" fallback and returned only if no entry matches the
 *   device ID exactly.
 *
 ****************************************************************************/

static const struct usbhost_registry_s *
usbhost_findclass_internal(const struct usbhost_id_s *id, bool wildcard)
{
  struct usbhost_registry_s *usbclass;
  struct usbhost_registry_s *fallback = NULL;
  irqstate_t flags;
  int ndx;

  DEBUGASSERT(id);
  uinfo("Looking for class:%d subclass:%d protocol:%d vid:%04x pid:%04x\n",
        id->base, id->subclass, id->proto, id->vid, id->pid);

  /* g_classregistry is a singly-linked list of class ID information added by
   * calls to usbhost_registerclass().  Since this list is accessed from USB
   * host controller interrupt handling logic, accesses to this list must be
   * protected by disabling interrupts.
   */

  flags = spin_lock_irqsave_nopreempt(&g_classregistry_lock);

  /* Examine each register class in the linked list */

  for (usbclass = g_classregistry; usbclass; usbclass = usbclass->flink)
    {
      /* An entry with no IDs matches nothing exactly; it is the wildcard
       * fallback tier.  Remember it and keep looking for an exact match.
       */

      uinfo("Checking class:%p nids:%d\n", usbclass, usbclass->nids);
      if (usbclass->nids == 0)
        {
          if (wildcard)
            {
              fallback = usbclass;
            }

          continue;
        }

      /* If the registered class supports more than one ID, subclass, or
       * protocol, then try each.
       */

      for (ndx = 0; ndx < usbclass->nids; ndx++)
        {
          /* Did we find a matching ID? */

          if (usbhost_idmatch(&usbclass->id[ndx], id))
            {
              /* Yes.. restore interrupts and return the class info */

              spin_unlock_irqrestore_nopreempt(&g_classregistry_lock, flags);
              return usbclass;
            }
        }
    }

  /* No exact match... restore interrupts and return the wildcard fallback,
   * if any.
   */

  spin_unlock_irqrestore_nopreempt(&g_classregistry_lock, flags);
  return fallback;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: usbhost_findclass
 *
 * Description:
 *   Find a USB host class implementation previously registered by
 *   usbhost_registerclass().  On success, an instance of struct
 *   usbhost_registry_s will be returned.  That instance will contain all of
 *   the information that will be needed to obtain and bind a struct
 *   usbhost_class_s instance for the device.
 *
 *   A registry entry with nids == 0 is a lowest-priority "match anything"
 *   fallback: it is returned only when no registered class matches the
 *   device ID exactly.
 *
 * Input Parameters:
 *   id - Identifies the USB device class that has connect to the USB host.
 *
 * Returned Value:
 *   On success this function will return a non-NULL instance of struct
 *   usbhost_registry_s.  NULL will be returned on failure.  This function
 *   can only fail if (1) id is NULL, or (2) no USB host class is registered
 *   that matches the device class ID.
 *
 ****************************************************************************/

const struct usbhost_registry_s *usbhost_findclass(
                                             const struct usbhost_id_s *id)
{
  return usbhost_findclass_internal(id, true);
}

/****************************************************************************
 * Name: usbhost_findclass_exact
 *
 * Description:
 *   Like usbhost_findclass(), but never returns the wildcard fallback.
 *   Used where the question is "is this specific device ID supported?",
 *   such as when the composite wrapper probes each member interface.
 *
 * Input Parameters:
 *   id - Identifies the USB device class that has connect to the USB host.
 *
 * Returned Value:
 *   A registry entry whose ID table matches, or NULL.
 *
 ****************************************************************************/

const struct usbhost_registry_s *usbhost_findclass_exact(
                                             const struct usbhost_id_s *id)
{
  return usbhost_findclass_internal(id, false);
}
