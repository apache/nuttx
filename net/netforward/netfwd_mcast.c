/****************************************************************************
 * net/netforward/netfwd_mcast.c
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

#include <sys/socket.h>
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <net/if.h>

#include <nuttx/mutex.h>
#include <nuttx/net/net.h>
#include <nuttx/net/netdev.h>
#include <nuttx/net/ip.h>

#include "netdev/netdev.h"
#include "netforward/netforward.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Interfaces are kept in uint32_t bitmaps: the egress interface bitmap has
 * one bit for each possible interface index, and the vif bitmap of an
 * entry one bit for each virtual interface.
 */

static_assert(MAX_IFINDEX <= 32, "Interface bitmap is too small");
static_assert(NETFWD_MCAST_MAXVIFS <= 32, "Vif bitmap is too small");

/* Bit of a virtual interface in the vif bitmap of an entry */

#define NETFWD_MCAST_VIFBIT(vif) ((uint32_t)1 << (vif))

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* One (*,G) entry of the multicast forwarding table */

struct netfwd_mcast_s
{
  union
  {
#ifdef CONFIG_NET_IPv4
    in_addr_t      v4;   /* IPv4 group address, network order */
#endif
#ifdef CONFIG_NET_IPv6
    net_ipv6addr_t v6;   /* IPv6 group address */
#endif
  } group;               /* Group address */
  uint32_t vifmap;       /* Vifs the group is forwarded to, see
                          * NETFWD_MCAST_VIFBIT() */
  uint8_t  parent;       /* Vif the group arrives on */
  uint8_t  family;       /* AF_INET or AF_INET6, zero if the entry is free */
};

/* The multicast routing state of one address family */

struct netfwd_mrt_s
{
  FAR const void *owner;                      /* Owning connection, NULL if
                                               * none */
  uint8_t ifindex[NETFWD_MCAST_MAXVIFS];      /* Interface index of each
                                               * vif, zero if the vif does
                                               * not exist */
  uint8_t maxvif;                             /* Highest vif in use + 1 */
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* The multicast forwarding table, the routing state of each family and
 * their lock.  The lock is a leaf lock: it is only taken by the public
 * functions of this file, and nothing is called with it held, so it can be
 * taken with any other network lock held.  It is not the network lock,
 * which the packet path does not hold.
 */

static struct netfwd_mcast_s
g_netfwd_mcast[CONFIG_NET_IPFORWARD_MULTICAST_NENTRIES];
#ifdef CONFIG_NET_IPv4
static struct netfwd_mrt_s g_netfwd_mrt4;
#endif
#ifdef CONFIG_NET_IPv6
static struct netfwd_mrt_s g_netfwd_mrt6;
#endif
static mutex_t g_netfwd_mcast_lock = NXMUTEX_INITIALIZER;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: netfwd_mrt
 *
 * Description:
 *   Get the multicast routing state of an address family.
 *
 * Input Parameters:
 *   family - AF_INET or AF_INET6
 *
 * Returned Value:
 *   The routing state, or NULL if the family is not supported.
 *
 ****************************************************************************/

static FAR struct netfwd_mrt_s *netfwd_mrt(sa_family_t family)
{
#ifdef CONFIG_NET_IPv4
  if (family == AF_INET)
    {
      return &g_netfwd_mrt4;
    }
#endif

#ifdef CONFIG_NET_IPv6
  if (family == AF_INET6)
    {
      return &g_netfwd_mrt6;
    }
#endif

  return NULL;
}

/****************************************************************************
 * Name: netfwd_mcast_match
 *
 * Description:
 *   Check if an entry is used and belongs to the group.
 *
 * Input Parameters:
 *   entry  - The entry to check
 *   family - AF_INET or AF_INET6
 *   group  - The group address
 *
 * Returned Value:
 *   true if the entry belongs to the group.
 *
 ****************************************************************************/

static bool netfwd_mcast_match(FAR const struct netfwd_mcast_s *entry,
                               sa_family_t family, FAR const void *group)
{
  if (entry->family != family)
    {
      return false;
    }

#ifdef CONFIG_NET_IPv4
  if (family == AF_INET)
    {
      return net_ipv4addr_cmp(entry->group.v4,
                              *(FAR const in_addr_t *)group);
    }
#endif

#ifdef CONFIG_NET_IPv6
  if (family == AF_INET6)
    {
      return net_ipv6addr_cmp(entry->group.v6, (FAR const uint16_t *)group);
    }
#endif

  return false;
}

/****************************************************************************
 * Name: netfwd_mcast_find
 *
 * Description:
 *   Find the entry of a group.  With byparent, the entry must also have
 *   the given parent, as for MRT_ADD_MFC_PROXY on Linux; without, the first
 *   entry of the group is returned, whatever its parent.
 *
 * Input Parameters:
 *   family   - AF_INET or AF_INET6
 *   group    - The group address
 *   parent   - The parent vif, used with byparent
 *   byparent - Match the parent too
 *
 * Returned Value:
 *   The entry, or NULL if there is none.
 *
 * Assumptions:
 *   g_netfwd_mcast_lock is held.
 *
 ****************************************************************************/

static FAR struct netfwd_mcast_s *
netfwd_mcast_find(sa_family_t family, FAR const void *group,
                  unsigned int parent, bool byparent)
{
  int i;

  for (i = 0; i < CONFIG_NET_IPFORWARD_MULTICAST_NENTRIES; i++)
    {
      FAR struct netfwd_mcast_s *entry = &g_netfwd_mcast[i];

      if (netfwd_mcast_match(entry, family, group) &&
          (!byparent || entry->parent == parent))
        {
          return entry;
        }
    }

  return NULL;
}

/****************************************************************************
 * Name: netfwd_mcast_clear
 *
 * Description:
 *   Delete the entries and/or the vifs of an address family.
 *
 * Input Parameters:
 *   family - AF_INET or AF_INET6
 *   mrt    - The routing state of the family
 *   mfc    - Delete the entries
 *   vifs   - Delete the vifs
 *
 * Assumptions:
 *   g_netfwd_mcast_lock is held.
 *
 ****************************************************************************/

static void netfwd_mcast_clear(sa_family_t family,
                               FAR struct netfwd_mrt_s *mrt,
                               bool mfc, bool vifs)
{
  int i;

  if (vifs)
    {
      memset(mrt->ifindex, 0, sizeof(mrt->ifindex));
      mrt->maxvif = 0;
    }

  if (mfc)
    {
      for (i = 0; i < CONFIG_NET_IPFORWARD_MULTICAST_NENTRIES; i++)
        {
          if (g_netfwd_mcast[i].family == family)
            {
              g_netfwd_mcast[i].family = 0;
            }
        }
    }
}

/****************************************************************************
 * Name: netfwd_mcast_setmaxvif
 *
 * Description:
 *   Recompute the highest vif in use after a vif was deleted.
 *
 * Assumptions:
 *   g_netfwd_mcast_lock is held.
 *
 ****************************************************************************/

static void netfwd_mcast_setmaxvif(FAR struct netfwd_mrt_s *mrt)
{
  while (mrt->maxvif > 0 && mrt->ifindex[mrt->maxvif - 1] == 0)
    {
      mrt->maxvif--;
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: netfwd_mcast_init
 *
 * Description:
 *   Make a connection the owner of the multicast routing of an address
 *   family, as MRT_INIT does.
 *
 ****************************************************************************/

int netfwd_mcast_init(sa_family_t family, FAR const void *owner)
{
  FAR struct netfwd_mrt_s *mrt = netfwd_mrt(family);
  int ret = OK;

  DEBUGASSERT(owner != NULL);

  if (mrt == NULL)
    {
      return -EAFNOSUPPORT;
    }

  nxmutex_lock(&g_netfwd_mcast_lock);

  if (mrt->owner != NULL)
    {
      ret = -EADDRINUSE;
    }
  else
    {
      mrt->owner = owner;
    }

  nxmutex_unlock(&g_netfwd_mcast_lock);
  return ret;
}

/****************************************************************************
 * Name: netfwd_mcast_done
 *
 * Description:
 *   Release the multicast routing of an address family and delete all of
 *   its vifs and entries, as MRT_DONE and closing the owner do.
 *
 ****************************************************************************/

int netfwd_mcast_done(sa_family_t family, FAR const void *owner)
{
  FAR struct netfwd_mrt_s *mrt = netfwd_mrt(family);
  int ret = OK;

  if (mrt == NULL)
    {
      return -EAFNOSUPPORT;
    }

  nxmutex_lock(&g_netfwd_mcast_lock);

  if (owner == NULL || mrt->owner != owner)
    {
      ret = -EACCES;
    }
  else
    {
      netfwd_mcast_clear(family, mrt, true, true);
      mrt->owner = NULL;
    }

  nxmutex_unlock(&g_netfwd_mcast_lock);
  return ret;
}

/****************************************************************************
 * Name: netfwd_mcast_isowner
 *
 * Description:
 *   Check if a connection owns the multicast routing of a family.
 *
 ****************************************************************************/

bool netfwd_mcast_isowner(sa_family_t family, FAR const void *owner)
{
  FAR struct netfwd_mrt_s *mrt = netfwd_mrt(family);
  bool ret;

  if (mrt == NULL || owner == NULL)
    {
      return false;
    }

  nxmutex_lock(&g_netfwd_mcast_lock);
  ret = mrt->owner == owner;
  nxmutex_unlock(&g_netfwd_mcast_lock);
  return ret;
}

/****************************************************************************
 * Name: netfwd_mcast_addvif
 *
 * Description:
 *   Add a virtual interface, as MRT_ADD_VIF and MRT6_ADD_MIF do.
 *
 ****************************************************************************/

int netfwd_mcast_addvif(sa_family_t family, FAR const void *owner,
                        unsigned int vif, int ifindex, bool flagsok)
{
  FAR struct netfwd_mrt_s *mrt = netfwd_mrt(family);
  FAR struct net_driver_s *dev;
  int ret;

  if (mrt == NULL)
    {
      return -EAFNOSUPPORT;
    }

  /* Look the device up with the device list locked, and keep it locked
   * until the vif is added: netdev_unregister() deletes the vifs of a
   * device with the list locked, so a vif cannot be added for a device
   * that is being removed.  The table lock is taken inside the list lock.
   */

  netdev_list_lock();
  dev = netdev_findbyindex(ifindex);

  nxmutex_lock(&g_netfwd_mcast_lock);

  if (owner == NULL || mrt->owner != owner)
    {
      ret = -EACCES;
    }
  else if (vif >= NETFWD_MCAST_MAXVIFS)
    {
      ret = -ENFILE;
    }
  else if (mrt->ifindex[vif] != 0)
    {
      ret = -EADDRINUSE;
    }
  else if (!flagsok)
    {
      ret = -EINVAL;
    }
  else if (dev == NULL)
    {
      ret = -EADDRNOTAVAIL;
    }
  else
    {
      mrt->ifindex[vif] = dev->d_ifindex;
      if (vif >= mrt->maxvif)
        {
          mrt->maxvif = vif + 1;
        }

      ret = OK;
    }

  nxmutex_unlock(&g_netfwd_mcast_lock);
  netdev_list_unlock();
  return ret;
}

/****************************************************************************
 * Name: netfwd_mcast_delvif
 *
 * Description:
 *   Delete a virtual interface, as MRT_DEL_VIF and MRT6_DEL_MIF do.  The
 *   entries keep the vif in their vif bitmaps: they forward to it again if
 *   a vif with the same index is added later.
 *
 ****************************************************************************/

int netfwd_mcast_delvif(sa_family_t family, FAR const void *owner,
                        unsigned int vif)
{
  FAR struct netfwd_mrt_s *mrt = netfwd_mrt(family);
  int ret;

  if (mrt == NULL)
    {
      return -EAFNOSUPPORT;
    }

  nxmutex_lock(&g_netfwd_mcast_lock);

  if (owner == NULL || mrt->owner != owner)
    {
      ret = -EACCES;
    }
  else if (vif >= mrt->maxvif || mrt->ifindex[vif] == 0)
    {
      ret = -EADDRNOTAVAIL;
    }
  else
    {
      mrt->ifindex[vif] = 0;
      netfwd_mcast_setmaxvif(mrt);
      ret = OK;
    }

  nxmutex_unlock(&g_netfwd_mcast_lock);
  return ret;
}

/****************************************************************************
 * Name: netfwd_mcast_addmfc
 *
 * Description:
 *   Add or update the (*,G) entry of a group, as MRT_ADD_MFC and
 *   MRT_ADD_MFC_PROXY do.  Only the vifs that exist now are kept in the
 *   vif bitmap, as on Linux.
 *
 ****************************************************************************/

int netfwd_mcast_addmfc(sa_family_t family, FAR const void *owner,
                        FAR const void *group, unsigned int parent,
                        bool byparent, uint32_t vifmap)
{
  FAR struct netfwd_mrt_s *mrt = netfwd_mrt(family);
  FAR struct netfwd_mcast_s *entry;
  uint32_t exists = 0;
  int ret = OK;
  int i;

  DEBUGASSERT(group != NULL && parent < NETFWD_MCAST_MAXVIFS);

  if (mrt == NULL)
    {
      return -EAFNOSUPPORT;
    }

  nxmutex_lock(&g_netfwd_mcast_lock);

  if (owner == NULL || mrt->owner != owner)
    {
      ret = -EACCES;
      goto out;
    }

  entry = netfwd_mcast_find(family, group, parent, byparent);
  if (entry == NULL)
    {
      /* A new entry for this group */

      for (i = 0; i < CONFIG_NET_IPFORWARD_MULTICAST_NENTRIES; i++)
        {
          if (g_netfwd_mcast[i].family == 0)
            {
              entry = &g_netfwd_mcast[i];
              break;
            }
        }

      if (entry == NULL)
        {
          ret = -ENOMEM;
          goto out;
        }

      memset(entry, 0, sizeof(struct netfwd_mcast_s));
      entry->family = family;

#ifdef CONFIG_NET_IPv4
      if (family == AF_INET)
        {
          entry->group.v4 = *(FAR const in_addr_t *)group;
        }
#endif

#ifdef CONFIG_NET_IPv6
      if (family == AF_INET6)
        {
          net_ipv6addr_copy(entry->group.v6, (FAR const uint16_t *)group);
        }
#endif
    }

  for (i = 0; i < mrt->maxvif; i++)
    {
      if (mrt->ifindex[i] != 0)
        {
          exists |= NETFWD_MCAST_VIFBIT(i);
        }
    }

  entry->parent = parent;
  entry->vifmap = vifmap & exists;

out:
  nxmutex_unlock(&g_netfwd_mcast_lock);
  return ret;
}

/****************************************************************************
 * Name: netfwd_mcast_delmfc
 *
 * Description:
 *   Delete the (*,G) entry of a group, as MRT_DEL_MFC and MRT_DEL_MFC_PROXY
 *   do.
 *
 ****************************************************************************/

int netfwd_mcast_delmfc(sa_family_t family, FAR const void *owner,
                        FAR const void *group, unsigned int parent,
                        bool byparent)
{
  FAR struct netfwd_mrt_s *mrt = netfwd_mrt(family);
  FAR struct netfwd_mcast_s *entry;
  int ret = OK;

  DEBUGASSERT(group != NULL);

  if (mrt == NULL)
    {
      return -EAFNOSUPPORT;
    }

  nxmutex_lock(&g_netfwd_mcast_lock);

  if (owner == NULL || mrt->owner != owner)
    {
      ret = -EACCES;
    }
  else
    {
      entry = netfwd_mcast_find(family, group, parent, byparent);
      if (entry == NULL)
        {
          ret = -ENOENT;
        }
      else
        {
          entry->family = 0;
        }
    }

  nxmutex_unlock(&g_netfwd_mcast_lock);
  return ret;
}

/****************************************************************************
 * Name: netfwd_mcast_flush
 *
 * Description:
 *   Delete all entries and/or all vifs of a family, as MRT_FLUSH does.
 *
 ****************************************************************************/

int netfwd_mcast_flush(sa_family_t family, FAR const void *owner,
                       bool mfc, bool vifs)
{
  FAR struct netfwd_mrt_s *mrt = netfwd_mrt(family);
  int ret = OK;

  if (mrt == NULL)
    {
      return -EAFNOSUPPORT;
    }

  nxmutex_lock(&g_netfwd_mcast_lock);

  if (owner == NULL || mrt->owner != owner)
    {
      ret = -EACCES;
    }
  else
    {
      netfwd_mcast_clear(family, mrt, mfc, vifs);
    }

  nxmutex_unlock(&g_netfwd_mcast_lock);
  return ret;
}

/****************************************************************************
 * Name: netfwd_mcast_lookup
 *
 * Description:
 *   Get the egress interfaces of a multicast packet.
 *
 ****************************************************************************/

uint32_t netfwd_mcast_lookup(sa_family_t family, FAR const void *group,
                             FAR const struct net_driver_s *dev)
{
  FAR struct netfwd_mrt_s *mrt = netfwd_mrt(family);
  FAR const struct netfwd_mcast_s *entry = NULL;
  int iif = -1;
  uint32_t oifmap = 0;
  int i;

  DEBUGASSERT(group != NULL && dev != NULL);

  if (mrt == NULL)
    {
      return 0;
    }

  nxmutex_lock(&g_netfwd_mcast_lock);

  /* Nothing is forwarded without an owner.  Its vifs and entries are gone
   * with it, so the lookups below would find nothing anyway.
   */

  if (mrt->owner == NULL)
    {
      goto out;
    }

  /* The arrival vif: the highest vif of the receiving device, as
   * ipmr_find_vif() returns on Linux.  A packet that did not arrive on a
   * vif is not forwarded.
   */

  for (i = mrt->maxvif - 1; i >= 0; i--)
    {
      if (mrt->ifindex[i] == dev->d_ifindex)
        {
          iif = i;
          break;
        }
    }

  if (iif < 0)
    {
      goto out;
    }

  /* The entry of the group whose parent is the arrival vif, and which also
   * lists the arrival vif, as a (*,G) entry needs on Linux.
   */

  for (i = 0; i < CONFIG_NET_IPFORWARD_MULTICAST_NENTRIES; i++)
    {
      if (netfwd_mcast_match(&g_netfwd_mcast[i], family, group) &&
          g_netfwd_mcast[i].parent == iif &&
          (g_netfwd_mcast[i].vifmap & NETFWD_MCAST_VIFBIT(iif)) != 0)
        {
          entry = &g_netfwd_mcast[i];
          break;
        }
    }

  if (entry == NULL)
    {
      goto out;
    }

  /* Translate the vifs to forward to, except the vifs that do not exist,
   * into interface indices.  The arrival vif is not left out here: the
   * forwarding path never sends a packet back out the device that it came
   * in on.
   */

  for (i = 0; i < mrt->maxvif; i++)
    {
      if ((entry->vifmap & NETFWD_MCAST_VIFBIT(i)) != 0 &&
          mrt->ifindex[i] != 0)
        {
          oifmap |= NETFWD_MCAST_IFBIT(mrt->ifindex[i]);
        }
    }

out:
  nxmutex_unlock(&g_netfwd_mcast_lock);
  return oifmap;
}

/****************************************************************************
 * Name: netfwd_mcast_unregister
 *
 * Description:
 *   Delete the vifs of a network device that is unregistered, as Linux
 *   does on NETDEV_UNREGISTER.  The entries keep these vifs in their vif
 *   bitmaps.
 *
 ****************************************************************************/

void netfwd_mcast_unregister(FAR struct net_driver_s *dev)
{
  FAR struct netfwd_mrt_s *mrt;
  int i;

  DEBUGASSERT(dev != NULL);

  nxmutex_lock(&g_netfwd_mcast_lock);

#ifdef CONFIG_NET_IPv4
  mrt = &g_netfwd_mrt4;
  for (i = 0; i < mrt->maxvif; i++)
    {
      if (mrt->ifindex[i] == dev->d_ifindex)
        {
          mrt->ifindex[i] = 0;
        }
    }

  netfwd_mcast_setmaxvif(mrt);
#endif

#ifdef CONFIG_NET_IPv6
  mrt = &g_netfwd_mrt6;
  for (i = 0; i < mrt->maxvif; i++)
    {
      if (mrt->ifindex[i] == dev->d_ifindex)
        {
          mrt->ifindex[i] = 0;
        }
    }

  netfwd_mcast_setmaxvif(mrt);
#endif

  nxmutex_unlock(&g_netfwd_mcast_lock);
}
