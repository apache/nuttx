===================================
Receiver-Aware Multicast Forwarding
===================================

By default, a multicast packet that is received on a network device is
forwarded through every other network device when
``CONFIG_NET_IPFORWARD_BROADCAST`` is selected, whether or not any receiver
is reachable through that device.  ``CONFIG_NET_IPFORWARD_MULTICAST`` makes
the forwarding decision depend on the receivers: a multicast packet is
forwarded only through the network devices that are listed for its group in a
multicast forwarding table.

Behavior
========

With ``CONFIG_NET_IPFORWARD_MULTICAST``:

  * A multicast packet is forwarded through the devices listed in the table
    entry of its destination group, and only through them.
  * A multicast packet whose group has no entry is not forwarded.
  * A packet is never forwarded back out the device that it was received on.
  * Broadcast packets are not affected and are still forwarded through all
    devices.
  * The other forwarding filters still apply: ``IFF_NOSRC_FORWARD`` and
    ``IFF_NODST_FORWARD``, the link-local range 224.0.0.0/24 of IPv4, the
    reserved, interface-local and link-local scopes of IPv6 (ffx0, ffx1 and
    ffx2), and the TTL or hop limit.
  * Delivery of the packet to the local host is not changed.  It still depends
    on the groups that were joined with IGMP or MLD on the receiving device.

Without ``CONFIG_NET_IPFORWARD_MULTICAST``, the behavior does not change and
no additional code or data is built.

Only IPv4 and IPv6 groups, without a source, are supported: an entry is a
``(*,G)`` entry.

Forwarding Table
================

The table has ``CONFIG_NET_IPFORWARD_MULTICAST_NENTRIES`` entries and is
statically allocated.  Each entry holds a group address, a bitmap of egress
interface indices, and an optional expiry time.  The size of an entry is about
32 bytes when IPv6 is enabled and about 24 bytes for IPv4 only.

An entry that has an expiry time is ignored once the time has elapsed, and its
slot is reused by the next entry that is added.  When a network device goes
down or is unregistered, it is removed from every entry, and an entry without
any device left is freed.

Configuration
=============

The table is configured with two ioctl commands on a socket, defined in
``nuttx/net/ioctl.h``.  The argument is a ``struct netfwd_mcastreq_s`` from
``nuttx/net/netfwd_mcast.h``:

``SIOCADDMCFWD``
    Add an egress interface to the entry of a group.  The entry is created if
    the group does not have one.  ``imr_lifetime`` is the lifetime of the entry
    in seconds, zero for an entry that does not expire.  Adding a device
    restarts the lifetime of the entry.

``SIOCDELMCFWD``
    Remove an egress interface from the entry of a group.  The entry is freed
    when no interface is left.

For example, to forward the group 239.1.1.1 through ``eth1``:

.. code-block:: c

  struct netfwd_mcastreq_s req;
  struct sockaddr_in *group = (struct sockaddr_in *)&req.imr_group;
  int sd = socket(AF_INET, SOCK_DGRAM, 0);

  memset(&req, 0, sizeof(req));
  group->sin_family      = AF_INET;
  group->sin_addr.s_addr = inet_addr("239.1.1.1");
  strlcpy(req.imr_ifname, "eth1", IFNAMSIZ);

  ioctl(sd, SIOCADDMCFWD, (unsigned long)&req);

``EINVAL`` is returned if the group is not a multicast address, ``ENODEV`` if
the interface does not exist, and ``ENOSPC`` if the table is full.
``SIOCDELMCFWD`` returns ``ENOENT`` if there is nothing to remove.

Locking
=======

The table has its own lock, private to ``netfwd_mcast.c``.  It is taken only
inside the table functions and nothing is called while it is held, so it is
a leaf lock: the packet path takes it with the lock of the receiving device
held, and the network lock is not needed to forward a packet.  The ioctls
resolve the interface name with the device list locked, and
``netdev_unregister()`` removes a device from the table with the same lock
held, so an entry cannot be added for a device that is being removed.
