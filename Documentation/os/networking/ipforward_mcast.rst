====================================
Multicast Routing With MRT_* Options
====================================

By default, a multicast packet that is received on a network device is
forwarded through every other network device when
``CONFIG_NET_IPFORWARD_BROADCAST`` is selected, whether or not any receiver
is reachable through that device.  With ``CONFIG_NET_IPFORWARD_MULTICAST``,
multicast packets are forwarded only as a multicast routing application
configures it, with a subset of the ``MRT_*`` socket options of Linux
(``MRT6_*`` for IPv6).

Behavior
========

With ``CONFIG_NET_IPFORWARD_MULTICAST``:

  * Nothing is forwarded until an application becomes the owner of the
    multicast routing of the address family, and nothing is forwarded after
    it releases it.
  * The owner adds the network devices that take part as virtual interfaces
    (vifs, or mifs for IPv6), and adds ``(*,G)`` entries.  An entry gives the
    vif that its group arrives on, its parent, and the vifs it is forwarded
    to.
  * A multicast packet is forwarded only if it arrived on a vif and an entry
    of its group matches that vif: the parent must be a vif of the device
    that received the packet, and the arrival vif must also be among the vifs
    of the entry, as Linux requires of a ``(*,G)`` entry.  The packet is then
    forwarded through the other vifs of the entry.
  * A packet is never forwarded back out the device that it was received on.
  * Broadcast packets are not affected and are still forwarded through all
    devices.
  * The other forwarding filters still apply: ``IFF_NOSRC_FORWARD`` and
    ``IFF_NODST_FORWARD``, the link-local range 224.0.0.0/24 of IPv4, the
    reserved, interface-local and link-local scopes of IPv6 (ffx0, ffx1 and
    ffx2), and the TTL or hop limit.
  * Delivery of the packet to the local host is not changed.  It still depends
    on the groups that were joined with IGMP or MLD on the receiving device.
    The exception is IGMP: while IPv4 multicast routing has an owner, raw
    ``IPPROTO_IGMP`` sockets also receive the IGMP packets sent to groups that
    were not joined, so that the owner sees the reports of other hosts.

Without ``CONFIG_NET_IPFORWARD_MULTICAST``, the behavior does not change, the
``MRT_*`` options fail with ``ENOPROTOOPT``, and no additional code or data is
built.

The option depends on ``CONFIG_NET_SOCKOPTS`` and on the raw sockets that
carry the options: ``CONFIG_NET_IGMP_SOCKET`` for IPv4 (see
:doc:`igmp_raw`) and ``CONFIG_NET_ICMPv6_SOCKET`` for IPv6.

Ownership
=========

The owner of IPv4 multicast routing is a raw ``IPPROTO_IGMP`` socket, the
owner of IPv6 multicast routing a raw ``IPPROTO_ICMPV6`` socket.  The two
families are independent: each has its own owner, vifs and entries.

  * ``MRT_INIT`` makes the socket the owner.  It fails with ``EADDRINUSE`` if
    the family already has one, also if it is the same socket.
  * Every other option can be set by the owner.  A socket that is not the
    owner can set them if its task holds ``PR_CAP_ADMIN``, and fails with
    ``EACCES`` if not.
  * ``MRT_DONE``, or closing the last descriptor of the owner, releases the
    ownership and deletes all vifs and entries of the family.  A ``dup()``'ed
    descriptor keeps the ownership until the last one is closed.  A socket
    that is not the owner cannot do it, whatever its capabilities.

NuttX has no ``CAP_NET_ADMIN``.  ``PR_CAP_ADMIN``, the capability to act
outside one's own process, takes its place (see :ref:`capabilities`).  It is
checked with ``CONFIG_SCHED_CAPABILITIES``.  Without that option every task
holds it: any socket can then change the vifs and entries while there is an
owner, but still cannot release the routing with ``MRT_DONE``.  Any task that
can open the raw socket can become the owner while there is none.

Options
=======

The options are set with ``setsockopt()`` at the level ``IPPROTO_IP``
(``IPPROTO_IPV6`` for IPv6).  The names, values and structures are those of
Linux, from ``netinet/ip_mroute.h`` and ``netinet6/ip6_mroute.h``.  Only what
is supported is defined there.

``MRT_INIT``, ``MRT6_INIT``
    Become the owner.  The argument is an ``int``.

``MRT_DONE``, ``MRT6_DONE``
    Release the ownership and delete everything.  ``setsockopt()`` refuses a
    ``NULL`` argument with ``EFAULT`` in NuttX, for every option, so pass an
    ``int`` even though it is not used.

``MRT_ADD_VIF``, ``MRT_DEL_VIF``
    Add or delete a vif, with a ``struct vifctl``.  Only ``VIFF_USE_IFINDEX``
    is supported: the device is given by ``vifc_lcl_ifindex``.
    ``vifc_threshold`` and ``vifc_rate_limit`` are ignored.

``MRT6_ADD_MIF``, ``MRT6_DEL_MIF``
    Add a mif with a ``struct mif6ctl``, the device given by ``mif6c_pifi``
    and ``mif6c_flags`` 0, or delete one, given by its ``mifi_t`` index.

``MRT_ADD_MFC``, ``MRT_DEL_MFC``, ``MRT6_ADD_MFC``, ``MRT6_DEL_MFC``
    Add or delete the ``(*,G)`` entry of a group, with a ``struct mfcctl``
    (``struct mf6cctl``).  The source must be ``INADDR_ANY`` (``::``).
    Adding an entry that exists replaces its parent and its vifs.  For IPv4,
    ``mfcc_ttls`` gives the TTL threshold of each vif, as on Linux: a packet
    is forwarded to a vif if its TTL is above the threshold, so a threshold
    of 1 forwards every packet that is not about to expire, and 0 and 255
    mean that the vif is not used.  For IPv6, the mifs in ``mf6cc_ifset`` are
    forwarded to, as with a threshold of 1.  Only the vifs that exist when
    the entry is added are kept, as on Linux.

``MRT_ADD_MFC_PROXY``, ``MRT_DEL_MFC_PROXY``, and the ``MRT6_`` forms
    The same, but they only match an entry of the group with the same
    parent, so that a group can have entries for several parents.

``MRT_FLUSH``, ``MRT6_FLUSH``
    Delete all entries (``MRT_FLUSH_MFC``) and/or all vifs
    (``MRT_FLUSH_VIFS``).  There are no static entries or vifs, so the
    ``_STATIC`` flags delete nothing.

``MRT_VERSION``, ``MRT6_VERSION``
    ``getsockopt()`` returns ``0x0305``.

``MRT_ASSERT``, ``MRT_PIM`` and ``MRT_TABLE`` and their ``MRT6_`` forms are not
supported and fail with ``ENOPROTOOPT``.

For example, to forward the group 239.1.1.1 from the device with interface
index 1 to the device with index 2:

.. code-block:: c

  struct vifctl vif;
  struct mfcctl mfc;
  int one = 1;
  int sd = socket(AF_INET, SOCK_RAW, IPPROTO_IGMP);

  setsockopt(sd, IPPROTO_IP, MRT_INIT, &one, sizeof(one));

  memset(&vif, 0, sizeof(vif));
  vif.vifc_flags       = VIFF_USE_IFINDEX;
  vif.vifc_vifi        = 0;
  vif.vifc_lcl_ifindex = 1;
  setsockopt(sd, IPPROTO_IP, MRT_ADD_VIF, &vif, sizeof(vif));

  vif.vifc_vifi        = 1;
  vif.vifc_lcl_ifindex = 2;
  setsockopt(sd, IPPROTO_IP, MRT_ADD_VIF, &vif, sizeof(vif));

  memset(&mfc, 0, sizeof(mfc));
  mfc.mfcc_mcastgrp.s_addr = inet_addr("239.1.1.1");
  mfc.mfcc_parent          = 0;
  mfc.mfcc_ttls[0]         = 1;   /* The parent must be listed too */
  mfc.mfcc_ttls[1]         = 1;
  setsockopt(sd, IPPROTO_IP, MRT_ADD_MFC, &mfc, sizeof(mfc));

  /* Keep sd open: closing it deletes the configuration */

Errors
======

The errors are those of Linux for the same cases:

  * ``EOPNOTSUPP``: the socket is not a raw ``IPPROTO_IGMP`` (or
    ``IPPROTO_ICMPV6``) socket, or an entry has a source or no group.
  * ``EACCES``: the socket is not the owner and its task does not hold
    ``PR_CAP_ADMIN``, or ``MRT_DONE`` on a socket that is not the owner.
  * ``EADDRINUSE``: ``MRT_INIT`` when there is an owner, or a vif that
    exists.
  * ``ENFILE``: a vif index, or the parent of an entry that is added, is
    ``MAXVIFS`` or more.
  * ``EADDRNOTAVAIL``: there is no device with the interface index, or the vif
    to delete does not exist.
  * ``EINVAL``: a wrong argument length, unsupported vif flags, or a group
    that is not multicast.
  * ``ENOENT``: the entry to delete does not exist.
  * ``ENOMEM``: the table is full.

Table
=====

The table has ``CONFIG_NET_IPFORWARD_MULTICAST_NENTRIES`` entries, shared by
IPv4 and IPv6, and is statically allocated.  Each entry holds a group, its
parent, a bitmap of its vifs and the TTL threshold of each: 56 bytes when
IPv6 is enabled and 44 bytes for IPv4 only.  Entries do not expire.  Each family also has up to 32 vifs.

When a network device goes down, its vifs and entries are kept, as on Linux.
Nothing is forwarded through it while it is down, and forwarding resumes when
it comes back up.  When a device is unregistered, its vifs are deleted, so that
a device that later gets the same interface index does not inherit them.  The
entries keep the deleted vifs in their bitmaps: they forward to a vif again
once one is added with the same index, as on Linux.

Not Supported Yet
=================

The following parts of Linux multicast routing are not supported yet and are
planned as follow-ups:

  * ``(S,G)`` entries, with a source.
  * The ``IGMPMSG_NOCACHE`` and ``MRT6MSG_NOCACHE`` messages that tell the
    owner about packets of a group without an entry.  Routing daemons such
    as smcroute need them, and ``(S,G)`` entries, to install routes.
  * The statistics ioctls ``SIOCGETVIFCNT``, ``SIOCGETSGCNT`` and their IPv6
    forms.
  * Several vifs for one network device.  Linux allows it, but here a device
    has one vif at most and ``MRT_ADD_VIF`` and ``MRT6_ADD_MIF`` fail with
    ``EADDRINUSE`` for a second one, so the parent of an entry and the arrival
    vif are the same vif.

Locking
=======

The table has its own lock, private to ``netfwd_mcast.c``.  It is taken only
inside the table functions and nothing is called while it is held, so it is
a leaf lock: the packet path takes it with the lock of the receiving device
held, and the network lock is not needed to forward a packet.  Adding a vif
looks the device up with the device list locked, and ``netdev_unregister()``
deletes the vifs of a device with the same lock held, so a vif cannot be
added for a device that is being removed.  The owner is released before its
connection is freed, so a socket that reuses the connection does not inherit
the ownership.
