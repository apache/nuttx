========================
``igmpproxy`` IGMP proxy
========================

Forwards multicast traffic from one upstream network to the downstream
networks that have receivers, like ``igmpproxy`` on Linux.  It is for a
router at the edge of a network, where a multicast routing protocol is not
needed.  IPv4 only.

.. code-block:: console

  nsh> igmpproxy -u eth0 -d eth1 -d wlan0 &

``-u <device>``
  The upstream: the device that the multicast traffic comes from.

``-d <device>``
  A downstream: a device with receivers.  Can be given more than once, up to
  ``CONFIG_NETUTILS_IGMPPROXY_MAXDOWN`` times (4 by default).

``-i <seconds>``
  Query interval, 125 by default, at most 3600.

``-r <seconds>``
  Maximum response time of the queries, 10 by default, at most 25 and less
  than the interval.

``-f``
  Fast leave: stop to forward a group at the first leave, without a query for
  other members.  For downstreams with one host.

``-n``
  Send no queries.  Another router on each downstream must send them.

Stop it with ``SIGTERM`` or ``SIGINT``: ``kill -15 <pid>``.

Behavior
========

  * The hosts of the downstreams tell with IGMPv1, v2 or v3 reports which
    groups they want.  The proxy joins these groups on the upstream and
    forwards them to the downstreams that have members.
  * The routes have no source.  A host that asks for some sources of a group
    with IGMPv3 gets all of them.
  * After a leave, the proxy asks twice for other members of the group and
    stops to forward it after 2 seconds if there is no report.  A membership
    without reports ends after two query intervals and the response time.
  * The proxy sends IGMPv2 queries on each downstream unless a router with a
    lower address does.
  * Groups of 224.0.0.0/24, and traffic from a downstream, are not forwarded.

Addresses
=========

A raw IGMP socket does not tell on which device a packet arrived.  The proxy
finds the downstream from the source address of the host, so each downstream
needs an address in the subnet of its hosts, and two devices cannot be in the
same subnet.  With ``CONFIG_NETDEV_MULTIPLE_IPv4`` all addresses of a device
are used for this.

The queries always have the first address of the device as their source.
While it is not set, no queries are sent on the device.

Configuration
=============

``CONFIG_NETUTILS_IGMPPROXY``
  Enable the program.  Depends on ``CONFIG_NET_IPFORWARD_MULTICAST`` (see
  :doc:`/os/networking/ipforward_mcast`), ``CONFIG_NET_IGMP_SOCKET``,
  ``CONFIG_NET_UDP`` and ``CONFIG_NET_BROADCAST``.

``CONFIG_NETUTILS_IGMPPROXY_PROGNAME``
  Name of the program, ``igmpproxy`` by default.

``CONFIG_NETUTILS_IGMPPROXY_PRIORITY``
  Priority of the task, 100 by default.

``CONFIG_NETUTILS_IGMPPROXY_STACKSIZE``
  Stack size of the task, ``CONFIG_DEFAULT_TASK_STACKSIZE`` by default.

``CONFIG_NETUTILS_IGMPPROXY_MAXDOWN``
  Maximum number of downstreams, 4 by default, at most 31.

``CONFIG_NETUTILS_IGMPPROXY_MAXGROUPS``
  Maximum number of groups, at most 255.  Each one also needs an entry of the
  multicast routing table, so the default is the size of that table,
  ``CONFIG_NET_IPFORWARD_MULTICAST_NENTRIES``.

The proxy uses one UDP socket, two for each downstream and one for each group.
The default of 8 preallocated UDP connections is enough for 5 groups with one
downstream: raise ``CONFIG_NET_UDP_PREALLOC_CONNS`` or set
``CONFIG_NET_UDP_ALLOC_CONNS`` for more.

Limitations
===========

  * Hosts send IGMPv2 reports to the group itself.  A network device that
    filters multicast addresses in hardware does not receive the reports of
    groups that this host has not joined on it.  Such a device must receive
    all multicast packets.  IGMPv3 reports and IGMPv2 leaves are not
    affected.
  * Reports with the source address 0.0.0.0 are ignored.
  * A device that is unregistered while the proxy runs is not used again
    when it comes back.  Start the proxy again.
