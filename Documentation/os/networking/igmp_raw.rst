========================
Raw IPPROTO_IGMP Sockets
========================

A raw IGMP socket, ``socket(AF_INET, SOCK_RAW, IPPROTO_IGMP)``, receives a
copy of every IGMP packet that is accepted by the host.  Multicast routing
applications use it to see the IGMP traffic of the attached networks.

Configuration Options
=====================

``CONFIG_NET_IGMP_SOCKET``
  Enable raw IPPROTO_IGMP sockets.  Depends on ``CONFIG_NET_IGMP`` and
  ``CONFIG_NET_ICMP_SOCKET``: the sockets use the IPPROTO_ICMP socket code
  and its connection structures (``CONFIG_NET_ICMP_PREALLOC_CONNS``,
  ``CONFIG_NET_ICMP_ALLOC_CONNS`` and ``CONFIG_NET_ICMP_MAX_CONNS``).

Behavior
========

The behavior follows Linux raw sockets for what is implemented:

  * Each open socket gets its own copy of a packet, before the packet is
    checked and processed by the IGMP protocol.  The IGMP processing does
    not change.
  * Only packets that the host accepts are delivered: the destination is
    an address of the host or a group that was joined on the receiving
    device, including 224.0.0.1.
  * The data starts with the IP header, including IP options.  A short
    buffer truncates the packet and sets ``MSG_TRUNC`` in ``msg_flags``.
  * The source address is returned as a ``struct sockaddr_in`` with a zero
    port.
  * ``ICMP_FILTER`` returns ``EOPNOTSUPP``.

Not supported yet: sending (``EOPNOTSUPP``), ``bind()`` and ``connect()``,
and ``MSG_TRUNC`` in the flags of ``recv()``.  Packets are kept in the
read-ahead queue of the socket until they are read, so a socket that is
not read holds I/O buffers.

Usage
=====

.. code-block:: c

  uint8_t buffer[128];
  struct sockaddr_in from;
  socklen_t fromlen = sizeof(from);
  int sd = socket(AF_INET, SOCK_RAW, IPPROTO_IGMP);

  /* buffer starts with the IP header, the IGMP message follows it */

  recvfrom(sd, buffer, sizeof(buffer), 0,
           (FAR struct sockaddr *)&from, &fromlen);
