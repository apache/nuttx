========================
Raw IPPROTO_IGMP Sockets
========================

A raw IGMP socket, ``socket(AF_INET, SOCK_RAW, IPPROTO_IGMP)``, receives a
copy of every IGMP packet that is accepted by the host, and sends IGMP
messages.  Multicast routing applications use it to see the IGMP traffic
of the attached networks and to send queries.

Configuration Options
=====================

``CONFIG_NET_IGMP_SOCKET``
  Enable raw IPPROTO_IGMP sockets.  Depends on ``CONFIG_NET_IGMP`` and
  ``CONFIG_NET_ICMP_SOCKET``: the sockets use the IPPROTO_ICMP socket code
  and its connection structures (``CONFIG_NET_ICMP_PREALLOC_CONNS``,
  ``CONFIG_NET_ICMP_ALLOC_CONNS`` and ``CONFIG_NET_ICMP_MAX_CONNS``).

Receiving
=========

The behavior follows Linux raw sockets for what is implemented:

  * Each open socket gets its own copy of a packet, before the packet is
    checked and processed by the IGMP protocol.  The IGMP processing does
    not change.
  * Only packets that the host accepts are delivered: the destination is
    an address of the host or a group that was joined on the receiving
    device, including 224.0.0.1.  While a socket owns the IPv4 multicast
    routing (``MRT_INIT``, see :doc:`ipforward_mcast`), IGMP packets to
    every other group are delivered too, to all raw IGMP sockets.  The
    IGMP protocol of the host does not process those.
  * The data starts with the IP header, including IP options.  A short
    buffer truncates the packet and sets ``MSG_TRUNC`` in ``msg_flags``.
  * The source address is returned as a ``struct sockaddr_in`` with a zero
    port.
  * ``ICMP_FILTER`` returns ``EOPNOTSUPP``.

Sending
=======

``sendto()`` and ``sendmsg()`` send one IGMP message, as on Linux without
``IP_HDRINCL``:

  * The data is the whole IGMP message, its checksum included.  The
    stack does not check or change it.  It must be at least 8 bytes
    (``EINVAL`` otherwise) and in one buffer (``ENOTSUP`` for more than one
    ``iovec``).  A destination address is needed (``EDESTADDRREQ``).
  * The stack adds the IPv4 header: protocol 2, the Router Alert option
    (RFC 2236 section 2, RFC 3376 section 4), the address of the device
    as the source, and the TTL below.  The message is not fragmented: one
    that does not fit in a packet fails with ``EMSGSIZE``.
  * The device is the one of ``SO_BINDTODEVICE``; else, for a multicast
    destination, the one of ``IP_MULTICAST_IF``; else the one of the
    routing lookup.
  * The TTL of a multicast destination is ``IP_MULTICAST_TTL`` (0 to 255,
    default 1); with 0 the message does not leave the host:
    ``sendto()`` succeeds and nothing is sent.  The TTL of another
    destination is ``IP_TTL`` (1 to 255, default ``IP_TTL_DEFAULT``).  -1
    restores the default.

``IP_MULTICAST_IF`` takes a ``struct ip_mreqn`` (the interface index, else
the local address), a ``struct ip_mreq`` or a ``struct in_addr`` (the local
address).  An unknown interface or address fails with ``EADDRNOTAVAIL``.
With ``SO_BINDTODEVICE``, another interface than the bound one fails with
``EINVAL``.  Index 0 with ``INADDR_ANY`` clears it.

Limitations
===========

Not supported yet: ``IP_HDRINCL``, ``bind()`` and ``connect()``, and
``MSG_TRUNC`` in the flags of ``recv()``.  ``getsockopt()`` does not
return ``IP_MULTICAST_IF``, ``IP_TTL`` or ``IP_MULTICAST_TTL``.  Packets
are kept in the read-ahead queue of the socket until they are read, so a
socket that is not read holds I/O buffers.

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

Sending a general query on ``eth0``:

.. code-block:: c

  uint8_t query[8] =
    {
      0x11, 100                  /* Membership query, 10 s */
    };

  struct ip_mreqn mreq =
    {
      .imr_ifindex = if_nametoindex("eth0")
    };

  struct sockaddr_in to =
    {
      .sin_family = AF_INET,
      .sin_addr.s_addr = HTONL(0xe0000001)   /* 224.0.0.1 */
    };

  /* query[2..3]: the checksum of the 8 bytes, computed by the caller */

  setsockopt(sd, IPPROTO_IP, IP_MULTICAST_IF, &mreq, sizeof(mreq));
  sendto(sd, query, sizeof(query), 0, (FAR struct sockaddr *)&to,
         sizeof(to));
