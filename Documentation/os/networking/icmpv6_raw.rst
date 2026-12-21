==========================
Raw IPPROTO_ICMPV6 Sockets
==========================

A raw ICMPv6 socket, ``socket(AF_INET6, SOCK_RAW, IPPROTO_ICMPV6)``, receives
a copy of the ICMPv6 messages that the host accepts, and sends ICMPv6
messages.  It needs ``CONFIG_NET_ICMPv6_SOCKET``.

Sending
=======

The stack adds the IPv6 header and the checksum.  With
``CONFIG_NET_SOCKOPTS``, these options of level ``IPPROTO_IPV6`` change the
headers:

``IPV6_UNICAST_HOPS`` and ``IPV6_MULTICAST_HOPS``
  The hop limit.  The default is 255.  NuttX keeps one value for both, so
  the last option that was set counts for all packets of the socket.
  ``IPV6_MULTICAST_HOPS`` needs ``CONFIG_NET_MLD``.

``IPV6_HOPOPTS``
  A Hop-by-Hop Options header for all packets of the socket (RFC 3542), in
  the format of the packet.  The stack sets the next header field.  The size
  must be 8 bytes, enough for one Router Alert option.  Size 0 removes the
  header.

As on Linux, the stack does not add a Router Alert option by itself.  An MLD
query needs one, and hop limit 1 (RFC 3810 section 5):

.. code-block:: c

  static const uint8_t alert[8] =
  {
    0, 0,        /* Next header (set by the stack), length */
    5, 2, 0, 0,  /* Router Alert, value 0: MLD */
    1, 0         /* PadN */
  };

  int hops = 1;

  setsockopt(sd, IPPROTO_IPV6, IPV6_MULTICAST_HOPS, &hops, sizeof(hops));
  setsockopt(sd, IPPROTO_IPV6, IPV6_HOPOPTS, alert, sizeof(alert));
