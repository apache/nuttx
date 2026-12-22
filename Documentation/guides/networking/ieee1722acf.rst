==============================
IEEE 1722 ACF CAN Forwarding
==============================

NuttX can forward CAN messages between a SocketCAN network device and an
IEEE 1722 Audio Video Transport Protocol (AVTP) Control Format (ACF) stream.
The ACF stream is carried in Ethernet frames with EtherType ``0x22f0``.

Configuration
=============

Enable these options:

- ``CONFIG_NET_CAN`` for SocketCAN support.
- ``CONFIG_NET_CANFORWARD`` for CAN gateway rules.
- ``CONFIG_NET_CANFORWARD_IEEE1722ACF`` for IEEE 1722 ACF support.
- ``CONFIG_NET_NETLINK`` and ``CONFIG_NETLINK_ROUTE`` to configure streams
  and rules at run time.

``CONFIG_NET_CAN_CANFD`` enables CAN FD frames.  When it is disabled, ACF
messages are converted to classic CAN frames and payloads longer than eight
bytes are rejected.

``CONFIG_NET_IEEE1722_PKTSIZE`` limits the size of an Ethernet ACF packet.
It defaults to ``CONFIG_NET_ETH_PKTSIZE``.

Streams and Rules
=================

An ACF stream belongs to an Ethernet network device.  A stream has an index,
a destination MAC address, a stream type, a stream identifier, and either a
cycle time or a message count limit.

Add an ACF stream before adding a CAN-to-ACF gateway rule.  The gateway rule
selects a source CAN interface, the Ethernet destination interface, an ACF
stream index, a CAN bus identifier, an ACF message type, and an optional CAN
filter.

The gateway accepts CAN and CAN_BRIEF ACF messages received on Ethernet.  It
checks the configured rules on that Ethernet device before allocating a CAN
IOB.  A matching message is delivered through the normal CAN input path, so
existing CAN gateway rules can forward it to another CAN network device.

CAN FD
======

With ``CONFIG_NET_CAN_CANFD`` enabled, ACF ESI, FDF, and BRS fields are
mapped to ``struct canfd_frame.flags``.  The CAN stack identifies a CAN FD
frame by its complete frame length.  ACF input uses ``CANFD_MTU`` for a frame
whose FDF bit is set and ``CAN_MTU`` otherwise.

Without SocketCAN CAN FD support, classic CAN has no flags field.  The ACF
ESI, FDF, and BRS fields are not represented in the resulting classic frame.
