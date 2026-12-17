``wakeonlan`` WakeOnLAN support
===============================

Enable ``CONFIG_NETUTILS_WAKEONLAN`` with UDP and socket options
enabled. The sender uses an IPv4 UDP socket, so it also needs IPv4
connectivity. The command name defaults to ``wol``.

Pass the target machine's Ethernet MAC address:

.. code-block:: console

   nsh> wol 02:00:00:00:00:01

The default UDP destination is ``255.255.255.255:9``. Use ``-i``
to specify another IPv4 destination or ``-p`` to select a port.

.. code-block:: console

   nsh> wol -i 192.0.2.255 -p 9 02:00:00:00:00:01

The command reports socket or send errors. A successful send only
confirms that the packet was accepted by the local socket. The target
must support and enable Wake-on-LAN, and its network must deliver the
packet.
