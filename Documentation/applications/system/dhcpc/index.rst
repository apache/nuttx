``dhcpc`` DHCP Address Renewal
==============================

Enable ``CONFIG_SYSTEM_DHCPC_RENEW`` on a system with UDP and IPv4.
This selects the DHCP client library. The command name defaults to
``renew`` and can be changed with ``CONFIG_DHCPC_RENEW_PROGNAME``.

Pass the name of the interface that should use DHCP. For example, on a
network with a reachable DHCP server:

.. code-block:: console

   nsh> renew eth0

The client requests an IPv4 lease and applies the obtained address to
the selected interface. It also applies the subnet mask and default
gateway when the corresponding values are supplied. The command exits
with a failure status if address acquisition fails. Use a connection
that can tolerate an address change when running this on a configured
interface.
