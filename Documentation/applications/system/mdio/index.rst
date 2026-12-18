``mdio`` PHY MDIO tool
======================

Enable ``CONFIG_SYSTEM_MDIO`` and ``CONFIG_NETDEV_PHY_IOCTL``. The
command uses an IPv4 datagram socket and sends requests to ``eth0``.
The Ethernet driver must implement the PHY register ioctls.

To read register 1 at PHY address 0::

   nsh> mdio 0 1

Both arguments are hexadecimal. A successful read prints a hexadecimal
value. Use the PHY address for your board. Giving only the PHY address
requests registers 0 through 31. Adding a third argument writes a value.
