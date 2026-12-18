``ipcfg`` IP Configuration File Support
=======================================

Enable ``CONFIG_FSUTILS_IPCFG`` with IPv4 or IPv6. In default text
mode, place interface profiles under ``CONFIG_IPCFG_PATH``. The default
path for ``eth0`` is ``/etc/sysconfig/network-scripts/ipcfg-eth0``.

An example IPv4 profile is::

   DEVICE=eth0
   IPv4PROTO=static
   IPv4IPADDR=192.0.2.10
   IPv4NETMASK=255.255.255.0

Read it with ``ipcfg_read()`` and ``AF_INET``. Creating the file does
not configure the interface. Disable ``CONFIG_IPCFG_WRITABLE`` for
read-only deployments. Binary character-device mode interprets the path
as a device and uses ``CONFIG_IPCFG_OFFSET`` as a byte offset.
