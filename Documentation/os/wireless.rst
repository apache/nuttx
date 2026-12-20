==================
Wireless Subsystem
==================

NuttX supports several kinds of wireless devices. The interface available to
an application depends on the radio driver and the board configuration. Wi-Fi
and 6LoWPAN devices can carry traffic through the NuttX IP stack, while
Bluetooth Low Energy uses Bluetooth interfaces and host software.

Wi-Fi
=====

Wi-Fi drivers register network interfaces such as ``wlan0``. Applications use
the usual network sockets after the interface has joined a network and has an
IP address. The :doc:`WAPI utility </applications/wireless/wapi/index>` can
scan for access points, configure credentials, and connect to a network. See
the selected board's documentation for its Wi-Fi driver and configuration.

Bluetooth Low Energy
====================

Bluetooth support separates the radio controller from the host stack. The
:doc:`NimBLE application </applications/wireless/nimble/index>` provides one
host-stack option. The
:doc:`Bluedroid application </applications/wireless/bluedroid/index>` supports
Classic Bluetooth and BLE using the ESP-IDF host stack. The
:doc:`ZBlue application </applications/wireless/zblue/index>` uses the Zephyr
Bluetooth host stack. The
:doc:`btsak utility </applications/wireless/btsak/index>` provides commands
for tasks such as scanning, advertising, and GATT access.
The controller and enabled host stack determine which features are available.

IEEE 802.15.4 and packet radios
================================

The ``wireless/ieee802154`` code provides IEEE 802.15.4 MAC support. An
application can use a MAC character device such as ``/dev/ieee0`` to work with
frames directly, or use a network interface such as ``wpan0`` with sockets.
The :doc:`i8sak utility </applications/wireless/i8sak/index>` shows both
interfaces. NuttX also has a generic packet-radio layer in
``wireless/pktradio`` for radios outside the IEEE 802.15.4 MAC interface.

For IPv6 networking over low-power radio links, see
:doc:`6LoWPAN </os/networking/sixlowpan>`. For user-space tools and libraries
for these wireless technologies, see
:doc:`Wireless Libraries and NSH Add-Ons </applications/wireless/index>`.
