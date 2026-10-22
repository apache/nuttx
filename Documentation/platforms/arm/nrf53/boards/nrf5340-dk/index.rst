=================
Nordic nRF5340 DK
=================

.. tags:: arch:arm, chip:nrf53, part:nrf5340, vendor:nordic

The `nRF5340-DK (PCA10092) <https://www.nordicsemi.com/Products/Development-hardware/nrf5340-dk>`_
is a development board based on the nRF5340 from Nordic.

Serial Console
==============

Serial console for the application core:

===== ============ =============
Pin   Signal       Notes
===== ============ =============
P1.01 APP UART0 TX virtual COM 0
P1.00 APP UART0 RX virtual COM 0
===== ============ =============

Serial console for the network core:

===== ============ =============
Pin   Signal       Notes
===== ============ =============
P0.20 NET UART0 TX virtual COM 1
P0.22 NET UART0 RX virtual COM 1
===== ============ =============

LEDs and Buttons
================

LEDs
----
The PCA10092 has 4 user-controllable LEDs:

====  =======
LED   MCU
====  =======
LED1  P0.28
LED2  P0.29
LED3  P0.30
LED4  P0.31
====  =======

A low output illuminates the LED.

CONFIG_ARCH_LEDS
----------------

If CONFIG_ARCH_LEDS is not defined, then the LEDs are completely under
control of the application.  The following interfaces are then available
for application control of the LEDs::

  uint32_t board_userled_initialize(void);
  void board_userled(int led, bool ledon);
  void board_userled_all(uint32_t ledset);

Pushbuttons
-----------

=======  =======
BUTTON   MCU
=======  =======
BUTTON1  P0.23
BUTTON2  P0.24
BUTTON3  P0.08
BUTTON4  P0.09
=======  =======

Configurations
==============

Each configuration is maintained in a sub-directory and can be selected as
follow::

  tools/configure.sh nrf5340-dk:<subdir>

Where <subdir> is one of the following:

adc_cpuapp
----------

This configuration shows the use of the ADC peripheral.

composite_cpuapp
----------------

NuttShell configuration for the application core with support for CDC/ACM with
RNDIS composite driver.

ieee802154_6lowpan_cpunet
-------------------------

6LoWPAN over the IEEE 802.15.4 MAC on the network core (``wpan0``), with
``ping6`` and the ``udp`` and ``nettest`` examples. The application core
must run a configuration that boots the network core, for example
``nsh_cpuapp``.

ieee802154_mac_cpunet
---------------------

IEEE 802.15.4 MAC on the network core with the ``i8sak`` tool on
``/dev/ieee0`` (console on J-Link VCOM1). The application core must run a
configuration that boots the network core, for example ``nsh_cpuapp``.

ieee802154_rpmsg_cpuapp
-----------------------

IPv6 on the application core over the RPMSG net driver (``eth0``), with
``ping6`` and the ``udp`` and ``nettest`` examples. Pair with
``ieee802154_rpmsg_cpunet``.

ieee802154_rpmsg_cpunet
-----------------------

6LoWPAN on the network core (``wpan0``) with the RPMSG net driver server
(``eth0``) and IPv6 forwarding between the two interfaces, with ``i8sak``
and ``ping6``. Pair with ``ieee802154_rpmsg_cpuapp``.

Example, the network core is the PAN coordinator and a remote node
associated with it got the short address ``0B:00``::

  cpunet: i8 /dev/ieee0 startpan cd:ab
  cpunet: i8 set saddr 0A:00
  cpunet: i8 acceptassoc
  remote: i8 /dev/ieee0 assoc -p cd:ab -s 0A:00
  remote: ifup wpan0
  remote: ifconfig wpan0 inet6 fd00:2::ff:fe00:b prefixlen 64 dr fd00:2::ff:fe00:a
  cpunet: ifup wpan0
  cpunet: ifconfig wpan0 inet6 fd00:2::ff:fe00:a prefixlen 64
  cpunet: ifconfig eth0 inet6 fd00:1::1 prefixlen 64
  cpunet: ifup eth0
  cpuapp: ifconfig eth0 inet6 fd00:1::2 prefixlen 64 dr fd00:1::1
  cpuapp: ifup eth0
  cpuapp: ping6 fd00:2::ff:fe00:b

ieee802154_starhub_cpunet
-------------------------

6LoWPAN star hub on the network core (``wpan0``), run on the PAN
coordinator. It forwards packets between the
``ieee802154_starpoint_cpunet`` nodes. Applications as in
``ieee802154_6lowpan_cpunet``. The application core must
run a configuration that boots the network core, for example
``nsh_cpuapp``.

ieee802154_starpoint_cpunet
---------------------------

6LoWPAN star point on the network core (``wpan0``). It sends all packets
to the PAN coordinator it associated with. Applications as in
``ieee802154_6lowpan_cpunet``. The application core must
run a configuration that boots the network core, for example
``nsh_cpuapp``.

nsh_cpuapp
----------

Basic NuttShell configuration for the application core (console enabled in UART0,
exposed via J-Link VCOM0, at 115200 bps).

nsh_cpunet
----------

Basic NuttShell configuration for the network core (console enabled in UART0,
exposed via J-Link VCOM1, at 115200 bps).

ostest_tickless_cpuapp
----------------------

This is a NSH configuration that includes ``apps/testing/ostest`` as a builtin
and enable support for the tick-less OS.

pwm_cpuapp
----------

This configuration shows the use of the PWM peripheral.

qspi_cpuapp
-----------

NuttShell configuration with enabled support for on-board MX25R QSPI memory.

rpmsghci_bt_cpuapp
------------------

This configuration enables RPMSG Bluetooth HCI client on the application core
and uses NuttX BLE stack for the host-layer

rpmsghci_nimble_cpuapp
----------------------

This configuration enables RPMSG Bluetooth HCI client on the application core
and uses nimBLE for the host-layer

rpmsghci_sdc_cpunet
-------------------

This configuration enables RPMSG Bluetooth HCI server on the network core which
can be accessed using RPMSG Bluetooth HCI client on the application core.

rptun_cpuapp
------------

This configuration enables basic RPTUN support on the application core.
The ``rptun`` command will be available from NSH.

rptun_cpunet
------------

This configuration enables basic RPTUN support on the network core.
The ``rptun`` command will be available from NSH.

sdc_cpunet
----------

Enables Nordic's SoftDevice controller on the network core and uses NuttX BLE stack for the host-layer.
The ``btsak`` application is included as a builtin.

sdc_nimble_cpunet
-----------------

Enables Nordic's SoftDevice controller on the network core and uses nimBLE for the host-layer.
The ``nimble`` test application can be used to enable a simple GATT server.

timer_cpuapp
------------

This configuration shows the use of the TIMER peripheral.
