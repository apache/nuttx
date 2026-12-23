===============================================================
Infineon AURIX TC4X7 - KIT_TC4D7XP_COM_TRB (TRIBOARD_TC4X7_COM)
===============================================================

.. tags:: arch:tricore, chip:tc4d7, vendor:infineon

The `KIT_TC4D7XP_COM_TRB (TRIBOARD_TC4X7_COM) <https://www.infineon.com/evaluation-board/KIT-TC4D7XP-COM-TRB>`__
is an application kit with the Infineon AURIX TC4D7XP. The NuttX console is
ASCLIN0 (TX on P14.0, RX on P14.1) at 115200 baud.

Toolchains
==========

The AURIX GCC and the TASKING compiler are supported, with make and CMake.

Configurations
==============

Each configuration is maintained in a sub-directory and can be selected as
follows::

  tools/configure.sh triboard-tc4x7-com:<subdir>

nsh
---

NuttShell with the ostest and hello examples::

  tools/configure.sh triboard-tc4x7-com:nsh

User LEDs
=========

The LEDs D402 to D405 are on P33.0, P33.1, P33.4 and P33.5, LEDs D406 to D409 are on
P13.0 to P13.3 and are ON when their pin is low.  With ``CONFIG_GPIO_LOWER_HALF`` the
board registers them through the GPIO driver of port 33 as ``/dev/gpio0`` to ``/dev/gpio3``,
port 13 as ``/dev/gpio4`` to ``/dev/gpio7``, OFF at boot, for example for the ``gpio`` example::

  nsh> gpio -o 0 /dev/gpio0
