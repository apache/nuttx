================================================
Infineon AURIX TC397XA (KIT_A2G_TC397XA_3V3_TFT)
================================================

.. tags:: arch:tricore, chip:tc397, vendor:infineon

The `KIT_A2G_TC397XA_3V3_TFT <https://www.infineon.com/evaluation-board/KIT-A2G-TC397XA-3V3-TFT>`__
is an application kit with the Infineon AURIX TC397XA. The NuttX console is
ASCLIN0 (TX on P14.0, RX on P14.1) at 115200 baud.

Toolchains
==========

The AURIX GCC and the TASKING compiler are supported, with make and CMake.

Configurations
==============

Each configuration is maintained in a sub-directory and can be selected as
follows::

  tools/configure.sh a2g-tc397xa-3v3-tft:<subdir>

nsh
---

NuttShell with the ostest and hello examples::

  tools/configure.sh a2g-tc397xa-3v3-tft:nsh
