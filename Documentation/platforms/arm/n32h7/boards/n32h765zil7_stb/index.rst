=============================
N32H765ZIL7 Development Board
=============================

.. tags:: arch:arm, arch:armv7e-m, chip:n32h7, part:n32h765, vendor:nations

.. figure:: n32h765zil7_stb.jpg
   :scale: 30 %
   :align: center
   :alt: N32H765ZIL7 development board

   N32H765ZIL7 development board from Nations Technologies.

The N32H765ZIL7 is a high-performance Cortex-M7 development board from Nations
Technologies, featuring a 600 MHz ARM Cortex-M7 core, 1.5 MB SRAM, and 2 MB
on-chip SIP Flash. It is designed for industrial control, IoT gateways, and
other compute-intensive applications.

Features
========

The current NuttX BSP supports the following features:

- MCU: N32H765ZIL7 (ARM Cortex-M7 @ 600 MHz)
- 1.5 MB SRAM (configurable as ITCM/DTCM/AXI SRAM)
- 2 MB SIP Flash (with cache limitations, see note)
- GPIO, EXTI, RCC, UART (console)
- TIM: timer, PWM, oneshot, tickless
- DMA (chained transfers)
- USBHS (Device and Host modes, external ULPI PHY required for HS)
- SDMMC (ADMA2 support)
- CORDIC hardware accelerator
- FLASH (MTD driver)
- UID

**Not yet supported:** ADC, DAC, I2C, SPI, ETH, CAN/FDCAN, RTC, WDT.

.. note::
   The SIP Flash on this chip does not work well with cache. For maximum
   performance, critical code should be placed in ITCM (zero-wait memory).

Buttons and LEDs
================

The board provides three user-controllable LEDs (Green, Blue, Red) and several
buttons.

=========== ========
LEDs        Pins
=========== ========
Green (LD1) GPIO PA1
Blue  (LD2) GPIO PA2
Red   (LD3) GPIO PA3
=========== ========

============ ========
Buttons      Pins
============ ========
Wakeup (B1)  GPIO PA0
Key1         GPIO PC0
Key2         GPIO PC1
Key3         GPIO PC2
============ ========


Pin Mapping
===========

The following table lists the default pin assignments for the N32H765ZIL7 board.
For a complete list, refer to `boards/arm/n32h7/n32h765zil7_stb/include/board.h`.

===== ============ ===================================================
Pin   Signal       Function
===== ============ ===================================================
PA9   USART1_TX    Console output (default)
PA10  USART1_RX    Console input (default)
PA11  USBHS1_DM    USBHS1 data-
PA12  USBHS1_DP    USBHS1 data+
PB14  USBHS2_DM    USBHS2 data-
PB15  USBHS2_DP    USBHS2 data+
PC6   USBHS1_PWRON Power control for USBHS1 (output)
PD12  USBHS2_PWRON Power control for USBHS2 (output)

===== ============ ===================================================

Power Supply
============

The board can be powered via USB (5V) or an external DC supply. It includes an
on-board voltage regulator to generate 3.3V for the MCU and peripherals.

Installation
============

To build NuttX for this board, you will need the standard ARM GCC toolchain
(version 10.2 or later) or Clang (14+). Installation instructions are the same
as for other Cortex-M boards. For details, see the
:doc:`/quickstart/install` guide.

Building NuttX
==============

This board supports both the traditional Makefile build system and the newer
CMake/Ninja build system.

Makefile (GCC):
  .. code:: console

     $ cd nuttx
     $ ./tools/configure.sh n32h765zil7:nsh
     $ make -j$(nproc)

Makefile (Clang):
  .. code:: console

     $ ./tools/configure.sh n32h765zil7:nsh
     $ make menuconfig   # select Clang toolchain
     $ make -j$(nproc)

CMake/Ninja (GCC only):
  .. code:: console

     $ cd nuttx
     $ cmake -B build -DBOARD_CONFIG=n32h765zil7:nsh -G Ninja
     $ ninja -C build

The resulting image (`nuttx.bin` or `nuttx.elf`) can be found in the build
directory.

Flashing and Debugging
======================

The n32h765zil7_stb can be programmed via JTAG/SWD using a debug probe.

**Supported debugger**:

   - Probe-rs(`Nsing Community Package <https://github.com/NSING-Community/probe-rs.git>`_)
   - J-Link(If the version is too low, please install the `support package <https://update.nsingtech.com/download/n32sdk/Common_Platform/Soft_Development_Platform/JLink_tool_adds_Nations_chip_V1.6.0.zip>`_)
  
  .. code:: console

      $ probe-rs download --chip N32H765xIx7 build/nuttx
             Erasing ✔ 100% [####################] 432.00 KiB @  91.31 KiB/s (took 5s)                                                         
         Programming ✔ 100% [####################] 432.00 KiB @  13.41 KiB/s (took 32s)                                                           
            Finished in 37.07s

Configurations
==============

The board identifier for `tools/configure.sh` is `n32h762iil7`. Currently, only
one configuration is provided:

nsh
---

This configuration provides the NuttShell (NSH) over the USART1 console at
115200 baud. 

  .. code:: console

     $ ./tools/configure.sh n32h762iil7:nsh
     $ make

.. note::
   Additional configurations (e.g., ``usb``, ``sdmmc``) may be added in the
   future as more peripherals are ported.

License Exceptions
==================

The N32H7 port is entirely original work and is licensed under the Apache 2.0
license, with no third-party proprietary code included.
