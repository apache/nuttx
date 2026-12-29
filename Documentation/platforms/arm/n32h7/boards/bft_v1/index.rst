==============================
BFT V1 Flight Controller
==============================

.. tags:: arch:arm, arch:armv7e-m, chip:n32h7, part:n32h760, vendor:nations

The BFT V1 is a flight controller designed by JingYue Liao.  Its MCU is the
N32H760VIB7 from Nations Technologies, an ARM Cortex-M7 that runs at 600 MHz
with 2 MB of flash and 1.5 MB of SRAM in a BGA100 package.  The board adds a
4 MB QSPI flash in which the application runs through the XIP window of the
chip.

Features
========

The current NuttX BSP supports the following features:

- MCU: N32H760VIB7 (ARM Cortex-M7 @ 600 MHz)
- TCM partition of 256 KiB ITCM and 768 KiB DTCM, selected with
  ``CONFIG_N32H7_ITCM_256K``
- GPIO, EXTI, RCC, five UARTs
- TIM: timer, PWM, oneshot, tickless, input capture
- DMA, with a receive list on the UARTs
- I2C1 and I2C2, SPI1 to SPI3, ADC1 and ADC3
- USBHS device: CDC/ACM and a composite device
- SDMMC (SD card in 4-bit mode)
- Sensors through the uORB sensor nodes: SC7U22 and QMI8658B IMUs on SPI,
  SPA06-003 barometer and QMC6309 magnetometer on I2C, the temperature
  sensor of the chip through ADC3
- MS85010 RTC on I2C1, driven by the PCF8563 driver
- CORDIC hardware accelerator, FLASH (MTD driver), UID
- The partition of the program memory in the internal flash as a
  littlefs file system on ``/flash``

**Not yet ported:** DAC, ETH, CAN/FDCAN, WDT, and the RTC calendar of the
chip itself.

Buttons and LEDs
================

The board has an RGB LED, a single orange LED and a single blue LED.  The
pins drive the cathodes, so an LED is on while its pin is low.

- **LEDs**:

  - Red, green and blue part of the RGB LED on PE10, PE15 and PE12
  - Orange LED on PE8
  - Blue LED on PD5

- **Buttons**: one button on PA8; the pin is low while the button is pressed.

Pin Mapping
===========

The following table lists the default pin assignments of the BFT V1.  For a
complete list, refer to ``boards/arm/n32h7/bft_v1/include/board.h``.

===== ======== ============================================================
Pin   Signal   Function
===== ======== ============================================================
PA9   USART1   Console, 921600 baud by default
PA10  USART1
PA2   USART2   Telemetry port 1
PA3   USART2
PD8   USART3   Telemetry port 2
PD9   USART3
PB9   UART9    Receiver port; RC_INV on PC4 selects whether the
               signal on PB8 is inverted by the XOR gate in front of it
PB8   UART9
PA15  UART11   GPS port
PB3   UART11
PA11  USBHS    Data minus of the USB device
PA12  USBHS    Data plus of the USB device
PC8   SDMMC1   Data 0 to data 3 of the SD card, PC9, PC10 and PC11
PC12  SDMMC1   Clock of the SD card
PD2   SDMMC1   Command of the SD card
PC13  SDIO_NCD Card detect of the SD card
PA5   SPI1     QMI8658B: clock, MISO on PB4, MOSI on PB5, chip select
               on PA4, data ready on PC5
PB13  SPI2     SC7U22: clock, MISO on PC2, MOSI on PC3, chip select
               on PB12, data ready on PE4
PD7   SPI3     Transmit only, through a level shifter: MOSI on PD6,
               chip select on PD4
PB6   I2C1     RTC MS85010: SCL, SDA on PB7
PB10  I2C2     SPA06-003 barometer (SDO/INT on PE2) and QMC6309
               magnetometer: SCL, SDA on PB11
PC0   ADC_V    Channel 10 of ADC1 and ADC3, supply voltage
PC1   ADC_A    Channel 11 of ADC1 and ADC3, current
===== ======== ============================================================

PWM outputs: ATIM1 channels 1 to 4 on PE9, PE11, PE13 and PE14, GTIMB1
channels 1 to 4 on PE5, PE6, PE0 and PE1, and GTIMB2 channel 3 on PD3 for a
buzzer.  GTIMA7 channel 1 captures the input of PB15.

Booting
=======

The image is linked to the window of the external flash at 0x17000000.  A
bootloader in the internal flash of the chip has to configure the external
flash interface, open the window and start the image; the BSP does not
contain that bootloader.  At start-up the vectors and the sections that the
linker script lists are copied to ITCM, the rest of the code runs from the
window where it is.

Program memory
==============

The partition of the program memory is the 1 MiB of the internal flash from
0x150E0000 on; the bootloader has the flash below it.  The nsh configuration
mounts the partition as a littlefs file system on ``/flash`` and formats it
when it holds none.  PX4 keeps its parameters in the partition when it runs on
the board instead of NuttX; its names are up to 40 bytes long, so the file
system allows names of that length and mounts the volume of PX4 as it is.

Building NuttX
==============

The board is built like any other Cortex-M board with the ARM GCC toolchain.
For details, see the :doc:`/quickstart/install` guide.

.. code:: console

   $ cd nuttx
   $ ./tools/configure.sh bft_v1:nsh
   $ make -j$(nproc)

The CMake build works as well:

.. code:: console

   $ cd nuttx
   $ cmake -B build -DBOARD_CONFIG=bft_v1:nsh -G Ninja
   $ ninja -C build

Flashing and Debugging
======================

The image has to be written to the external flash with the method the
bootloader of the board provides; ``nuttx.bin`` is not made for the internal
flash.  SWD is available for debugging.

Configurations
==============

nsh
---

This configuration provides the NuttShell (NSH) over the USART1 console at
921600 baud.  It enables every driver of the board: the sensors as uORB
nodes, the I2C, SPI and ADC drivers as ``/dev/i2c0`` onwards, ``/dev/spi0``
onwards and ``/dev/adc0`` onwards, the PWM, oneshot, timer and capture
drivers, the SD card and the USB device.  A selection of example
applications is included, among them ``coremark`` (about 2300
iterations per second on the board with GCC 15.3) and ``usbserial``.

.. code:: console

   $ ./tools/configure.sh bft_v1:nsh
   $ make

License Exceptions
==================

The N32H7 port is entirely original work and is licensed under the Apache 2.0
license, with no third-party proprietary code included.
