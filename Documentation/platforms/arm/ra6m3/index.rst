=============
Renesas RA6M3
=============

The RA6M3 is a Renesas RA family MCU built around an Arm Cortex-M4 core
running at up to 120 MHz.  It has up to 2 MiB of code flash with a flash
cache (FCACHE), 640 KiB of SRAM (128 KiB SRAM0 and 512 KiB SRAM1), 64 KiB
of data flash, and CAN, Ethernet and USB high-speed peripherals.

Supported MCUs
==============

The following list includes MCUs from the RA6M3 series and indicates
whether they are supported in NuttX.

==============  ======= =============================
MCU             Support Note
==============  ======= =============================
R7FA6M3AH3CFC   Yes     Tested on the rtt_hmi board
==============  ======= =============================

Peripheral Support
==================

The following list indicates peripherals supported in NuttX:

==========  =======  =====================================
Peripheral  Support  Notes
==========  =======  =====================================
FLASH       No
CLOCK       Yes      MOCO, MOSC, PLL
ICU         Yes
KINT        No
ELC         No
DTC         No
DMAC        No
GPT         No
RTC         No
WDT         No
IWDT        No
SCI         Yes      UART (SCI9)
IIC         No
SPI         No
QSPI        No
SDHI        No
CAN         No
USBFS       No
USBHS       No
ETHER       No
GPIO        Yes
==========  =======  =====================================

CLOCK
-----

The board's ``include/board.h`` defines the clock source selection and the
dividers (``RA_CKSEL``, the ``RA_*_DIV`` macros and the resulting
``RA_*_FREQUENCY`` macros).  ``arch/arm/src/ra6m3/ra_clockconfig.c`` applies
the ROM (``FCACHE.FLWT``) and SRAM (``SRAMWTSC``) wait states for the final
ICLK, starts the main oscillator and the PLL, writes the dividers, switches
the system clock source, and then invalidates and enables the flash cache,
following the FSP reference start-up sequence.

SCI
---

The SCI9 is a simplified UART-only channel.  It is enabled with
``CONFIG_RA_SCI9_UART`` and used as the serial console with
``CONFIG_SCI9_SERIAL_CONSOLE``; its baud rate generator runs from PCLKA.
The console RX/TX pins are selected in the board's ``include/board.h``.

GPIO
----

Pins can be configured/operated using ``ra_gpio_*`` functions.
