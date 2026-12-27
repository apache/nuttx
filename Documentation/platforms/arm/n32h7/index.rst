=============
Nations N32H7
=============

Supported MCUs
==============

The following N32H7 series MCUs are supported in NuttX:

============  ======= ================
MCU           Support Note
============  ======= ================
N32H760VI     Yes     Cortex-M7 @ 600MHz, 1.5MB SRAM, 2MB Flash
N32H762IIL7   Yes     Cortex-M7 @ 600MHz, 1.5MB SRAM, 2MB Flash
N32H765ZIL7   Yes     Cortex-M7 @ 600MHz, 1.5MB SRAM, 2MB Flash
N32H78x       No      (No plan yet)
============  ======= ================

Peripheral Support
==================

The following list indicates peripherals supported in NuttX for N32H7 family:

==========  =======  ================================================
Peripheral  Support  Notes
==========  =======  ================================================
GPIO        Yes
EXTI        Yes
RCC         Yes      Core power source selected in Kconfig
UART        Yes      DMA receive list on every USART and UART
TIM         Yes
PWM         Yes      Only the channels a board lists
ONESHOT     Yes
TICKLESS    Yes
DMA         Yes
USBHS       Yes      Device and Host modes
SDMMC       Yes      ADMA2 and high speed mode
CORDIC      Yes
FLASH       Yes      MTD driver
UID         Yes
ADC         Yes      ADC1 to ADC3, software or timer trigger
SPI         Yes      SPI1 to SPI7, master mode
I2C         Yes      I2C1 to I2C8
BKPREG      Yes      32 backup registers of the RTC
BBSRAM      Yes      4 KiB as files that survive a reset
WDT         No       Not yet ported
RTC         No       Calendar not yet ported
DAC         No       Not yet ported
CAN/FDCAN   No       Not yet ported
ETH         No       Not yet ported
==========  =======  ================================================

.. note::
   The SIP Flash on N32H76x has a limitation that prevents effective cache usage.
   Therefore, code running from Flash may have lower performance than expected.
   It is recommended to place critical code in ITCM for better performance.

TCM partition
=============

The 1 MiB of TCM is shared between ITCM and DTCM in 128 KiB banks.  The
``N32H7 TCM partition`` choice selects the split; the default is 896 KiB of
ITCM and 128 KiB of DTCM.  The linker scripts of the boards take the two
sizes from the ``__n32_itcm_size`` and ``__n32_dtcm_size`` symbols that the
start-up code defines, so that an image follows the choice.  The separate AXI
and AHB SRAM do not change with it.

The partition is applied with a reset: the start-up code requests the reset
itself when the chip comes up with another partition.  The code that requests
the reset runs before ITCM is filled, so it has to stay in flash.  Rebuild the
whole image after the choice changes, and make sure that everything placed in
ITCM fits the selected size.

Supported Boards
================

.. toctree::
   :glob:
   :maxdepth: 1

   boards/*/*
