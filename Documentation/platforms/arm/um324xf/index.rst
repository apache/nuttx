=================
Unicmicro UM324xF
=================

.. tags:: arch:arm, chip:um324xf, part:um3241f, vendor:unicmicro

The Unicmicro UM324xF family (``UM3241F`` / ``UM3242F``) is a 336 MHz ARM
Cortex-M4F microcontroller series featuring single-precision FPU, MPU,
512 KB zero-wait-state internal eFlash (with ICACHE/DCACHE), 192 KB internal
SRAM (160 KB contiguous general SRAM0+SRAM1 + 32 KB streaming DMA SRAM2), and
2 MB in-package (SiP) QSPI PSRAM (APS1604M).

Clock Tree
==========

* **SYSCLK / HCLK**: up to 336 MHz via ``PLL0`` from external 4..32 MHz
  crystal (``XTH``) with automatic fallback to internal 48 MHz ``RCH``
* **APB0 (PCLK0)**: 168 MHz (timer clock ``2x = 336 MHz``)
* **APB1 / APB2 (PCLK1 / PCLK2)**: 336 MHz
* **APB3 (PCLK3)**: 84 MHz (CAN0 / CAN1)
* **USB FS**: ``PLL0 / 7 = 48 MHz``

Memory Architecture
===================

* ``0x0000_0000 .. 0x0007_FFFF`` (512 KB): Internal eFlash (64 x 8 KB pages,
  aliased at ``0x0800_0000 .. 0x0807_FFFF``)
* ``0x0008_0000 .. 0x001F_FFFF`` (1.5 MB): QSPI PSRAM Code Alias via 2 KB
  ``QSPICACHE``
* ``0x2000_0000 .. 0x2002_7FFF`` (160 KB): Contiguous zero-wait-state
  ``SRAM0 + SRAM1`` hosting ``.data``, ``.bss``, stacks, and the primary NuttX
  heap (``g_mmheap``)
* ``0x2002_8000 .. 0x2002_FFFF`` (32 KB): ``SRAM2`` streaming DMA window
  (``.sram2``)
* ``0x3800_0000 .. 0x381F_FFFF`` (2 MB): Memory-mapped SiP QSPI PSRAM

Peripheral Support
==================

The following table summarizes UM324xF peripherals supported in NuttX:

============== ======= =====================================================
Peripheral     Support Notes
============== ======= =====================================================
RCM / PLL0     Yes     336 MHz SYSCLK from external XTH with RCH fallback
GPIO / EXTI    Yes     Ports A..E and H with rising/falling/both-edge interrupts
UART0..UART5   Yes     Fractional baud divider, interrupt-driven termios
QSPI PSRAM     No      2 MB SiP APS1604M Quad mode (84 MHz) + QSPICACHE
MPU            No      ARMv7-M Memory Protection Unit
DMA0 / DMA1    No      Dual 8-channel Synopsys ``DW_ahb_dmac`` controllers
SPI0..SPI3     No      SPI master/slave controllers
I2C0..I2C2     No      I2C controllers
USB FS Device  No      MUSBMHDRC Full-Speed device
CAN0 / CAN1    No      PelCAN extended mode controllers
eFlash         No      Internal 512 KB eFlash progmem driver
IWDT           No      32 kHz independent watchdog
UID            No      128-bit factory unique ID at ``0x0400_8048``
============== ======= =====================================================

Supported Boards
================

.. toctree::
   :glob:
   :maxdepth: 1

   boards/*/*
