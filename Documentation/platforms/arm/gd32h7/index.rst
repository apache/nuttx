=================
GigaDevice GD32H7
=================

The GD32H7 is a family of Arm Cortex-M7 MCUs from GigaDevice. It has two
lines that share the memory map, the interrupt numbers and most
peripherals:

- **GD32H73x/75x** (GD32H737, GD32H757, GD32H759, GD32H75E): up to 600 MHz,
  up to 3840 KB of flash, 512 KB of AXI SRAM plus 512 KB of RAM shared by
  the ITCM, the DTCM and the AXI SRAM, LDO or SMPS core supply.
- **GD32H77x/78x** (GD32H779, GD32H77D, GD32H77E, GD32H789, GD32H78D,
  GD32H78E): up to 600 MHz (H77x) or more (H78x), up to 9728 KB of flash,
  new peripherals (MIPI DSI, EtherCAT slave, PKCAU, FFT), no LDO.

Common to both lines:

- Arm Cortex-M7 with double-precision FPU, 32 KB I-cache and D-cache, MPU
- ITCM and DTCM, 32 KB of SRAM0/SRAM1, 4 KB of backup SRAM
- 11 GPIO ports (A to H, J, K), up to 16 alternate functions (19 on the
  GD32H77x/78x)

Supported chips
===============

All the part numbers of both lines can be selected in Kconfig. The
GD32H73x/75x line is the one this port runs on; the GD32H77x/78x line has
its interrupt numbers, memory map and register headers, but no clock
configuration yet (the build stops with an ``#error``).

============ ======================== =====================================
Line         Parts                    State
============ ======================== =====================================
GD32H73x/75x H737, H757, H759, H75E   Clock, interrupts, console, GPIO
GD32H77x/78x H779, H77D, H77E, H789,  Headers only (no clock configuration)
             H78D, H78E
============ ======================== =====================================

Clocks
======

``gd32h7_clockconfig()`` runs PLL0 from the HXTAL with the values of the
board ``board.h`` file (``BOARD_PLL0_PSC/N/P/Q/R``, AHB and APB
prescalers). The limits of the user manual and of the datasheet are checked
at build time: PLL0 input 2-16 MHz, VCO 192-836 MHz, CK_SYS 600 MHz, AHB
300 MHz, APB2 300 MHz, APB1/3/4 150 MHz. Above 350 MHz the ITCM and DTCM wait
state is enabled (``SYSCFG_SRAMCFG1``).

Core supply
===========

The supply of the VCORE domain (LDO, SMPS or external supply in bypass
mode) is chosen in Kconfig (``CONFIG_GD32H7_PMU_*``) and must match the
board. It is written at the very start of ``__start()``, before the clock is
raised, as asked by the GigaDevice AN225 application note.

Memory and MPU
==============

The heap is the AXI SRAM after ``.bss``. On the GD32H73x/75x its size
depends on the split of the shared RAM set by the option bytes; the heap
uses the split read in ``FMC_OBSTAT1`` at boot and warns when it differs
from the Kconfig choice. SRAM0/1 (``CONFIG_GD32H7_SRAM01_HEAP``) and the DTCM
(``CONFIG_GD32H7_DTCM_HEAP``) can be added as more heap regions. Only the CPU
and the MDMA reach the DTCM: do not put DMA buffers there.

The MPU is always enabled. Its lowest region covers 0x60000000-0xDFFFFFFF
(EXMC, OSPI windows, SDRAM) without access, so that the Cortex-M7 does not
read that space speculatively; SRAM0/1 is mapped as non-cacheable memory.
The MPU is set up before the caches are enabled.

Peripheral support
==================

========== ======= ==========================================================
Peripheral Support Notes
========== ======= ==========================================================
GPIO       Yes     Including EXTI interrupts (lines 0-15)
USART      Yes     USART0/1/2/5, UART3/4/6/7; FIFO, RS485 DE, termios, DMA
DMA        Yes     DMA0/1 with the DMAMUX; the MDMA is not supported
USBHS      Partial USBHS0 host and device, embedded PHY, no high speed/DMA
FWDGT      Yes     Free watchdog, clocked by the IRC32K
WWDGT      Yes     Window watchdog on PCLK3: 13 ms at most with 150 MHz
RTC        Yes     Calendar on the LXTAL or the IRC32K, with sub-seconds
TRNG       Yes     /dev/random, LFSR mode, clocked by the IRC48M
CRC        Yes     CRC-32/MPEG-2 (reset polynomial and initial value)
CAU        Yes     AES-128/192/256 ECB, CBC, CTR by polling; /dev/crypto
HAU        Yes     MD5, SHA-1, SHA-224, SHA-256 and HMAC; /dev/crypto
TIMER/PWM  Partial PWM on CH0..CH3 of TIMER0/1/2/3/4/7; no MCHx, DMA, capture
QENCODER   Partial TIMER0/1/2/3/4/7 quadrature, x4; no index; TIMER2 tested
OSPI       Partial OSPI0 quad and octal (STR), polled, memory-mapped read
EXMC       Partial SDRAM on device 0
TLI        Partial One RGB565 layer, page flip at the vertical blanking
ENET       No
ADC        Partial ADC0-2, TIMER5/6 trigger by TRIGSEL, DMA; ADC0 tested
DAC        Yes     DAC0 OUT0/OUT1, TIMER5/6 trigger by TRIGSEL, DMA
I2C        Partial I2C0-3 master with DMA; I2C0 and I2C3 tested
SPI        Partial SPI0-5 master, DMA above a threshold; SPI3 tested
I2S        Partial I2S0/1/2/5 master TX, Philips, stereo, DMA; I2S5 tested
SDIO       Yes     SDIO0/1, 4-bit, internal DMA with a bounce buffer
CAN        Partial CAN0-2 SocketCAN, classic and FD; no DMA; CAN0/1 tested
========== ======= ==========================================================

Watchdogs
---------

``CONFIG_GD32H7_FWDGT`` and ``CONFIG_GD32H7_WWDGT`` register the free and the
window watchdog as ``/dev/watchdogN`` with the board's numbering. The window
watchdog counts PCLK3 / 4096 / 8: with the 150 MHz PCLK3 of the reference
clock tree its longest timeout is 13 ms, so it must be fed from a task that
runs at least that often. The cause of the last reset is in ``RCU_RSTSCK``
(bit 29 for the free watchdog, bit 30 for the window watchdog).

RTC
---

With ``CONFIG_RTC`` the RTC keeps the date and time while the backup domain
is powered. ``CONFIG_GD32H7_RTC_LXTAL`` (the default) runs it from the
32.768 kHz crystal, ``CONFIG_GD32H7_RTC_IRC32K`` from the internal RC
oscillator. Changing the source resets the backup domain, and with it the
calendar.

TRNG
----

``CONFIG_GD32H7_RNG`` registers ``/dev/random``. The driver switches CK48M to
the internal 48 MHz RC oscillator, which the TRNG needs.

CAU and HAU
-----------

``CONFIG_GD32H7_CAU`` provides ``aes_cypher()`` (ECB, CBC and CTR with 128,
192 and 256-bit keys) and, with ``CONFIG_CRYPTO_CRYPTODEV_HARDWARE``, the
AES-CBC and AES-CTR algorithms of ``/dev/crypto``. ``CONFIG_GD32H7_HAU`` adds
MD5, SHA-1, SHA-224, SHA-256 and their HMAC to ``/dev/crypto``. Both units
are used by polling; the HAU interrupt, shared with the TRNG, is not used.
The HAU hashes one message at a time: a request on another session while a
message is in progress fails with ``EBUSY``. The GD32H75E has neither unit.

USBHS0
------

USBHS0 uses the embedded high-speed PHY, but only at full speed (and low
speed as a host), with the FIFOs read and written by the CPU. Before the
PLLUSBHS0 locks, the core clock has to be enabled (``RCU_AHB1EN``), the
embedded PHY selected (``GUSBCFG``) and powered (``GCCFG.PWRON``): the
driver does it in this order. Tested on hardware as a host with a flash
drive (mass storage) and as a device with CDC/ACM and CDC/NCM.

Supported boards
================

.. toctree::
   :glob:
   :maxdepth: 1

   boards/*/*
