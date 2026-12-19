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

All the part numbers of both lines can be selected in Kconfig. The port was
tested on the GD32H759 and on the GD32H779; the other parts are only built.

============ ======================== =====================================
Line         Parts                    State
============ ======================== =====================================
GD32H73x/75x H737, H757, H759, H75E   Tested on the H759
GD32H77x/78x H779, H77D, H77E, H789,  Tested on the H779, see the table of
             H78D, H78E               peripherals
============ ======================== =====================================

Clocks
======

``gd32h7_clockconfig()`` runs PLL0 from the HXTAL with the values of the
board ``board.h`` file (``BOARD_PLL0_PSC/N/P/Q/R``, AHB and APB
prescalers). The limits of the user manual and of the datasheet are checked
at build time: PLL0 input 2-16 MHz, VCO 192-836 MHz, CK_SYS 600 MHz, AHB
300 MHz, APB2 300 MHz, APB1/3/4 150 MHz. Above 350 MHz the ITCM and DTCM wait
state is enabled (``SYSCFG_SRAMCFG1``).

On the GD32H77x/78x the VCO range is 100-850 MHz and there is no TCM wait
state. The wait states of the CNVM (``NVMC_PERFCTL``) are written for the AHB
clock before the switch to PLL0.

The GD32H789 runs faster: CK_SYS 700 MHz, AHB and APB2 350 MHz, APB1/3/4
175 MHz. Its high-performance mode (``CONFIG_GD32H7_HIGH_PERFORMANCE``)
raises the limits to 750, 375 and 187.5 MHz; it needs the bypass mode with
VCORE at 0.97 V and a chip temperature of at most 85 degrees C. The board
still sets the clocks: raising CK_SYS also raises every clock derived from
the AHB and from PLL0.

The USART, I2C, SPI, OSPI, CAN, ADC, timer and ENET (management clock)
drivers compute their dividers from the frequencies of ``board.h``,
and the ADC driver stops the build when its clock is too fast. Three values
of ``board.h`` depend on the board instead:

- the SDIO dividers: the SDIO driver stops the build when one of them gives
  a card clock above 400 kHz, 20 MHz (MMC), 25 MHz (SD) or 50 MHz (SD high
  speed). The ``gd32h779i-eval`` derives them from ``BOARD_SDIO_FREQUENCY``;
- the SDRAM clock (``BOARD_SDRAM_FREQUENCY``), which must fit the memory;
- the CKOUT0 divider when CKOUT0 clocks the Ethernet PHYs at 50 MHz.

With only the chip and PLL0 changed to a GD32H789 at 700 MHz, or at 750 MHz
in the high-performance mode, the configurations of the ``gd32h779i-eval``
build, except the four that use the SDRAM (``fb``, ``lvgl``, ``lvglcam`` and
``sdram``): the SDRAM clock of that board would exceed the 166 MHz of its
memory, and its ``board.h`` stops the build.

Core supply
===========

The supply of the VCORE domain (LDO, SMPS or external supply in bypass
mode) is chosen in Kconfig (``CONFIG_GD32H7_PMU_*``) and must match the
board. It is written at the very start of ``__start()``, before the clock is
raised, as asked by the GigaDevice AN225 application note. The GD32H77x/78x
in 100 and 144-pin packages have no SMPS pins and only support the bypass
mode.

On the GD32H77x/78x, once the clock is set, the VCORE undervoltage detector
is enabled at 0.8 V together with the core power-down reset, as the
firmware library does (``CONFIG_GD32H7_VCORE_UVD``, on by default). A reset
caused by a low VCORE is flagged in ``PMU_CS`` (UVDF).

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

The table covers both lines. On the GD32H779 the GPIO, USART0, DMA,
watchdogs, RTC, TRNG, CRC, CAU, HAU, SDRAM, ADC0-2 (internal channels), ADC2
(external channels), DAC0, I2C2, OSPI0, SDIO0, TLI, DCI, TIMER0 (PWM), USBHS0
(device), USBHS1 (device and host), ENET0, ENET1, SPI5, I2S1, SAI1, HPDF,
CAN0-2 and the internal flash (progmem) were tested; the other drivers are
only built for that line.

========== ======= ==========================================================
Peripheral Support Notes
========== ======= ==========================================================
GPIO       Yes     Including EXTI interrupts (lines 0-15)
USART      Yes     USART0/1/2/5, UART3/4/6/7; FIFO, RS485 DE, termios, DMA
DMA        Yes     DMA0/1 with the DMAMUX; the MDMA is not supported
PROGMEM    Partial CNVM or ECNVM of the GD32H77x/78x; not on the H73x/75x
USBHS      Partial Host and device, embedded PHYs, no high speed/DMA
FWDGT      Yes     Free watchdog, clocked by the IRC32K
WWDGT      Yes     Window watchdog on PCLK3: 13 ms at most with 150 MHz
RTC        Yes     Calendar on the LXTAL or the IRC32K, two alarms
TRNG       Yes     /dev/random, LFSR mode, clocked by the IRC48M
CRC        Yes     CRC-32/MPEG-2 (reset polynomial and initial value)
CAU        Yes     AES-128/192/256 ECB, CBC, CTR by polling; /dev/crypto
HAU        Yes     MD5, SHA-1, SHA-224, SHA-256 and HMAC; /dev/crypto
TIMER/PWM  Partial PWM on CH0..CH3 of TIMER0/1/2/3/4/7; no MCHx, DMA, capture
QENCODER   Partial TIMER0/1/2/3/4/7 quadrature, x4; no index; TIMER2 tested
OSPI       Partial OSPI0 quad and octal (STR), polled, memory-mapped read
EXMC       Partial SDRAM on device 0
TLI        Partial One RGB565 layer in the SDRAM or the AXI SRAM, page flip
DCI        Partial 8-bit bus, hardware sync, 2 bytes/pixel or JPEG; V4L2
ENET       Partial ENET0/1, RMII, no PTP; pins in the GD32H77x/78x pin map
ADC        Partial ADC0-2, TIMER5/6 trigger by TRIGSEL, DMA; ADC0/2 tested
DAC        Yes     DAC0 OUT0/OUT1, TIMER5/6 trigger by TRIGSEL, DMA
I2C        Partial I2C0-3 master with DMA; I2C0, I2C2 and I2C3 tested
SPI        Partial SPI0-5 master, DMA above a threshold; SPI3/5 tested
I2S        Partial I2S0/1/2/5 master TX, Philips or MSB, stereo, MCK, DMA
SAI        Partial SAI0-2, one block, master TX, I2S or MSB, mono/stereo, DMA
HPDF       Partial One or two PDM microphones on one pin pair, Sinc4, DMA
SDIO       Yes     SDIO0/1, 4-bit, internal DMA with a bounce buffer
CAN        Partial CAN0-2 SocketCAN, classic and FD; no DMA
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
calendar. ``CONFIG_RTC_ALARM`` adds the two alarms, and the board can register
the RTC as ``/dev/rtc0``.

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

Internal flash
--------------

On the GD32H77x/78x, ``CONFIG_GD32H7_PROGMEM`` gives a region of the internal
flash to the ``up_progmem`` interface, and ``CONFIG_MTD_PROGMEM`` makes it an
MTD device. ``CONFIG_GD32H7_PROGMEM_SIZE`` sets the size of the region, 512 KB
by default. The region is either at the end of the code flash (CNVM, the
default) or at the start of the extended flash (ECNVM):

============ ================================ ================================
             ``CONFIG_GD32H7_PROGMEM_CNVM``   ``CONFIG_GD32H7_PROGMEM_ECNVM``
============ ================================ ================================
Parts        All                              P and W (with an ECNVM)
Address      End of the CNVM                  0x08200000
Largest size CNVM minus the firmware          1 MB (P) or 3 MB (W)
Erase block  64 KB                            4 KB
Write unit   32 bytes                         8 bytes
Erased state 0x00                             0xff
CPU          Stops during erase and write     Keeps running from the CNVM
============ ================================ ================================

The CPU runs from the CNVM: while a CNVM sector is erased or a word is
written, it stops, and so do the interrupts. The ECNVM region is the first
data area of the ECNVM, outside of the banks that can hold the copy of the
CNVM described below. Writes must be aligned to the write unit. The driver
refuses to erase or write the firmware.

The data integrity enhancement, enabled in the option bytes from the factory,
keeps a copy of the first sectors of the CNVM in the ECNVM and writes it back
over the CNVM at power-on. The driver erases the copy of a sector as well, or
a power-on would bring the old data back. The address of the copy is known
only for the parts with 9728 KB of flash (``CONFIG_GD32H7_FLASH_CONFIG_W``);
on the other parts a sector covered by the copy is not erased. The driver
does not change the option bytes.

USBHS0 and USBHS1
-----------------

Each controller works as a USB device or as a USB host, at full speed (and low
speed as a host), with the FIFOs read and written by the CPU.
``CONFIG_GD32H7_USBHS0`` and ``CONFIG_GD32H7_USBHS1`` enable them. With both,
the "USB device controller" and "USB host controller" choices assign the
roles: one of them can be the device and the other one the host at the same
time. There is one device driver and one host driver, so the two controllers
cannot have the same role.

USBHS0 uses the embedded high-speed PHY, but only at full speed. Before the
PLLUSBHS0 locks, the core clock has to be enabled (``RCU_AHB1EN``), the
embedded PHY selected (``GUSBCFG``) and powered (``GCCFG.PWRON``): the
driver does it in this order. Tested on hardware as a host with a flash
drive (mass storage) and as a device with CDC/ACM, CDC/NCM and RNDIS.

USBHS1 is supported on the GD32H77x/78x only, with its embedded full-speed PHY
on PB14 (DM) and PB15 (DP). It has no PLL of its own on this line: the board
provides its 48 MHz clock with PLL1Q (``BOARD_PLL1_*`` and
``BOARD_USBHS1_PSC``). Tested on hardware as a device with CDC/ACM and as a
host with a flash drive.

ENET0 and ENET1
---------------

``CONFIG_GD32H7_ENET0`` and ``CONFIG_GD32H7_ENET1`` register the MACs as
``eth0`` and ``eth1``, in that order, each one with an RMII PHY. ENET1 exists
on the BGA parts of the GD32H73x/75x and on the GD32H77x/78x. The board
selects the pins with ``GPIO_ENETn_*`` in ``board.h`` and the PHY address
with ``CONFIG_GD32H7_ENETn_PHYADDR``. The PHY status register
(``CONFIG_GD32H7_PHYSR*``) is the same for both ports.

The MAC address is derived from the unique ID of the MCU and the number of
the port, so each port has its own address and it does not change between
boots. The MDC clock divider follows ``BOARD_HCLK_FREQUENCY``.

The MAC needs the 50 MHz reference clock of the PHY to leave its reset: with
no clock the initialization fails with ``ETIMEDOUT``. The clock can come from
an oscillator next to the PHY, or from CKOUT0 on PA8 with
``CONFIG_GD32H7_ENET_CKOUT0`` (PLL0P divided by ``BOARD_CKOUT0_DIV``).

I2S
---

``CONFIG_GD32H7_I2S0``, ``CONFIG_GD32H7_I2S1``, ``CONFIG_GD32H7_I2S2`` and
``CONFIG_GD32H7_I2S5`` use SPI0, SPI1, SPI2 and SPI5 in their I2S mode, as a
master transmitter of two channels, for ``audio_i2s``, ``i2schar`` or a DAC
driver such as ``cs4344``. Each audio buffer is one DMA transfer. The first
buffer sent starts the I2S, so the clients that never send
``AUDIOIOC_START`` also work.

The board selects the pins with ``GPIO_I2Sn_CK``, ``GPIO_I2Sn_WS`` and
``GPIO_I2Sn_SD``, and the kernel clock with ``BOARD_SPIn_CLKSEL`` and
``BOARD_SPIn_FREQUENCY``. If it also defines ``GPIO_I2Sn_MCK``, the master
clock output runs at 256 times the sample rate. The data are sent in the
Philips standard, or in the MSB-justified standard with
``CONFIG_GD32H7_I2Sn_MSB``. Tested on hardware on I2S5 of the GD32H759 and on
I2S1 of the GD32H779, with MCK and the MSB-justified standard.

The kernel clock is divided by an integer, so a sample rate is exact only if
the kernel clock is a multiple of 256 times that rate (with MCK), or of 32 or
64 times that rate (without MCK, channels of 16 or 32 bits). A PLL set for
audio keeps the error low: on the GD32H779I-EVAL, PLL2P at 135.23 MHz gives
48 kHz within 0.05 % and 44.1 kHz within 0.2 %.

SAI
---

``CONFIG_GD32H7_SAI0``, ``CONFIG_GD32H7_SAI1`` and ``CONFIG_GD32H7_SAI2`` use
one audio block of the SAI as a master transmitter, with the same interface
and the same queueing as the I2S driver. The frame has two slots as wide as
the samples, 16 or 32 bits; a mono buffer is sent in both slots. The data are
sent in the Philips standard, or in the MSB-justified standard with
``CONFIG_GD32H7_SAIn_MSB``.

The board selects the block with ``BOARD_SAIn_BLOCK`` (0 or 1, default 0), the
pins with ``GPIO_SAIn_SCK``, ``GPIO_SAIn_FS`` and ``GPIO_SAIn_SD``, and the
kernel clock with ``BOARD_SAIn_CLKSEL`` and ``BOARD_SAIn_FREQUENCY`` (default
CK_PLL0Q). If it also defines ``GPIO_SAIn_MCLK``, the master clock output runs
at 256 times the sample rate. The kernel clock is divided by 256 times an
integer from 1 to 63, or by 512 times when the rate is too low for that. SAI0
shares its kernel clock with the clock output of the HPDF. Tested on hardware
on SAI1 of the GD32H779, with MCLK and the MSB-justified standard, from 16 kHz
to 48 kHz.

HPDF
----

``CONFIG_GD32H7_HPDF`` records one or two PDM microphones that share a clock
and a data line, for ``audio_i2s`` as a receiver: ``nxrecorder`` then records
them. The board defines ``GPIO_HPDF_CKOUT`` and ``GPIO_HPDF_DATAIN``, the pins
of the channel ``CONFIG_GD32H7_HPDF_CHANNEL``. That channel reads the left
microphone on the rising edge of the clock, and the channel below it reads the
right one on the falling edge from the same pins. Filter 0 and filter 1 convert
them together, and two DMA channels move the samples.

CKOUT comes from CK_SAI0 if the board defines ``BOARD_SAI0_CLKSEL`` and
``BOARD_SAI0_FREQUENCY``, otherwise from CK_APB2. For each sample rate the
driver picks the CKOUT divider and the oversampling of the Sinc4 filters, from
32 to 215, to keep CKOUT between ``CONFIG_GD32H7_HPDF_CKOUT_MIN`` and
``CONFIG_GD32H7_HPDF_CKOUT_MAX``. The samples are 24 bits, scaled by
``CONFIG_GD32H7_HPDF_GAIN``, and given as 16 or 32 bits. The first 20 ms are
dropped while the microphones wake up, and ``CONFIG_GD32H7_HPDF_DCBLOCK``
removes their DC offset. Tested on hardware on the GD32H779 with two
MP34DT06J microphones, from 8 kHz to 48 kHz.

Supported boards
================

.. toctree::
   :glob:
   :maxdepth: 1

   boards/*/*
