===================
GigaDevice GD32W51x
===================

The GD32W51x is a Wi-Fi 4 (802.11 b/g/n, 2.4 GHz) MCU built around an Arm
Cortex-M33 core with TrustZone. Its peripherals are the ones of the
GD32VW55x family (same register layout and the same non-secure memory map),
so most drivers are shared in design with ``arch/risc-v/src/gd32vw55x``.

- Arm Cortex-M33 (ARMv8-M Mainline), up to 180 MHz, single-precision FPU, DSP
- TrustZone: SAU and IDAU, secure and non-secure aliases of every peripheral
- 384/448 KB SRAM, 1/2 MB in-package (SIP) flash
- 2.4 GHz 802.11 b/g/n radio

Supported chips
===============

============== ========= ========= ========
Chip           Package   Flash     SRAM
============== ========= ========= ========
GD32W515PIQ6   QFN56     2048 KB   448 KB
GD32W515TIQ6   QFN36     2048 KB   448 KB
GD32W515TGQ6   QFN36     1024 KB   384 KB
============== ========= ========= ========

Clocks
======

``gd32w51x_clockconfig()`` runs the PLL from the HXTAL to a 180 MHz system
clock. The board gives the crystal frequency in ``BOARD_HXTAL_FREQUENCY``
(a whole number of MHz) and the PLL input divider is derived from it:

============ =========== =================================================
Clock        Frequency   Notes
============ =========== =================================================
SYSCLK, AHB  180 MHz     PLL: HXTAL / (HXTAL in MHz) x 360 / 2
APB2         90 MHz      USART2, SPI0, ADC, TIMER0/15/16
APB1         45 MHz      USART0/1, I2C, TIMER1..5, watchdogs
Timers       90/180 MHz  2 x APB (TIMERSEL = 0)
SDIOCLK      45 MHz      PLL VCO (360 MHz) / 8
============ =========== =================================================

The USBFS needs 48 MHz from the PLL VCO through an integer divider, which
the 360 MHz VCO cannot give. ``CONFIG_GD32W51X_SYSCLK_168MHZ`` selects a
336 MHz VCO instead: SYSCLK 168 MHz, APB2 84 MHz, APB1 42 MHz, USBFS 48 MHz
(VCO / 7) and SDIOCLK 42 MHz.

The core voltage is raised (``PMU_CTL0.LDOVS``) before switching to the PLL,
and the instruction cache in front of the flash is enabled at boot.

TrustZone
=========

The port supports both settings of the TZEN option bit, and reads it at boot
(``gd32w51x_tzen()``):

- **TZEN clear** (the GD32W515P-EVAL): the core runs in non-secure state, the
  security registers read as zero and ignore writes, and nothing below
  applies. The program memory driver uses the non-secure register set of
  the FMC.
- **TZEN set** (the GD-xD-W515-EVAL): clearing it requires a security
  protection level regression, which mass-erases the flash, so the port
  keeps TrustZone enabled and runs NuttX in **secure state** with the SAU
  disabled (everything is secure):

  - The image is linked at the non-secure alias of the flash (0x08000000). With
    TZEN set, the boot ROM starts it through the secure alias (0x0c000000).
  - The flash pages that hold the image must be marked secure in the
    ``FMC_SECMCFGx`` option bytes: the core in secure state cannot fetch code
    from a non-secure page. See the board documentation.
  - ``gd32w51x_tzinit()`` releases the GPIO pins (``GPIOx_SCFG``) at boot. The
    bus peripherals are non-secure out of reset, so every driver uses the
    non-secure aliases (0x4xxxxxxx), as on a part without TrustZone.
  - The program memory driver erases and programs the secure flash pages
    through the secure register set of the FMC.
  - The QSPI is a secure peripheral: its alternate functions only reach
    secure pins, so the QSPI driver marks its pins secure again.
  - A non-secure DMA channel reads the secure SRAM as zero: the DMA driver
    makes every channel it allocates secure (``DMA_CHxSCTL``).

Peripheral support
==================

========== ======= ==========================================================
Peripheral Support Notes
========== ======= ==========================================================
GPIO       Yes     Including EXTI interrupts
USART      Yes     USART0, USART1 and USART2 (UART1/UART2 in Kconfig)
I2C        Yes     I2C0 and I2C1, I2C0 kernel clock from IRC16M
SPI        Yes     SPI0 and SPI1, with DMA (I2S mode not supported)
ADC        Yes     12-bit, software trigger or continuous, optional DMA
TIMER      Yes     PWM (advanced TIMER0 and general-purpose TIMER1 tested);
                   input capture not tested on hardware yet
RTC        Yes     Clocked from the IRC32K
WDT        Yes     FWDGT and WWDGT
TRNG       Yes     /dev/random
CAU        Yes     AES-128/192/256 (ECB, CBC, CTR), polled, see below
HAU        Yes     MD5, SHA-1, SHA-224, SHA-256 and HMAC, polled, see below
PKCAU      No      Only used by the Wi-Fi (WPA3)
CRC        Yes
EFUSE      Yes     Programs the user data only, see below
FMC        Yes     Program memory (MTD), e.g. for LittleFS
DMA        Yes     DMA0 and DMA1 (SPI0 is served by DMA1)
QSPI       Yes     Indirect mode, polled; the pins are made secure
TSI        Yes     Software trigger, polled (board touch keys as buttons)
SDIO       Yes     4-bit, DMA1 channel 3; MMC/SD block driver
USBFS      Yes     Device (CDC/ACM, mass storage, CDC-NCM, RNDIS); host not
                   tested yet (OTG core of the STM32F4)
Wi-Fi      Yes     Experimental: station, access point, WPA2/WPA3 (40 MHz
                   crystal, Make only, see below)
========== ======= ==========================================================

ADC
===

By default the ADC interrupt reads every conversion. With
``CONFIG_GD32W51X_ADC_DMA`` DMA1 channel 4 moves the results to a circular
buffer, and the upper half receives them in blocks of
``CONFIG_GD32W51X_ADC_DMA_NSEQ`` channel sequences. ``ANIOC_TRIGGER`` converts
the sequence once.

``CONFIG_GD32W51X_ADC_CONTINUOUS`` makes the first ``ANIOC_TRIGGER`` start
conversions that go on until the device is closed. Each channel takes its
sample time plus 12.5 cycles of the ADC clock: with the defaults (11.25 MHz,
83.5 cycles, 479.5 for the internal channels), one external and two internal
channels give 31250 results per second. Set ``CONFIG_ADC_FIFOSIZE`` to more
than one block (``CONFIG_GD32W51X_ADC_DMA_NSEQ`` times the number of channels).
When the application reads too slowly the upper half drops the results that do
not fit.

After an overflow (a conversion that the DMA did not read in time) the driver
starts the DMA and the ADC again, so each result keeps its channel.

CAU and HAU
===========

``CONFIG_GD32W51X_CAU`` and ``CONFIG_GD32W51X_HAU``, with
``CONFIG_CRYPTO_CRYPTODEV_HARDWARE``, give these algorithms to
``/dev/crypto``:

- AES-CBC with keys of 128, 192 and 256 bits, and AES-CTR;
- MD5, SHA-1, SHA-224 and SHA-256, and their HMAC.

SHA-384, SHA-512, RIPEMD-160, AES-GCM, AES-XTS and AES-CMAC are not in the
driver; they need the software implementation
(``CONFIG_CRYPTO_CRYPTODEV_SOFTWARE_CRYPTO``). With ``CONFIG_CRYPTO_AES`` the CAU also
provides ``aes_cypher()`` to the kernel.

The state of a hash is read back from the HAU at the end of each request, so
several sessions can be open at the same time. The clock of each unit is only
on during a request.

The Wi-Fi uses the same two units (AES key wrap and HMAC of the WPA
handshake). When the drivers are enabled the Wi-Fi takes the lock of the
drivers instead of its own.

EFUSE
=====

``CONFIG_GD32W51X_EFUSE`` (with ``CONFIG_EFUSE``) registers the 256 bytes of
the efuse as an efuse character device. The bit offset of a field is that of
the efuse macro in the user manual (byte * 8 + bit):

========== ======= ==========================================
Bytes      Access  Parameter
========== ======= ==========================================
0 to 3     Read    Control, TrustZone, flash protection, user
                   control
16 to 31   Refused AES key
32 to 63   Read    RoTPK key, or its hash
64 to 71   Refused Debug password
72 to 135  Refused IAK or GSSA
136 to 151 Read    Product UID
152 to 167 Refused Hardware unique key
168 to 215 Read    RF data
216 to 245 Read    User data, can be programmed (see below)
246 to 247 Read    User data: factory calibration of VREFINT
========== ======= ==========================================

A field that touches a refused or a reserved byte fails with ``EACCES``. A
write fails with ``EPERM``, except on bytes 216 to 245 with
``CONFIG_GD32W51X_EFUSE_WRITE_USER``, which is off by default. A bit goes from
0 to 1 once and never back: a write that needs a bit to go back to 0 fails with
``EINVAL`` and programs nothing. The control bytes are always refused, as they
can close the debug port or stop the chip from booting.

The Wi-Fi reads its RF data through the same controller; the two share a
lock.

SDIO
====

The SDIO kernel clock is taken from the PLL (VCO / 8 = 45 MHz), as in the
GigaDevice examples. With the HXTAL as its source (40 MHz, not an integer
ratio of the 180 MHz bus clock), about one single block read in a hundred
returns its first word replaced by word 126 of the previous block, with a
good data CRC. The card clock is SDIOCLK / 2 with DMA (22.5 MHz, or 21 MHz
with the 168 MHz system clock).

The DMA moves 32-bit words between the SDIO FIFO and the memory, with the
SDIO as the flow controller: user buffers must be 4-byte aligned, and the
FAT file system falls back to its sector buffer for the others with
``CONFIG_FAT_DIRECT_RETRY``.

Wi-Fi
=====

``CONFIG_GD32W51X_WIFI`` (experimental) registers ``wlan0``, a native NuttX
network device (``netdev_lowerhalf``, ``wapi``) on top of the prebuilt radio
library of the GigaDevice GD32W51x Wi-Fi SDK. The library only depends on an
operating system facade (``sys_*``), implemented in
``gdwifi/wrapper_nuttx.c``; the SDK lwIP, FreeRTOS and supplicant sources
are not used. The build fetches the part of the SDK that it needs from
`gd32w51x_wifi_lib <https://github.com/JorgeGzm/gd32w51x_wifi_lib>`_, pinned
to a validated commit (``Sdk.mk``);
``CONFIG_GD32W51X_WIFI_SDK_PATH`` points at a local copy instead.

The radio supports a 26 or a 40 MHz crystal, but the SDK is built for
40 MHz (``PLATFORM_CRYSTAL`` of its ``config/platform_def.h``). WPA3 (SAE)
uses the mbedTLS sources of the SDK (``CONFIG_GD32W51X_WIFI_WPA3``). The
Wi-Fi builds with Make only: ``Sdk.mk`` and ``gdwifi/Wireless.mk`` have no
CMake counterpart yet.

Supported boards
================

.. toctree::
   :glob:
   :maxdepth: 1

   boards/*/*
