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

The table covers both lines. On the GD32H779 the GPIO, USART0, DMA, MDMA,
watchdogs, RTC, TRNG, CRC, CAU, HAU, SDRAM, ADC0-2 (internal channels), ADC1
and ADC2 (external channels), DAC0, I2C2, OSPI0, SDIO0, TLI, DCI, TIMER0
(PWM), USBHS0 (device), USBHS1 (device and host), ENET0, ENET1, SPI5, I2S1,
SAI1, HPDF, CAN0-2, the LPDTS, the TMU, the FFT, the PKCAU, CMP0 and the
internal flash (progmem) were tested; the other drivers are only built for
that line.

========== ======= ==========================================================
Peripheral Support Notes
========== ======= ==========================================================
GPIO       Yes     Including EXTI interrupts (lines 0-15)
USART      Yes     USART0/1/2/5, UART3/4/6/7; FIFO, RS485 DE, termios, DMA
DMA        Yes     DMA0/1 with the DMAMUX; MDMA without the linked-list mode
PROGMEM    Partial CNVM or ECNVM of the GD32H77x/78x; not on the H73x/75x
USBHS      Partial Device HS on USBHS0 (DMA option), FS on USBHS1; host FS
FWDGT      Yes     Free watchdog, clocked by the IRC32K
WWDGT      Yes     Window watchdog on PCLK3: 13 ms at most with 150 MHz
RTC        Yes     Calendar on the LXTAL or the IRC32K, two alarms
TRNG       Yes     /dev/random, LFSR mode, clocked by the IRC48M
TMU        Yes     CORDIC co-processor, /dev/cordicN, q1.31; no IRQ or DMA
FFT        Yes     FFT/IFFT 16-4096, DCT-II/III/IV 8-2048, float, /dev/fftN
CRC        Yes     CRC-32/MPEG-2 (reset polynomial and initial value)
CAU        Yes     AES-128/192/256 ECB, CBC, CTR by polling; /dev/crypto
HAU        Yes     MD5, SHA-1, SHA-224, SHA-256 and HMAC; /dev/crypto
PKCAU      Yes     RSA, ECDSA/ECDH P-256 (/dev/crypto), /dev/mpi0; no X25519
LPDTS      Yes     Die temperature, /dev/uorb/sensor_temp; PCLK4 or LXTAL
TIMER/PWM  Partial PWM on CH0..CH3 of TIMER0/1/2/3/4/7; no MCHx, DMA, capture
QENCODER   Partial TIMER0/1/2/3/4/7 quadrature, x4; no index; TIMER2 tested
OSPI       Partial OSPI0 quad and octal (STR), polled, memory-mapped read
EXMC       Partial SDRAM on device 0; 8-bit DMA reads, see EXMC SDRAM
TLI        Partial One RGB565 layer in the SDRAM or the AXI SRAM, page flip
DCI        Partial 8-bit bus, hardware sync, 2 bytes/pixel or JPEG; V4L2
ENET       Partial ENET0/1, RMII, no PTP; pins in the GD32H77x/78x pin map
ADC        Partial ADC0-2, timer trigger, DMA, oversampling, watchdog 0
DAC        Yes     DAC0 OUT0/OUT1, TIMER5/6 trigger by TRIGSEL, DMA
CMP        Yes     CMP0/CMP1, /dev/compN, output edges by EXTI, window mode
I2C        Partial I2C0-3 master with DMA; I2C0, I2C2 and I2C3 tested
SPI        Partial SPI0-5 master, DMA above a threshold; SPI3/5 tested
I2S        Partial I2S0/1/2/5 master TX, Philips or MSB, stereo, MCK, DMA
SAI        Partial SAI0-2, one block, master TX, I2S or MSB, mono/stereo, DMA
HPDF       Partial One or two PDM microphones on one pin pair, Sinc4, DMA
SDIO       Yes     SDIO0/1, 4-bit, internal DMA with a bounce buffer
CAN        Partial CAN0-2 SocketCAN, classic and FD; Rx FIFO DMA (classic)
========== ======= ==========================================================

MDMA
----

``CONFIG_GD32H7_MDMA`` adds the driver of the 16-channel master DMA
(``gd32h7_mdma.h``). A driver takes a channel with
``gd32_mdma_channel_alloc()``, for a hardware request (``MDMA_TRIG_*``: end
of a DMA0/1 channel, TLI, OSPI0/1, IPA, SDIO0) or for software requests
(``MDMA_TRIG_SOFTWARE``). ``struct gd32_mdma_config_s`` describes a buffer,
block or multi-block transfer, with a gap between the blocks on each side;
the data sizes, increments, bursts and buffer length are the ``MDMA_CHxCFG``
fields. The callback runs at the end, on an error and on the events asked
in ``gd32_mdma_start()``; after ``gd32_mdma_stop()``,
``gd32_mdma_residual()`` gives the bytes that were not moved. The
linked-list mode is not supported. A memory-to-memory copy is started by
software, or by a hardware request such as the end of a DMA0/1 channel.

The MDMA reaches the flash, the AXI SRAM, SRAM0/1, the EXMC and, through the
AHBS port of the Cortex-M7, the ITCM and the DTCM; ``gd32_mdma_setup()``
selects the port. A transfer from a TCM to a TCM is refused: on the GD32H779
it stops after the first buffer, or after none when other channels run, and
leaves the MDMA stuck until it is reset. An access to an EXMC or OSPI
window while the clock of that controller is off gets no bus error either:
it waits for ever, and no channel completes a transfer again until the chip
is reset (the MDMA and EXMC resets of the RCU do not get it back), on the
GD32H759 and on the GD32H779. ``gd32_mdma_setup()`` therefore refuses those
windows with ``-ENXIO`` while their clock is off, and a channel that does
not stop when it is told to is not handed out again. The buffer and block
events are flags: two blocks that end before the interrupt is served give
one callback. The caller keeps the data cache coherent, as described in
``gd32h7_mdma.h``.

Tested on the GD32H779 with the write-through and with the write-back data
cache, and the SDRAM of the ``gd32h779i-eval`` on 16 bits (camera jumpers):
copies of 1 byte to
64 KB at eight source and destination alignments between each pair of the
AXI SRAM, SRAM0/1, DTCM, ITCM and SDRAM; a copy from the flash; the 16
channels one by one and all at once (200 rounds of 16 random copies);
multi-block transfers (contiguous, two-dimensional, negative gap); buffer
and block events; stop and residual; a bus error reported to the callback;
and a copy triggered by the end of a DMA0 channel. The same tests without
the SDRAM pass on the GD32H759 of the ``gd32h759i-start``. Copies with the SDRAM
are checked by the CPU after a write to the SDRAM: after a copy that reads
the SDRAM with a data size of 8 bits, a read-back by the CPU without that
write can be wrong (see `EXMC SDRAM`_). Copies of 64 KB at a 300 MHz
AHB clock:

============ ============ ===========
Copy         MDMA (MB/s)  CPU memcpy
============ ============ ===========
AXI to AXI   1601         271
AXI to SDRAM 278          211
SDRAM to AXI 177          130
AXI to DTCM  940          275
DTCM to AXI  376          299
============ ============ ===========

EXMC SDRAM
----------

The board sets the SDRAM in ``board.h`` (``BOARD_SDRAM_*``). The burst read
of the controller (``EXMC_SDCTL_BRSTRD``) stays off. With it on, a DMA
master that reads the SDRAM while another master reads it with bursts gets
words of a neighbouring address: on the ``gd32h779i-eval``, DMA0 reads of
4 KB just written by the CPU were wrong in 289 of 300 runs with the TLI
scanning a framebuffer in the SDRAM, and in 57 of 10000 random runs with
the MDMA reading the SDRAM; with it off, 0. The settings of the GigaDevice
example (burst read on, pipe delay 1, SDCLK = CK_EXMC / 4) fail the same
way.

With the burst read off, the controller still keeps the data of 8-bit
reads: after 8-bit reads of a row (the DMA0/1 or the MDMA with an 8-bit data
size, or byte reads of the CPU from non-cacheable memory), the next read
of the same row and bank with 64-bit bursts (a line fill of the data cache,
the MDMA with a 64-bit data size) can return the data of the 8-bit reads as
its first 32-bit word. A write to the SDRAM, a read of another row of that
bank or the next auto-refresh ends it. The memory itself holds the right
data; reads of 16 bits or more do not cause it, and reads without 64-bit
bursts do not see it.
Measured on the ``gd32h779i-eval`` with the SDRAM on 16 bits (camera
jumpers): 64 bytes read by the DMA0 with an 8-bit data size, then a line
fill of the next 32 bytes, gave a wrong first word in 265 of 300 runs. The
pipe delay 1 or 2, SDCLK = CK_EXMC / 3, the read sample clock
(``EXMC_SDRSCTL``), the speed of the pins and the issuing settings of the
AXI interconnect do not change it. In 10000 random copies (about 20 MB)
with the CPU reading the source again after each copy, the read-back was
wrong after 1101 to 1121 copies by the DMA0 and the MDMA with an 8-bit data
size and after none with 16, 32 or 64 bits; the copies themselves were
right. With the SDRAM of the same board on its 32-bit bus, and the same
image apart from the bus width, no line fill was wrong: 0 of 5000 after
8-bit reads by the DMA0 and 0 of 5000 after 8-bit reads by the MDMA,
against 205 and 227 of 300 with the bus on 16 bits. The GD32H759 of
the ``gd32h759i-gui`` (SDRAM on 16 bits) does the same, less often: 64
bytes read with an 8-bit data size, then a line fill of the next 32 bytes,
gave a wrong first word in 7 of 9600 runs with the DMA0 and the MDMA, and
in none of 12900 runs with 16, 32 or 64 bits or without the DMA read. The
SPI and I2C drivers, whose DMA reads the data to send with an 8-bit data
size, send a buffer that is in the SDRAM without the DMA
(``gd32_dma_narrow_read_ok()``); other users of the DMA0/1 and of the MDMA
must keep such buffers out of the SDRAM. Tested on the ``gd32h779i-eval``
(SDRAM on 16 bits) by sending 255 bytes on SPI5 from a buffer in the SDRAM
and reading the buffer again through the data cache: 0 of 2000 sends left
a wrong buffer, against 157 of 2000 with the DMA reading the SDRAM. The data
reached the SPI flash and the I2C EEPROM unchanged either way.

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

TMU
---

``CONFIG_GD32H7_TMU`` adds the trigonometric math unit, a CORDIC
co-processor, to the math driver, and the board registers it as
``/dev/cordicN``. Each ``MATHIOC_CORDIC_CALC`` runs one function on q1.31
numbers, with the conventions of the other CORDIC drivers: angles in units
of pi, the circular functions without scaling, and the hyperbolic functions,
the logarithm and the square root with their argument divided by 2. The
result is read when it is ready, without an interrupt or DMA.

FFT
---

``CONFIG_GD32H7_FFT`` (GD32H77x/78x only) adds the FFT accelerator to the
math driver, and the board registers it as ``/dev/fftN``. Each
``MATHIOC_FFT_CALC`` works on IEEE-754 single precision numbers
(``bitwidth`` 32) and runs:

- an FFT or inverse FFT of 16 to 4096 points. The accelerator computes 32 to
  1024 points; 16 points come from the 32-point FFT of the zero-padded input,
  and 2048 or 4096 points from two or four 1024-point FFTs combined by the
  CPU. The FFT is not scaled and the inverse FFT is scaled by 1/N. The output
  is always ``fft_length`` interleaved {re, im} pairs;
- a DCT-II, DCT-III or DCT-IV of 8 to 2048 points, unnormalised, through one
  FFT of twice the length. With ``inverse`` the driver returns the inverse of
  the chosen type (2/N DCT-III for the DCT-II, 2/N DCT-II for the DCT-III,
  2/N DCT-IV for the DCT-IV). The output has the layout of the input.

The input is ``fft_length`` real samples when ``real`` is set, interleaved
{re, im} pairs otherwise. Samples of 8 or 16 bits are not supported:
``fft.h`` does not define their format. The window function and the input
down sampling of the accelerator are not used. The accelerator reads and
writes memory with its own bus master: buffers in the AXI SRAM aligned to 32
bytes are used in place, the others are copied through 16 KB of
bounce buffers. The end of the calculation comes by interrupt.

CAU and HAU
-----------

``CONFIG_GD32H7_CAU`` provides ``aes_cypher()`` (ECB, CBC and CTR with 128,
192 and 256-bit keys) and, with ``CONFIG_CRYPTO_CRYPTODEV_HARDWARE``, the
AES-CBC and AES-CTR algorithms of ``/dev/crypto``. ``CONFIG_GD32H7_HAU`` adds
MD5, SHA-1, SHA-224, SHA-256 and their HMAC to ``/dev/crypto``. Both units
are used by polling; the HAU interrupt, shared with the TRNG, is not used.
The HAU hashes one message at a time: a request on another session while a
message is in progress fails with ``EBUSY``. The GD32H75E has neither unit.

PKCAU
-----

The GD32H77x/78x has a public key cryptographic acceleration unit. With
``CONFIG_GD32H7_PKCAU`` it is registered with ``/dev/crypto`` as a
key-operation driver for ``CRK_MOD_EXP``, ``CRK_MOD_EXP_CRT`` and the RSA
signatures ``CRK_RSA_PKCS15_SIGN``/``_VERIFY`` and
``CRK_RSA_PSS_SIGN``/``_VERIFY``: the padding is done in software, with the
same code as the software driver, and the exponentiation in the unit, with
CRT when the key has it. The unit takes odd moduli up to 3136 bits; larger
moduli, up to 4096 bits, are computed in software by the same driver.
``CONFIG_GD32H7_PKCAU_ECC`` adds, on secp256r1, the ECDSA key generation,
sign and verify and the ECDH key generation and shared secret. A key
operation goes to a hardware driver before the software one, unless it names
a stored key. The unit is interrupt driven, one request runs at a time, and
its RAM is cleared after every operation. X25519 and the other curves stay
with ``CONFIG_CRYPTO_CRYPTODEV_SOFTWARE_CRYPTO``.

``CONFIG_GD32H7_PKCAU_MPI`` registers the unit as ``/dev/mpi0``
(``include/nuttx/math/mpi.h``), the big number device that the
``MBEDTLS_BIGNUM_ALT`` code of nuttx-apps is written for; operand lengths are
in bytes, as that code passes them. Addition, subtraction, multiplication,
modular reduction, modular exponentiation and modular inverse of odd moduli
run in the unit when the operands fit in 3136 bits; division, GCD, even
moduli and larger operands up to 16384 bits are computed in software.

LPDTS
-----

``CONFIG_GD32H7_LPDTS`` registers the digital temperature sensor as
``/dev/uorb/sensor_temp0`` (the board chooses the number). The sensor is an
oscillator whose frequency follows the temperature of the die. Each read
triggers one measurement, which compares the sensor clock with a reference
clock over ``CONFIG_GD32H7_LPDTS_SPT`` periods (15 by default), and converts
the result with the factory calibration: the frequency at 25 degrees C and the
slope in Hz per degree. The sensor is powered on with the first open and off
after the last close.

The reference is PCLK4 by default. ``CONFIG_GD32H7_LPDTS_LXTAL`` selects the
32.768 kHz crystal instead, which needs the RTC on the LXTAL
(``CONFIG_GD32H7_RTC_LXTAL``). With the LXTAL the result moves in steps of
about 0.4 degrees, with PCLK4 at 150 MHz in steps below 0.1 degree::

    nsh> sensortest -n 10 temp0

ADC
---

``CONFIG_GD32H7_ADC0``, ``CONFIG_GD32H7_ADC1`` and ``CONFIG_GD32H7_ADC2`` add
the converters, and the board registers each one as ``/dev/adcN`` with its
sequence of up to 16 channels (``gd32_adc_initialize()``). ADC0 and ADC1 are
14-bit converters that share their clock and their interrupt; ADC2 is a
12-bit converter. The clock divider, the resolution and the sample times are
common to the three. ``ANIOC_TRIGGER`` converts the sequence once, one channel
per interrupt, and the values reach the readers together at the end of the
sequence. ``CONFIG_GD32H7_ADC_TIMTRIG`` starts the conversions from TIMER5 or
TIMER6 through TRIGSEL instead, and ``CONFIG_GD32H7_ADC_DMA`` moves the
results with a circular DMA channel, one sequence per trigger.

The internal channels need no pin:

============================ ============== ============== ==============
Channel                      ADC0           ADC1           ADC2
============================ ============== ============== ==============
VREFINT                      21 (H77x/78x)  17             19 (H73x/75x)
VBAT / 4                     --             16             17
Temperature sensor           --             --             18
Precise temperature sensor   --             --             20
DAC0 output                  20 (OUT0)      20 (OUT1)      --
============================ ============== ============== ==============

The driver connects VBAT / 4, the temperature sensors and, on the
GD32H73x/75x, VREFINT while a device that converts them is open, and waits
50 us for the sensors to start. The DAC outputs reach the ADCs only with
``CONFIG_GD32H7_DAC_PERIPH``. The internal channels have their own sample
time, ``CONFIG_GD32H7_ADC_SAMPLETIME_INTERNAL``: the datasheet asks for 5 us
for VREFINT and 17.1 us for the temperature sensor. With the 4.9 us of the
pins, VREFINT converted after PA5 followed the voltage of PA5 (1.14 V to
1.29 V); with 12.8 us it read 1.187 V whatever the voltage of PA5. The
temperature is not computed: the calibration values are at 0x1FF0F7C8
(sensor) and 0x1FF0F7CC (precise sensor) on the GD32H77x/78x.

``CONFIG_GD32H7_ADC_OVERSAMPLE`` sums ``CONFIG_GD32H7_ADC_OVSR`` conversions
of each channel (2 to 1024, at most 256 with ADC2, any number) and shifts the
sum right by ``CONFIG_GD32H7_ADC_OVSS`` bits (at most 11, or 8 with ADC2):
each value read is one such result. ADC0 and ADC1 keep up to 24 bits, ADC2
the 16 low bits. ``CONFIG_GD32H7_ADC_TOVS`` takes each conversion of the sum
from its own timer period.

``ANIOC_WDOG_UPPER`` and ``ANIOC_WDOG_LOWER`` set the thresholds of the analog
watchdog 0, in the unit of the values read, and arm it on all the channels of
the sequence. A value above the upper threshold or below the lower one is an
event: the first one logs a warning (``CONFIG_DEBUG_ANALOG_WARN``) and
disarms the watchdog until a threshold is set again; closing the device
disarms it too. A threshold that is out of range, or that would cross the
other one, is refused with ``EINVAL``. The hardware compares at the full
resolution of the converter, ADC0 and ADC1 the sum before the shift when
oversampling and ADC2 each conversion: the driver converts the thresholds.

Not supported: the inserted sequence, the sync modes of ADC0 and ADC1, the
differential inputs, the watchdogs 1 and 2, the output to the HPDF and a
sample time for each channel.

CMP
---

``CONFIG_GD32H7_CMP0`` and ``CONFIG_GD32H7_CMP1`` add the analog
comparators, which the board registers as ``/dev/compN``. The non-inverting
input is a pin (PB0 or PB2 for CMP0, PE9 or PE11 for CMP1). The inverting
input is VREFINT (about 1.2 V), 1/4, 1/2 or 3/4 of it, one of the DAC0
outputs, or a pin (PB1 or PC4, PE10 or PE7). The DAC outputs reach the
comparators only with ``CONFIG_GD32H7_DAC_PERIPH``. Kconfig also selects the
hysteresis, the polarity, the speed, the blanking timer and, on the
GD32H77x/78x only, the digital filter. A non-blocking ``read()`` returns the
output; a blocking ``read()`` and ``poll()`` wait for an edge of the output,
which arrives through EXTI line 20 (CMP0) or 21 (CMP1); Kconfig selects the
edges. ``GPIO_CMP0_OUT`` or ``GPIO_CMP1_OUT`` in ``board.h`` routes the
output to a pin. ``CONFIG_GD32H7_CMP_WINDOW`` makes CMP1 compare the input of
CMP0. With ``CONFIG_GD32H7_CMPn_LOCK`` the configuration stays until the next
reset.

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

Each controller works as a USB device or as a USB host. As a host it runs at
full or low speed, with the FIFOs read and written by the CPU.
``CONFIG_GD32H7_USBHS0`` and ``CONFIG_GD32H7_USBHS1`` enable them. With both,
the "USB device controller" and "USB host controller" choices assign the
roles: one of them can be the device and the other one the host at the same
time. There is one device driver and one host driver, so the two controllers
cannot have the same role.

USBHS0 uses the embedded high-speed PHY. Before the PLLUSBHS0 locks, the core
clock has to be enabled (``RCU_AHB1EN``), the embedded PHY selected
(``GUSBCFG``) and powered (``GCCFG.PWRON``): the driver does it in this
order. As a device it runs at high speed (``CONFIG_GD32H7_USBDEV_HIGHSPEED``,
the default) or at full speed (``CONFIG_GD32H7_USBDEV_FULLSPEED``). The speed
the host gives is read at the end of the enumeration. The FIFO sizes of the
``USBHS Device Configuration`` menu share the 1024 words of the FIFO RAM, and
an IN endpoint cannot have a larger maximum packet than its FIFO. The FIFO
sizes and the CDC/ACM request sizes have their own defaults for each speed:
after changing the speed in a ``.config`` that already holds them, set them
again or remove them before ``make olddefconfig``. With the full-speed values
a high-speed device is not configured by the host (a Tx FIFO smaller than a
512-byte packet) or loses OUT data (requests shorter than a packet). ``CONFIG_GD32H7_USBDEV_DMA`` lets the internal
DMA of USBHS0 move the data instead of the CPU; the buffers then have to be
4-byte aligned and outside the TCM. Tested on hardware as a host with a flash
drive (mass storage) and as a device with CDC/ACM, CDC/NCM and RNDIS at full
speed, and at high speed with CDC/ACM, with and without DMA (512 MB in each
direction with the data checked), and with CDC/NCM and RNDIS (TCP in both
directions). On the GD32H73x/75x, high speed is tested with CDC/ACM, with
and without DMA (256 MB in each direction with the data checked).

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

CAN
---

``CONFIG_GD32H7_CAN0``, ``CONFIG_GD32H7_CAN1`` and ``CONFIG_GD32H7_CAN2``
register the controllers as SocketCAN interfaces ``can0`` to ``can2``, for
classic CAN and, with ``CONFIG_NET_CAN_CANFD``, CAN FD with bit rate
switching. The board selects the pins with ``GPIO_CANn_TX`` and
``GPIO_CANn_RX``; the bit rates and sample points are in Kconfig and can be
changed with ``SIOCSCANBITRATE`` while the interface is down.

By default the frames are received in ``CONFIG_GD32H7_CAN_RXMB`` mailboxes
and sent from ``CONFIG_GD32H7_CAN_TXMB`` mailboxes. The controller sends the
pending frame with the highest priority identifier first, as on the bus;
with ``CONFIG_GD32H7_CAN_TX_INORDER`` it sends them in the order they were
written.

With ``CONFIG_GD32H7_CAN_RXFIFO_DMA`` the frames are received in the Rx FIFO
of the controller (6 frames) and a DMA channel moves each one into a ring of
``CONFIG_GD32H7_CAN_RXDMA_FRAMES`` frames. The Rx FIFO only exists in classic
CAN mode, so the option excludes ``CONFIG_NET_CAN_CANFD``. Each frame is still
one interrupt, the end of its DMA transfer, so the option does not lower the
CPU load; it keeps the frames in arrival order and lets the work queue be late
by the whole ring. In DMA mode the controller reports no Rx FIFO overflow:
``rx_overruns`` of ``SIOCGCANERRORS`` counts the times the ring was full. The
DMA reads FDES0 four times per frame: the controller hands out the words of
the frame in turn and pops it at the fourth read.

With ``CONFIG_NETDEV_CAN_IOCTL``:

- ``SIOCACANSTDFILTER`` and ``SIOCACANEXTFILTER`` add a hardware filter,
  ``CAN_FILTER_MASK`` (identifier and mask) or ``CAN_FILTER_DUAL`` (two
  identifiers); ``CAN_FILTER_RANGE`` is refused with ``EINVAL``. There are up
  to 8 filters, and no more than the Rx mailboxes; without a filter every
  frame is received. ``SIOCDCANSTDFILTER`` and ``SIOCDCANEXTFILTER`` remove
  one. Changing the filters stops the controller for a moment.
- ``SIOCCANOFLUSH`` aborts the frames still waiting in the Tx mailboxes.
- ``SIOCGCANERRORS`` gives the error state and counters.
- ``SIOCCANRECOVERY`` takes the controller out of bus off. The controller
  recovers by itself after 128 times 11 recessive bits, unless
  ``CONFIG_GD32H7_CAN_BUSOFF_MANUAL`` is set: then it stays in bus off until
  this request.

The hardware time stamps (a 16-bit counter of bit times) are not used: the
network stack stamps the frames when it receives them.

``CONFIG_GD32H7_CAN_LOOPBACK`` loops the controller back internally, for tests
without a bus. A socket also receives the frames that other sockets of the
interface send (``CAN_RAW_LOOPBACK``, on by default), so with the controller
looped back a test sees each frame twice unless it turns that option off.

Tested on hardware on CAN0 of the GD32H779 looped back internally, at
1 Mbit/s and 5 Mbit/s for the data phase: 20000 frames per run, classic and
CAN FD, standard and extended identifiers, with the mailboxes and with the Rx
FIFO and DMA (also with a ring of 2 frames and the work queue held off for
20 ms), without loss, duplicate or corruption; the filters and the in-order
transmission the same way. ``SIOCCANOFLUSH`` and the bus off recovery,
automatic and manual, were tested in normal mode without a bus, with the TX
pin held recessive as a GPIO to cause bit errors.

Supported boards
================

.. toctree::
   :glob:
   :maxdepth: 1

   boards/*/*
