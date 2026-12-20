================
GD32H759I-START
================

.. tags:: arch:arm, chip:gd32h7, vendor:gigadevice

The GigaDevice GD32H759I-START is a starter kit for the GD32H759IMT6
(Cortex-M7 at 600 MHz, 3840 KB flash, 1024 KB SRAM, LQFP176).

.. figure:: gd32h759i-start-top.jpg
   :align: center
   :width: 300px

   GD32H759I-START, top side.

.. figure:: gd32h759i-start-bottom.jpg
   :align: center
   :width: 300px

   GD32H759I-START, bottom side.

Features
========

- GD32H759IMT6 MCU, 25 MHz crystal (HXTAL), 32.768 kHz crystal (LXTAL)
- Core supply left in its reset configuration (LDO and SMPS enabled), as the
  vendor examples for this board do
- Four LEDs, one user key (K2) and a reset key
- USB connector on USBHS0 with the embedded PHY (CN3, USB_HS)
- USB connector on USBHS1 with an external ULPI PHY (CN2, USB_HS_ULPI),
  not supported yet
- CH340E USB to serial bridge on the CN1 mini-USB connector
- On-board GD-Link debugger (CN100)

Pin mapping
===========

The pins below follow the board schematic (GD32H759I-START V1.5).

============ ============================ ==================================
Function     Pins                         Notes
============ ============================ ==================================
Console      PF4 (TX), PF5 (RX), AF4      USART0, to the CH340E, 115200 8N1
LEDs         PC9, PC10, PC11, PC12        LED1..LED4, active high
Key K2       PD15                         Low when pressed, EXTI line 15
USB VBUS     PB13                         Enables the SP2526A switch (U5)
============ ============================ ==================================

The configurations that use external devices give their pins in their own
section below.

Configurations
==============

analog
------

The ``nsh`` configuration plus ADC0 as ``/dev/adc0`` and DAC0 as
``/dev/dac0``, on the pins in the table below. ADC0 converts IN2 and IN6,
one channel per software trigger, with an input range of 0 to VREFP. The
Arduino analog pins A2 to A6 are not used: they carry the OSPI flash of the
``littlefs`` and ``ospimmap`` configurations.

============ ============================ ==================================
Signal       MCU pin                      Header
============ ============================ ==================================
ADC0 IN2     PF11 (analog)                JP9 pin 9
ADC0 IN6     PF12 (analog)                JP9 pin 10
DAC0 OUT0    PA4 (analog)                 JP6 D2
DAC0 OUT1    PA5 (analog)                 JP6 D3
============ ============================ ==================================

Test with::

    nsh> adc -n 10
    nsh> dac -c 0 put 2048 20000

Closing ``/dev/dac0`` disables the output, as in the STM32H7 driver, so
give ``dac put`` a delay (in milliseconds) to hold the value. The ADC and
the DAC can also be paced by TIMER5 or TIMER6 through TRIGSEL
(``CONFIG_GD32H7_ADC_TIMTRIG``, ``CONFIG_GD32H7_DAC_TIMTRIG``) and moved by
DMA (``CONFIG_GD32H7_ADC_DMA``, ``CONFIG_GD32H7_DAC_DMA``); this
configuration does not enable them.

The board registers the analog comparators as ``/dev/comp0`` and
``/dev/comp1`` when ``CONFIG_GD32H7_CMP0`` or ``CONFIG_GD32H7_CMP1`` is
enabled; the inputs, the hysteresis and the edges that wake up ``poll()``
come from the ``CONFIG_GD32H7_CMP0_*`` options. The non-inverting input
PB0 of CMP0 (``CONFIG_GD32H7_CMP0_INP=0``) is JP6 D6, so a wire from D2
(DAC0 OUT0) to D6 lets DAC0 drive the comparator. Without hysteresis the
output toggles many times while the input stays at the threshold; use
``CONFIG_GD32H7_CMP0_HYST`` when the edges are counted.

audio
-----

The ``sdio`` configuration plus I2S5 as an audio device,
``/dev/audio/pcm0``, and as ``/dev/i2schar0``, with the ``nxplayer``
tool. I2S5 is SPI5 in I2S mode: master transmitter, Philips standard,
stereo, 16 or 32-bit samples, moved by DMA. A MAX98357A I2S amplifier is
wired to the pins in the table below; none of them is shared with SDIO1.

============ ============================ ==================================
MAX98357A    MCU pin                      Header
============ ============================ ==================================
BCLK         PG13, I2S5_CK (AF5)          JP11 pin 18
DIN          PG14, I2S5_SD (AF5)          JP11 pin 19
LRC          PG8, I2S5_WS (AF5)           JP10 pin 22
VIN          +5V                          JP5 pin 5
GND          GND                          JP5 pin 6
============ ============================ ==================================

The kernel clock of I2S5 is PLL1Q (200 MHz). The sample rates are close
to the nominal ones: 44100 Hz gives 44014 Hz and 48000 Hz gives 48077 Hz
(see the table in ``board.h``). The PCM decoder plays 8 and 16-bit WAV
files. Give the device to ``nxplayer`` before ``play``::

    nsh> mount -t vfat /dev/mmcsd0 /mnt
    nsh> nxplayer
    nxplayer> device /dev/audio/pcm0
    nxplayer> play /mnt/music.wav

cdcncm
------

NuttShell on the USART0 console with a CDC/NCM USB device (USB Ethernet)
on the USBHS0 mini-AB connector (CN3). Connect CN3 to the PC with a mini-B
cable: the board enumerates as 0525:a4a1, the PC side uses
its CDC/NCM driver (``cdc_ncm`` on Linux) and the board side is ``eth0``
with the address 192.168.7.2. Give the PC interface an address in the same
subnet and test::

    $ sudo ip addr add 192.168.7.1/24 dev <interface>
    $ ping 192.168.7.2
    nsh> ping 192.168.7.1

In device mode the board never drives the VBUS switch (PB13): VBUS comes
from the PC.

crypto
------

The ``nsh`` configuration plus the CAU (AES) and the HAU (hash) registered
with ``/dev/crypto`` (``CONFIG_CRYPTO_CRYPTODEV_HARDWARE``) and the
``aescbc``, ``aesctr``, ``hash`` and ``hmac`` tests. The software crypto
driver is not built, so the tests run on the hardware. The AES self test
(``CONFIG_CRYPTO_ALGTEST``: ECB, CBC and CTR through ``aes_cypher()``) runs
at boot and prints ``ERROR: crypto test failed`` if it fails::

    nsh> aescbc
    nsh> aesctr
    nsh> hash
    nsh> hmac

The HAU has no SHA-384, SHA-512 or RIPEMD-160: the ``hash`` test is built
without them, but ``hmac`` always tries them and reports their failure.

eeprom
------

The ``nsh`` configuration plus I2C3 as ``/dev/i2c3``, the ``i2c`` tool and
a 24xx256 I2C EEPROM (32 KiB, tested with a FT24C256A) at address 0x50, as
``/dev/eeprom``, on the pins in the table below. The messages of 16 bytes or more are moved by DMA
(``CONFIG_GD32H7_I2C_DMA``), and ``/proc/irqs`` shows the interrupt count
of the I2C and of the DMA channels.

============ ============================ ==================================
EEPROM pin   MCU pin                      Header
============ ============================ ==================================
SCL          PD12, I2C3_SCL (AF4)         JP4 D15
SDA          PD13, I2C3_SDA (AF4)         JP4 D14
A0, A1, A2   GND (address 0x50)
WP           GND (writes allowed)
============ ============================ ==================================

Test with::

    nsh> dd if=/dev/eeprom of=/dev/null bs=4096 count=8
    nsh> hexdump /dev/eeprom count=16

At 100 kHz the 32 KiB read takes about 3.1 s. Writing to ``/dev/eeprom``
overwrites the memory.

littlefs
--------

The ``nsh`` configuration plus LittleFS on ``/flash``, in an external quad
SPI NOR flash on OSPI0. The board has no flash of its own on these pins:
the flash is a separate chip wired with jumper wires to the board headers.

Memory used:

=============== ===========================================================
Part            GigaDevice GD25Q128ESJG
Type            serial NOR flash, SPI, dual and quad SPI, 3 V
Size            128 Mbit (16 MiB): 256-byte pages, 4 KB sectors
Package         SOP8 208 mil, -40 to 105 C
JEDEC ID        C8 40 18 (read by the GD25 driver at boot)
Supply          3.3 V from the board 3V3
=============== ===========================================================

The GD25 driver (``CONFIG_GD25_QSPI``) runs the flash at 20 MHz, reads with
the quad I/O fast read (0xeb) and programs with the quad page program
(0x32). It sets the QE bit of the flash at the first boot. The flash is
``/dev/qspiflash``, mounted as LittleFS on ``/flash`` (formatted at the
first boot).

Wiring (OSPIM port 0, routed to OSPI0):

============== ================================= ======
Flash pin      MCU pin                           Header
============== ================================= ======
1 CS#          PG6, OSPIM_P0_CSN (AF10)          JP10
2 SO/IO1       PF9, OSPIM_P0_IO1 (AF10)          JP8
3 WP#/IO2      PF7, OSPIM_P0_IO2 (AF10)          JP8
4 VSS          GND
5 SI/IO0       PF8, OSPIM_P0_IO0 (AF10)          JP8
6 SCLK         PF10, OSPIM_P0_SCK (AF9)          JP8
7 HOLD#/IO3    PF6, OSPIM_P0_IO3 (AF10)          JP8
8 VCC          3V3                               JP5
============== ================================= ======

CS#, WP#/IO2 and HOLD#/IO3 have 10 kohm pull-ups to 3V3 at the flash, so
that it stays deselected, not write protected and not on hold while the
pins are not driven. Test with::

    nsh> ls /flash
    nsh> fstest -n 10
    nsh> dd if=/dev/zero of=/flash/zero.bin bs=4096 count=64
    nsh> md5 -f /flash/zero.bin

modbus_master
-------------

The ``rs485`` configuration plus the FreeModbus RTU master
(``CONFIG_MB_RTU_MASTER``) and the ``mbmaster`` example on ``/dev/ttyS1``,
38400 bit/s, 8 data bits, even parity. The example sends 100 requests that
read holding register 1 of slave 10 and prints the statistics; the other
master functions are disabled::

    nsh> mbmaster

modbus_slave
------------

The ``rs485`` configuration plus the FreeModbus RTU slave and the
``modbus`` example on ``/dev/ttyS1``: address 10, 38400 bit/s, 8 data bits,
even parity. The input registers start at 1000, the holding registers at
2000 and the coils at 3000. From a PC with a USB to RS485 adapter::

    nsh> modbus -e &
    $ mbpoll -m rtu -a 10 -b 38400 -P even -t 4 -r 2001 -c 10 /dev/ttyUSB0

FreeModbus accepts at most 120 registers in a write multiple registers
request (function 16) and answers more with an exception. The slave
answers about 57 ms after a request: the NuttX port of FreeModbus waits
for bytes with a 50 ms ``select()`` timeout and only detects the end of
the frame when that timeout expires.

nsh
---

NuttShell on the USART0 console. The LEDs are ``/dev/userleds`` (``leds``
example) and the key is ``/dev/buttons`` (``buttons`` example). The free
watchdog is ``/dev/watchdog0`` and the window watchdog ``/dev/watchdog1``
(``wdog`` example), the TRNG is ``/dev/random`` and the RTC, on the
32.768 kHz crystal, keeps the ``date`` across resets.

ospimmap
--------

The same flash and wiring as ``littlefs``: a GD25Q128ESJG quad SPI NOR
flash (16 MiB) on OSPI0, with CS# on PG6, SCLK on PF10 and IO0 to IO3 on
PF8, PF9, PF7 and PF6 (see the table there). Here the flash is mapped
read-only at 0x90000000 (``CONFIG_GD32H759I_START_OSPI_MEMMAP``, the
memory-mapped mode, quad I/O read 0xEB). The OSPI driver opens the window
in the MPU, which otherwise forbids any access to 0x90000000 to keep the
Cortex-M7 from reading it speculatively.

The example (``CONFIG_GD32H759I_START_OSPI_LOGO``) places the NuttX logo,
an ASCII string, in the flash. The linker script fragment
``scripts/ospimmap.ld`` adds the ``.ospimmap`` section to ``ld.script``,
loaded at 0x90000000 (the first 4 KiB sector of the flash): the image keeps
no copy of it in the internal flash. The debug probe programs it there
together with the rest of the image, with a flash algorithm for the
GD25Q128E on these pins, the way an external loader does. The flash
algorithms of the GigaDevice device pack are for the octal GD25X512ME of
the GD32H759I-EVAL board and do not fit this board. A CMSIS flash
algorithm for this board, with its sources, a J-Link device description
and the steps for probe-rs, J-Link and Keil, is in the
`gd32h7-flash-algorithms <https://github.com/JorgeGzm/gd32h7-flash-algorithms>`_
repository. The board maps the
flash, takes the length of the logo with ``strlen()`` and prints it, both
read in place at 0x90000000::

    OSPI: logo at 0x90000000, strlen 246 (expected 246)
     _   _       _   _   __  __
    | \ | |_   _| |_| |_ \ \/ /
    |  \| | | | | __| __| \  /
    | |\  | |_| | |_| |_  /  \
    |_| \_|\__,_|\__|\__|/_/\_\

    Read in place from the GD25Q128E quad SPI NOR flash
    on OSPI0 of the GD32H759I-START, mapped at 0x90000000.

The expected length is a constant of the code in the internal flash. When
the logo was not programmed, the board reports it and goes on::

    OSPI: logo at 0x90000000, strlen 0 (expected 246)
    OSPI: the logo is not in the flash: program the image with a flash
    algorithm for the OSPI flash

Program the ELF file or ``nuttx.hex``: a raw binary would span from the
internal flash to 0x90000000, so this configuration does not build
``nuttx.bin``. With probe-rs and a target description that has both flash
algorithms (``make yaml`` in that repository writes it)::

    $ probe-rs download --chip-description-path gd32h7.yaml \
        --chip GD32H759IMT6 --verify nuttx

With a J-Link and the ``GD32H759IMT6_START`` device of that repository,
reset the board after programming: ``loadfile nuttx.hex``, then ``r`` and
``g``. After the download J-Link restores the PC and SP that it read from
the previous image, and ``exit`` alone lets the new image run with them.

The flash is not registered as ``/dev/qspiflash`` in this configuration.
Programming the first sector destroys a LittleFS file system left by the
``littlefs`` configuration, which formats the flash again on its next boot.

Read the window with::

    nsh> xd 90000000 247

ostest
------

The OS test (``ostest``), with the LEDs showing the state of the OS
(``CONFIG_ARCH_LEDS``).

pwm
---

The ``nsh`` configuration plus ``/dev/pwm0`` on TIMER2, with two outputs
on the pins in the table below.

============ ============================ ==================================
PWM channel  MCU pin                      Header
============ ============================ ==================================
2            PA7, TIMER2_CH1 (AF2)        JP6 D5
3            PB0, TIMER2_CH2 (AF2)        JP6 D6
============ ============================ ==================================

Without options, the ``pwm`` example drives 1 kHz with 25 % on D5 and 75 %
on D6 for 5 seconds::

    nsh> pwm
    nsh> pwm -f 1000 -c 2 -d 25 -c 3 -d 75 -t 10

The options are sticky: a value given once is kept for the next runs.
TIMER2 has a 16-bit counter clocked at 300 MHz; at 1 kHz the duty cycle
has 60000 steps.

qencoder
--------

The ``nsh`` configuration plus a quadrature encoder on TIMER2 as
``/dev/qe0`` (``CONFIG_GD32H7_TIMER2_QE``), read by the ``qe`` example.
The encoder is wired to the pins in the table below; it uses the same
timer as the ``pwm`` configuration, so the two cannot be enabled together.

============ ============================ ==================================
Encoder      MCU pin                      Header
============ ============================ ==================================
A            PA6, TIMER2_CH0 (AF2)        JP6 D4
B            PA7, TIMER2_CH1 (AF2)        JP6 D5
GND          GND                          JP5 pin 6
============ ============================ ==================================

Both inputs have the internal pull-up enabled, for open collector encoders
and so that unconnected inputs do not count. The encoder must use 3.3 V
logic levels. The timer counts on both edges of both inputs, so one
encoder cycle is 4 counts; when A leads B the position goes up. To print
10 samples, one every 500 ms::

    nsh> qe -n 10 -t 500

The example resets the position when it opens the device. TIMER2 has a
16-bit counter: the driver extends it to a signed 32-bit position with the
update interrupt. ``CONFIG_GD32H7_QENCODER_FILTER`` sets the digital filter
of the inputs (0, the default, disables it). The index input and
``QEIOC_SETINDEX`` are not supported, and ``QEIOC_SETPOSMAX`` works only on
the 32-bit timers, TIMER1 and TIMER4.

rs485
-----

The ``nsh`` configuration plus USART1 as ``/dev/ttyS1`` in RS485 mode,
with termios support (``CONFIG_SERIAL_TERMIOS``). The board has no RS485
transceiver: a MAX485 module is wired to the pins in the table below.

============ ============================ ==================================
MAX485       MCU pin                      Header
============ ============================ ==================================
DI           PA2, USART1_TX (AF7)         JP8 pin 27 or JP6 D1
RO           PA3, USART1_RX (AF7)         JP8 pin 28 or JP6 D0
DE and RE    PA1, USART1_DE (AF7)         JP8 pin 26
VCC          3V3                          JP5 pin 4
GND          GND                          JP5 pin 6
============ ============================ ==================================

The USART drives DE itself (``CONFIG_USART1_RS485``): it raises DE before
the start bit and releases it after the last stop bit.
``CONFIG_GD32H7_RS485_DE_ASSERT`` and ``CONFIG_GD32H7_RS485_DE_DEASSERT``
set these two times in 1/16 of a bit (16, one bit, by default) and
``CONFIG_USART1_RS485_DIR_POLARITY`` the level of DE (1, active high).
Measured on the pins, DE rises one bit before the start bit and falls one
bit after the last stop bit at 115200 bit/s and 2 Mbit/s, and stays high
across a burst of 32 bytes with and without DMA.

While the port is closed the driver holds DE at its inactive level as a
GPIO output. The pull-down of PA1 alone is not enough: the pull-up on DE
of the MAX485 module wins over it, and the transceiver drove the bus from
reset until the port was first opened. DE is still high for about 8 ms
after a reset, until ``gd32h7_lowsetup()`` runs; to keep the bus free then
too, add a pull-down on DE stronger than the pull-up of the module. PA1
to PA3 are not 5 V tolerant: supply the transceiver from 3.3 V.

termios sets the baud rate, 7 or 8 data bits, the parity and 1 or 2 stop
bits; hardware flow control is not supported. The receive and transmit
FIFOs of the USART are enabled on all ports::

    nsh> echo hello > /dev/ttyS1
    nsh> cat /dev/ttyS1

USART1 receives and transmits by DMA (``CONFIG_GD32H7_DMA``,
``CONFIG_USART1_RXDMA`` and ``CONFIG_USART1_TXDMA``). The receive DMA runs
in circular mode into a buffer of ``CONFIG_GD32H7_SERIAL_RXDMA_BUFFER_SIZE``
bytes (256 by default). The driver hands the received bytes to the serial
driver at half and full buffer and when the line goes idle, so a short
frame is delivered as soon as it ends. The console never uses DMA. At
2 Mbit/s, while ``dd`` receives 1 MB, there are about 560 DMA interrupts
per second and the idle task keeps more than 90% of the CPU; without DMA
there are about 143000 USART interrupts per second and the idle task keeps
about 13%.

sdcard
------

The ``eeprom`` configuration plus an SD card on SPI3 as ``/dev/mmcsd0``
(``CONFIG_MMCSD_SPI``) with the FAT file system. The board has no SD card
slot: an SD card module is wired to the pins in the table below.

============ ============================ ==================================
SD card      MCU pin                      Header
============ ============================ ==================================
CS           PE11 (GPIO)                  JP4 D10
DI (MOSI)    PE14, SPI3_MOSI (AF5)        JP4 D11
DO (MISO)    PE13, SPI3_MISO (AF5)        JP4 D12
CLK          PE12, SPI3_SCK (AF5)         JP4 D13
============ ============================ ==================================

The kernel clock of SPI3 is CK_IRC64MDIV (64 MHz), so the card is
initialized at 250 kHz and then runs at 16 MHz. The exchanges of 16
frames or more are moved by DMA (``CONFIG_GD32H7_SPI_DMA``)::

    nsh> mount -t vfat /dev/mmcsd0 /mnt
    nsh> ls -l /mnt
    nsh> dd if=/dev/mmcsd0 of=/dev/null bs=4096 count=256

Reading the raw device runs at about 1.6 MiB/s.

sdio
----

The ``eeprom`` configuration plus an SD card on SDIO1 as ``/dev/mmcsd0``
(``CONFIG_MMCSD_SDIO``), 4-bit bus, with the FAT file system. SDIO0 is not
usable on this board: its pins carry the LEDs. An SD card module is wired
to the pins in the table below.

============ ============================ ==================================
SD card      MCU pin                      Header
============ ============================ ==================================
CLK          PD6, SDIO1_CK (AF11)         JP11 pin 12
CMD          PD7, SDIO1_CMD (AF11)        JP11 pin 13
D0           PG9, SDIO1_D0 (AF11)         JP11 pin 14
D1           PG10, SDIO1_D1 (AF11)        JP11 pin 15
D2           PG11, SDIO1_D2 (AF10)        JP11 pin 16
D3           PG12, SDIO1_D3 (AF10)        JP11 pin 17
VCC          3V3                          JP5 pin 4
============ ============================ ==================================

The kernel clock of SDIO1 is PLL1R (200 MHz); the card is identified at
400 kHz and then runs at 25 MHz. The internal DMA of the SDIO moves the
data. Requests that it cannot reach or that are not aligned to the cache
line go through a 16 KB bounce buffer
(``CONFIG_GD32H7_SDIO_IDMA_BOUNCE_BLOCKS=32``), and the FAT sector buffers
come from a DMA pool (``CONFIG_FAT_DMAMEMORY``). The data cache is in
write-back mode::

    nsh> mount -t vfat /dev/mmcsd0 /mnt
    nsh> dd if=/mnt/file.wav of=/dev/null bs=32768
    nsh> dd if=/mnt/file.wav of=/mnt/copy.wav bs=32768
    nsh> cmp /mnt/file.wav /mnt/copy.wav

Reading an 8 MB file runs at about 9.5 to 10 MB/s and writing it at about
2.4 to 3 MB/s. The 50 MHz high speed mode (``CONFIG_GD32H7_SDIO1_SD_HS_MODE``)
reads at about 17 MB/s, but with the card module on flying wires the card
reported command CRC errors (R1 COM_CRC_ERROR) while reading some files,
so this configuration does not enable it. The GigaDevice examples also
run the high speed mode at 25 MHz.

sht3x
-----

The ``nsh`` configuration plus I2C3 as ``/dev/i2c3``, the ``i2c`` tool and
a Sensirion SHT3x temperature and humidity sensor at address 0x44 as
``/dev/temp0``, on the pins in the table below. The pins have the internal
pull-ups enabled; a sensor module with its own pull-ups is needed for the
higher bus speeds.

============ ============================ ==================================
SHT3x pin    MCU pin                      Header
============ ============================ ==================================
SCL          PD12, I2C3_SCL (AF4)         JP4 D15
SDA          PD13, I2C3_SDA (AF4)         JP4 D14
ADDR         GND (address 0x44)
============ ============================ ==================================

The ``sht3x`` example reads the sensor once a second until the board is
reset::

    nsh> i2c dev -b 3 0x03 0x77
    nsh> sht3x

The ``i2c`` tool starts on bus 0, which does not exist on this board:
give ``-b 3`` to its first command after the boot.

socketcan
---------

The ``nsh`` configuration plus SocketCAN on CAN0 (``can0``) and CAN1
(``can1``), with the ``candump`` and ``cansend`` tools. The controllers run
CAN FD at 125 kbit/s in the arbitration phase, sampled at 87 %, and
1 Mbit/s in the data phase, sampled at 80 %. The board has no CAN
transceiver: a 3.3 V transceiver (SN65HVD230, TJA1051T/3 or similar) is
wired to the pins in the table below, with its mode pin in normal mode.

============ ============================ ==================================
Signal       MCU pin                      Header
============ ============================ ==================================
CAN0 TX      PB9, CAN0_TX (AF9)           JP11 pin 28
CAN0 RX      PB8, CAN0_RX (AF9)           JP11 pin 27
CAN1 TX      PB6, CAN1_TX (AF9)           JP11 pin 24
CAN1 RX      PB5, CAN1_RX (AF9)           JP11 pin 23
VCC          3V3                          JP5 pin 4
GND          GND                          JP5 pin 6
============ ============================ ==================================

The bus needs a 120 ohm termination at each end. To send and receive a
classic frame and a CAN FD frame with bit rate switch::

    nsh> ifup can0
    nsh> candump can0 &
    nsh> cansend can0 123#DEADBEEF
    nsh> cansend can0 321##1.00112233445566778899AABBCCDDEEFF

``CONFIG_GD32H7_CANn_BITRATE``, ``CONFIG_GD32H7_CANn_SAMPLEP``,
``CONFIG_GD32H7_CANn_DATA_BITRATE`` and ``CONFIG_GD32H7_CANn_DATA_SAMPLEP``
set the timing of each controller. With CAN FD every node of the bus must
use the same arbitration phase sample point, because the switch to the
data bit rate happens there. With the board at 80 % and a CANable 2
adapter at 87.5 %, the adapter missed data bits of the frames sent by the
board with bit rate switch: every frame arrived, but only after
retransmissions, and the transmit error counter of the board rose.

The CAN clock is APB2 (300 MHz) by default, APB2 / 2 (150 MHz) or the
HXTAL (25 MHz); the bit rates must be whole divisions of it. The
transmitter delay compensation is enabled when its offset, the data
phase sample point, fits in 31 CAN clocks, and the measured delay plus
the offset must fit in 63. The loop delay of the transceiver on this
bench is 113 to 123 ns (34 to 37 clocks at 300 MHz, read back from
``CAN_FDCTL``), so at 300 MHz the compensation cannot work, and at
5 Mbit/s the board checks its own data bits at the sample point, 160 ns
into the bit. That margin depends on the bus: with a recessive edge
delayed up to 160 ns, 20 frames of 64 bytes arrived but the transmit
error counter of the board rose to about 150; after the bus was rewired
the recessive edge came 120 to 130 ns late and the counter stayed at 0.
With ``CONFIG_GD32H7_CAN_CLKSRC_APB2DIV2`` the compensation is on at
5 Mbit/s and the first bus also ends with the counter at 0; 800 kbit/s
and 4 Mbit/s are not whole divisions of 150 MHz.

With bit rate switch the data phase starts at the arbitration phase
sample point of the BRS bit, which each node places to one arbitration
time quantum, so that quantum must stay well under a data bit. At
10 kbit/s the arbitration phase has at most about 110 quanta (100 at
87 %), so the quantum is 1 us: with a 1 Mbit/s data phase every frame
with bit rate switch failed with data phase errors, while 15 kbit/s
(quantum 0.67 us) with 1 Mbit/s and 10 kbit/s with 500 kbit/s passed.

With CAN FD the controller has 3 transmit and 4 receive
mailboxes, without it 8 and 16. ``CONFIG_GD32H7_CAN_LOOPBACK`` puts the
controllers in internal loopback, without a transceiver; there each frame
sent shows twice in ``candump``, once from the loopback of the network
stack and once from the controller.

With ``CONFIG_NET_CAN_ERRORS`` the driver reports the bus errors and the
changes of the controller state (error warning, error passive, bus-off,
restarted) as CAN error frames, with the transmit and receive error
counters in bytes 6 and 7. The controller leaves bus-off by itself. To
show them::

    nsh> candump -e can0,#1FFFFFFF &

A frame that is not sent in 100 ms
(``CONFIG_NET_CAN_RAW_DEFAULT_TX_DEADLINE``) is aborted and its mailbox is
freed, so a bus without any other node does not block the transmission.
The driver reads the time with the resolution of the system tick (10 ms),
so the abort comes up to two ticks after the deadline. Keep the deadline
longer than the time the frames wait in the TX mailboxes: with 500 us, less
than one 8-byte frame at 125 kbit/s, a frame still waiting when a tick
passes is aborted, and a stream of 20000 frames lost 14 of them.

usbhost
-------

NuttShell with the USB host on the USBHS0 mini-AB connector (CN3), with
mass storage and hub support. A flash drive appears as ``/dev/sda``::

    nsh> mount -t vfat /dev/sda /mnt
    nsh> ls /mnt

The host runs at full speed (12 Mbit/s): a high-speed device enumerates at
full speed. Use a mini-AB to USB-A receptacle (OTG) adapter.

Power the board from an external supply when a USB device is connected to
CN3. Powered only from the GD-Link USB connector (CN100), the board may
reset when the flash drive draws its current, and the debug probe loses
the target.

usbnet
------

NuttShell with the USB host and the CDC/ECM class, for USB Ethernet
adapters that implement CDC/ECM. Composite devices are supported, and the
Realtek RTL8153 adapters are switched to their second USB configuration,
which is the CDC/ECM one, and the ASIX AX88179A adapters to their third one
(``board_usbhost_select_configuration()``). The
interface appears as ``eth0`` when the adapter is plugged in; the network
initialization runs in its own thread, so the boot does not wait for it.
Ask for an address and test with::

    nsh> ifconfig eth0 dhcp
    nsh> ping 8.8.8.8

usbnsh
------

NuttShell on a CDC/ACM USB device on CN3 instead of USART0. Connect CN3 to
the PC with a mini-B cable: the board enumerates as 0525:a4a7 at high
speed (480 Mbit/s) and the console is a ``/dev/ttyACMx`` port on Linux. Press Enter a
few times to get the prompt.

zmodem
------

The ``usbhost`` configuration plus the Zmodem ``rz`` and ``sz`` commands on
the console (USART0), to move files between the host PC and a flash drive
on CN3 without removing it. The board has no SD card slot. Files are
received into and sent from ``/mnt``. As in ``usbhost``, power the board
from an external supply. Mount the flash drive first::

    nsh> mount -t vfat /dev/sda /mnt

To send a file from the PC to the board, start ``rz`` on the board, leave
the serial terminal and run ``sz`` on the PC (Linux, ``lrzsz`` package)::

    nsh> rz
    $ sz -b --zmodem file.bin < /dev/ttyUSB0 > /dev/ttyUSB0

To get a file from the board, run ``sz /mnt/file.bin`` on the board and
``rz -b --zmodem < /dev/ttyUSB0 > /dev/ttyUSB0`` on the PC. The console
has no RTS/CTS, so the configuration enlarges the USART0 receive buffer to
4096 bytes. The Zmodem packet buffer is 1024 bytes because ``sz`` sends
1024-byte data subpackets; with the default of 512 the transfer aborts.
At 115200 baud a 1 MB file takes about 95 s.

Status
======

The port runs on the board. Validated on hardware:

- the console on USART0 and the system timer (``sleep 60`` takes 60.1 s
  measured on the PC);
- the heap in the AXI SRAM, SRAM0/1 and the DTCM;
- the free and the window watchdogs (both reset the chip), the TRNG, the
  CRC unit and the RTC;
- the CAU and the HAU (``crypto`` configuration);
- the USB host with a flash drive (``usbhost``, ``zmodem``), the USB
  device as CDC/ACM at full and high speed, with and without
  ``CONFIG_GD32H7_USBDEV_DMA`` (``usbnsh``), and as CDC/NCM at full and
  high speed, with TCP in both directions (``cdcncm``);
- CMP0 against VREFINT and VREFINT / 2, with DAC0 OUT0 wired to PB0: the
  same thresholds in each sweep and one ``poll()`` wake-up per edge with
  the low hysteresis;
- the OSPI0 with a GD25Q128E: LittleFS (``littlefs``) and the
  memory-mapped mode (``ospimmap``);
- the ADC and the DAC (``analog``), with TIMER5/6 triggers through TRIGSEL
  and with DMA;
- I2C3 with a SHT3x sensor (``sht3x``) and with a FT24C256A EEPROM moved
  by DMA (``eeprom``);
- SPI3 with an SD card, by polling and by DMA (``sdcard``);
- SDIO1 with an SD card, by DMA, with the data cache in write-back mode
  (``sdio``);
- I2S5 with a MAX98357A amplifier, playing WAV files from the SD card
  (``audio``);
- TIMER2 as a quadrature encoder (``qencoder``), counting exactly in both
  directions up to 100 kHz and beyond the 16-bit range;
- USART1 in RS485 mode with a MAX485 and the DE driven by the USART:
  Modbus RTU slave (1000 cycles of a 120 register write and a 125 register
  read, without errors) and master (100 reads) against a PC
  (``rs485``, ``modbus_slave``, ``modbus_master``);
- USART1 DE on the pins with a logic analyzer: one bit before and after
  the frame at 115200 bit/s and 2 Mbit/s, one window for a 32-byte burst,
  no edge on the receive line while DE is high, and DE low from the end of
  ``gd32h7_lowsetup()`` through 12 open, send and close cycles; with this
  DE handling, 200 Modbus slave cycles and 100 master reads without
  errors;
- USART1 Rx and Tx by DMA (``rs485``): 1 MB in each direction and 200
  open, receive and close cycles at 2 Mbit/s, and 1000 Modbus slave cycles
  at 38400 bit/s, 921600 bit/s and 2 Mbit/s, without loss;
- CAN0 against a CANable 2 adapter at 500 kbit/s and 2 Mbit/s: classic
  frames, CAN FD frames with and without bit rate switch up to 64 bytes,
  and 200 frames in a row without loss (``socketcan``);
- CAN0 and CAN1 against each other on one bus (two transceivers), in
  both directions, each with classic standard, extended and remote
  frames and 12 CAN FD frames of 64 bytes, with the error counters at 0:
  20, 50, 100, 125, 250, 500 and 800 kbit/s and 1 Mbit/s with 1 Mbit/s
  data, 500 kbit/s with 2, 4 and 5 Mbit/s data, 1 Mbit/s with 4 Mbit/s
  data, and 500 kbit/s and 1 Mbit/s with 5 Mbit/s data on the APB2 / 2
  clock (``socketcan`` with ``CONFIG_GD32H7_CANn_*BITRATE``). 10 kbit/s
  works without bit rate switch (see above);
- CAN0 against the CANable 2 at the same rates where the adapter has
  them (it has no 10 kbit/s, no 800 kbit/s and only 2 and 5 Mbit/s data);
  8 Mbit/s is not a whole division of the CAN clock and ``ifup`` fails;
- CAN0 error reporting with ``CONFIG_NET_CAN_ERRORS`` (``candump -e``):
  no acknowledgement, error warning and error passive with the counters,
  bit and stuff errors, bus-off and the automatic recovery, and the
  abort of a frame not sent by its TX deadline;
- the LEDs (``leds``) and the K2 key (``buttons``);
- ``ostest``.

Not validated yet: ``usbnet``.
VBAT has no battery on this board, so the RTC keeps the date across
resets but not when the board is powered off. The ADC, the DAC, the I2C,
the SPI, the SDIO, the I2S and the USART (``rs485``) use DMA; the USB,
the OSPI and the CAN do not. SPI0 to SPI2, SPI4 and SPI5, and I2S0 to
I2S2, are built but not tested on hardware. The internal flash and the
high-speed mode of the USB host are not supported yet.
