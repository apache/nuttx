==============
GD32H779I-EVAL
==============

.. tags:: arch:arm, chip:gd32h7, vendor:gigadevice

The GigaDevice GD32H779I-EVAL is an evaluation board for the GD32H779IWK7
(Cortex-M7 at 600 MHz, BGA176), with 2 MB of code flash (CNVM), 7.5 MB of
extended flash (ECNVM) and 1024 KB of SRAM.

.. figure:: gd32h779i-eval.jpg
   :align: center
   :width: 450px

   GD32H779I-EVAL V1.1 with the LCD and an OV2640 camera module.

Many pins of the MCU go to more than one circuit of the board, and jumpers
select which one. Each configuration below lists the jumpers it needs.

.. note::

   The pins and the jumper positions come from the schematic V1.0. They were
   checked on a board V1.1 for the functions listed as validated in
   `Status`_. Compare the jumper numbers with the silkscreen of the board.

Features
========

- GD32H779IWK7 MCU, 25 MHz crystal (HXTAL), 32.768 kHz crystal (LXTAL)
- Core supplied by an external 0.9 V regulator (bypass mode). The supply is
  left in its reset configuration (``CONFIG_GD32H7_PMU_RESET``)
- Two LEDs, three user keys and a reset key
- CH340E USB to serial bridge on the CN4 connector
- On-board GD-Link debugger (CN100)
- AT24C02C EEPROM, 256 bytes, on I2C2
- Micro SD card socket on SDIO0
- IS42S32800G SDRAM, 32 MB, on a 32-bit bus
- GD25Q16C SPI NOR flash, 2 MB, on SPI5
- GD25X512ME octal SPI NOR flash, 64 MB, on OSPI0
- USB Type-C connector (CN2) on USBHS0, used as a USB device
- USB Type-C connector (CN3) on USBHS1, used as a USB device or host
- Connector for a 480 x 272 LCD with a 24-bit RGB interface and a touch panel
  (JP30)
- Connector for a camera module with an 8-bit parallel bus (JP27)
- Three CAN FD ports (JP12, JP13 and JP14), each one with a MCP2562FD
  transceiver and a 120 ohm termination
- A 1 kohm trimmer (VR1) on an input of ADC2, and the two outputs of DAC0 on
  pin headers
- Two 10/100 Mbit/s Ethernet ports, on ENET0 and ENET1, each one with a
  DP83848 PHY in RMII mode and its own 50 MHz oscillator
- CS4344 audio DAC (U13) on I2S1, with the headphone jack J2
- CS4344 audio DAC (U14) on SAI1, with the headphone jack J3
- Two MP34DT06J PDM microphones (U11 and U12) on HPDF

Pin mapping
===========

============ ============================ ==================================
Function     Pins                         Notes
============ ============================ ==================================
Console      PA9 (TX), PA10 (RX), AF7     USART0, to the CH340E, 115200 8N1
LED1         PE2                          Active high
LED2         PH7                          Active high, shared with I2C2 SCL
Key Wakeup   PA0                          High when pressed, EXTI line 0
Key Tamper   PC13                         Low when pressed, EXTI line 13
Key User     PF8                          Low when pressed, EXTI line 8,
                                          shared with the SDRAM
EEPROM       PH7 (SCL), PH8 (SDA)         I2C2, address 0x50
Micro SD     PC12 (CK), PD2 (CMD),        SDIO0, 50 MHz. The card detect
             PC8 to PC11 (D0 to D3)       contact is not connected
SPI flash    PG13 (SCK), PG12 (MISO),     SPI5, AF5. The chip select is
             PG14 (MOSI), PA0 (CS)        the GPIO PA0, shared with the
                                          Wakeup key
NOR flash    PA3 (SCK), PB6 (CSN),        OSPI0. DQS is on PB2, not used
             PD11, PD12, PB13, PD13 (IO0  by the driver
             to IO3), PD4 to PD7 (IO4 to
             IO7), PC5 (reset)
SDRAM        See ``board.h``              EXMC device 0, at 0xc0000000
USB0         PA11 (DM), PA12 (DP)         USBHS0, on CN2, without jumpers
USB1         PB14 (DM), PB15 (DP), PB10   USBHS1, on CN3. PB15 is shared with
             (5 V switch for the host)    the SDRAM and PB10 with the LCD
LCD          See ``board.h``              TLI. R5 is on PA9 (console TX)
Backlight    PC4                          Active high
Touch        PG14 (SDA), PG12 (SCL), PG13 I2C by software, address 0x5d. RST is
             (INT), PA0 (RST)             shared with the Wakeup key
Camera       PH6 (XCLK), PH7 (SCL), PH8   DCI, TIMER0 CH0 and I2C2, address
             (SDA), PE3 (PIXCLK), PA4     0x30. PH14 and PH8 are shared with
             (HSYNC), PB7 (VSYNC), PC6,   the SDRAM
             PA10, PC8, PC9, PH14, PB6,
             PE5, PE6 (D0 to D7)
CAN0         PH13 (TX), PH14 (RX), AF9    On JP13, shared with the SDRAM and
                                          the camera
CAN1         PB4 (TX, AF4), PB5 (RX, AF9) On JP12, shared with the LCD
CAN2         PF7 (TX), PF6 (RX), AF2      On JP14, shared with the SDRAM
ADC1         PA5 (IN19)                   On JP8-11, shared with DAC0 OUT1
                                          and the LCD
ADC2         PC2_C (IN0), PC3_C (IN1)     Dedicated analog pads. IN0 is the
                                          wiper of VR1 (TP2), IN1 is on
                                          JP7-34
DAC0         PA4 (OUT0), PA5 (OUT1)       OUT0 on JP8-10, shared with the
                                          camera. OUT1 on JP71-2, shared
                                          with the LCD
ENET0        PA1 (REF_CLK), PA2 (MDIO),   RMII, AF11, PHY address 1.
             PA7 (CRS_DV), PB11 (TX_EN),  PC4 is shared with the backlight,
             PB12, PG12 (TXD0, TXD1),     PG12 with the touch panel and PC5
             PC1 (MDC), PC4, PC5 (RXD0,   with the octal flash
             RXD1)
ENET1        PC12 (REF_CLK), PC6 (MDIO),  RMII, PHY address 2. PC7 is AF0,
             PD2 (CRS_DV), PC7 (TX_EN),   PD4 and PD5 AF9, the others AF6.
             PG13, PG14 (TXD0, TXD1),     PC12 and PD2 are shared with SDIO0,
             PG6 (MDC), PD4, PD5 (RXD0,   PC6 with the camera, PD4 and PD5
             RXD1)                        with the octal flash
Audio (J2)   PD3 (CK), PB9 (WS), PC3      I2S1, AF5, to the CS4344 (U13).
             (SD), PC6 (MCK)              PD3 and PB9 are shared with the
                                          LCD, PC3 with the SDRAM, PC6 with
                                          ENET1 and the camera
Audio (J3)   PH2 (SCK), PH3 (MCLK), PG9   SAI1 audio block 1, AF10, to the
             (FS), PG10 (SD)              CS4344 (U14). PH2 and PH3 are
                                          shared with the LCD, PG9 and PG10
                                          with the SDRAM
Microphones  PB0 (CKOUT), PB1 (DATA), AF6 HPDF channels 1 and 0, shared with
                                          the LCD (G1 and G0)
Wi-Fi        PA15 (TX), PB3 (RX), AF11,   UART6 on JP10 to a co-processor.
             PB8 (reset)                  PA15 and PB8 are shared with the
                                          LCD
============ ============================ ==================================

Jumpers
=======

Change the jumpers with the board powered off.

These jumpers are needed by all the configurations. ``audio``, ``fb``,
``esphosted-uart``, ``lvgl``, ``lvglcam``, ``netnsh``, ``socketcan``,
``spiflash``, ``usbhost`` and ``usbnsh`` have the console on the USB connector
CN2 and only need JP2.
``cdcncm`` and ``rndis`` have a Telnet session on CN2 and need JP36 and JP22
only for the console on CN4:

======== ======================== ==========================================
Jumper   Position                 Function
======== ======================== ==========================================
JP2      2-3                      Boot from the flash
JP36     Pin 2 to JP37            PA9 to the CH340E (console TX)
JP22     2-3                      PA10 to the CH340E (console RX)
======== ======================== ==========================================

JP37 is a single pin next to JP36.

These jumpers connect the LEDs and the keys. Tamper and LED1 have no jumper:

======== ======================== ==========================================
Jumper   Position                 Function
======== ======================== ==========================================
JP19     1-2                      PH7 to LED2
JP26     2-3                      PA0 to the Wakeup key
JP61     2-3                      PF8 to the User key
======== ======================== ==========================================

Some functions need the same jumper in different positions, so they cannot
be used together:

======== ============================== ====================================
Jumper   Position 1-2                   Position 2-3
======== ============================== ====================================
JP19     LED2                           ``eeprom``, ``lvglcam`` (I2C2 SCL)
JP20     ``lvglcam`` (D3)               ``sdio``, ``audio`` (D1)
JP21     ``lvglcam`` (D2)               ``sdio``, ``audio`` (D0)
JP22     ``lvglcam`` (D1)               Console RX
JP23     ``lvgl`` (touch SDA),          ``netnsh`` (ENET1 TXD1)
         ``spiflash`` (MOSI)
JP24     ``lvgl`` (touch SCL),          ``netnsh`` (ENET0 TXD1)
         ``spiflash`` (MISO)
JP25     ``lvgl`` (touch INT),          ``netnsh`` (ENET1 TXD0)
         ``spiflash`` (SCK)
JP26     ``lvgl`` (touch RST),          Wakeup key
         ``spiflash`` (CS)
JP28     ``fb`` (backlight)             ``netnsh`` (ENET0 RXD0)
JP29     LCD                            ``netnsh`` (ENET0 MDIO)
JP31     ``fb`` (R0)                    ``audio`` (SAI1 SCK)
JP32     ``fb`` (R1)                    ``audio`` (SAI1 MCLK)
JP33     ``fb``                         ``netnsh`` (ENET0 REF_CLK)
JP35     ``fb`` (R4)                    ``analog`` (DAC0 OUT1)
JP36     ``fb`` (R5)                    None. Pin 2 to JP37: console TX
JP38     ``fb`` (R6)                    ``netnsh`` (ENET1 REF_CLK). Pin 2
                                        to JP44: ``sdio``, ``audio`` (CK)
JP39     ``fb``                         ``netnsh`` (ENET1 MDC)
JP40     ``fb`` (B1)                    ``sdio``, ``audio`` (D2)
JP41     ``fb`` (B2)                    ``littlefs`` (IO6)
JP43     ``fb`` (B4)                    ``netnsh`` (ENET1 CRS_DV). Pin 2
                                        to JP45: ``sdio``, ``audio`` (CMD)
JP46     ``fb`` (B5)                    ``socketcan`` (CAN1 RX)
JP47     ``fb`` (B7)                    ``audio`` (I2S1 WS)
JP48     ``fb`` (G0)                    ``audio`` (microphone data)
JP49     ``fb`` (G1)                    ``audio`` (microphone clock)
JP51     ``fb`` (G4)                    ``usbhost`` (5 V switch)
JP52     ``fb``                         ``netnsh`` (ENET0 MDC)
JP53     ``fb``                         ``netnsh`` (ENET1 TX_EN)
JP54     ``fb`` (G7)                    ``audio`` (I2S1 CK)
JP55     ``fb``                         ``netnsh`` (ENET0 CRS_DV)
JP56     ``sdram`` (D11)                ``usbhost`` (USB1 DP)
JP57     ``socketcan`` (CAN0 TX)        ``sdram`` (D21)
JP58     ``socketcan`` (CAN0 RX).       ``sdram`` (D22)
         Pin 2 to JP70: ``lvglcam``
         (D4)
JP59     ``sdram`` (D24)                ``socketcan`` (CAN2 RX)
JP60     ``sdram`` (D25)                ``socketcan`` (CAN2 TX)
JP61     ``sdram`` (D26)                User key
JP62     ``sdram`` (D30)                ``audio`` (SAI1 FS)
JP63     ``sdram`` (D31)                ``audio`` (SAI1 SD)
JP64     ``sdram`` (NBL2)               ``sdio``, ``audio`` (D3)
JP65     ``sdram`` (D16)                ``eeprom``, ``lvglcam`` (I2C2 SDA)
JP66     ``sdram`` (SDCKE0)             ``audio`` (I2S1 SD)
JP69     ``lvglcam`` (D5)               ``littlefs`` (CSN)
JP72     ``netnsh`` (ENET0 RXD1)        ``littlefs`` (flash reset)
JP73     ``netnsh`` (ENET1 RXD0)        ``littlefs`` (IO4)
JP75     ``netnsh`` (ENET1 RXD1)        ``littlefs`` (IO5)
JP77     ``netnsh`` (ENET1 MDIO)        ``lvglcam`` (D0). Removed, pin 2
                                        to JP78: ``audio`` (I2S1 MCK)
======== ============================== ====================================

Flashing
========

The on-board GD-Link is a CMSIS-DAP probe. Use a tool that supports the
GD32H779IWK7, for example one that takes the flash algorithm of the
GigaDevice GD32H77x_78x device pack, and write ``nuttx.hex`` or ``nuttx``.

NuttX is linked at 0x08000000, the start of the CNVM. Two option bytes of the
MCU matter here:

- ``BOOT_ADDR0`` must be 0x0800. The board used for this port came with
  0x0801, and then the MCU starts from 0x08010000 and does not run NuttX.
- The board came with the mirror of the CNVM in the ECNVM enabled. At
  power-on, but not at a reset, the MCU restores the CNVM from that copy
  where they differ. Erasing the CNVM does not erase the copy. If the board
  runs NuttX after a reset but not after a power cycle, the copy (at
  0x08700000) still has the old sectors: erase them as well.

Configurations
==============

Each configuration is selected with::

    $ ./tools/configure.sh gd32h779i-eval:<configuration>

analog
------

The ``nsh`` configuration plus ADC2 as ``/dev/adc0``, ADC1 as ``/dev/adc1``,
DAC0 as ``/dev/dac0``,
the temperature sensor of the chip (LPDTS) as ``/dev/uorb/sensor_temp0`` and
the comparator CMP0 as ``/dev/comp0``, with the ``adc``, ``dac``,
``sensortest`` and ``comp`` examples.

Each conversion of ADC2 reads two channels: channel 0 is PC2_C, the wiper of
the trimmer VR1, and channel 1 is PC3_C, on the extension header JP7 (pin 34,
with GND on pin 36). The channel 0 of DAC0 is OUT0 on PA4, on the extension
header JP8 (pin 10, with GND on pin 8), and the channel 1 is OUT1 on PA5, on
JP71 (pin 2, with GND on pin 1). The reference of both is VREF, which JP76
connects to VDDA (3.3 V).

Each conversion of ADC1 reads three channels: channel 19 is PA5, on JP8
(pin 11), which is also the output OUT1 of DAC0, then the internal channels
VREFINT (17) and VBAT / 4 (16). The DAC output can thus be read back without
a wire.

======== ======================== ==========================================
Jumper   Position                 Function
======== ======================== ==========================================
JP35     2-3                      PA5 to DAC0 OUT1 (JP71)
JP76     Closed                   VREF to VDDA
======== ======================== ==========================================

``adc`` starts the conversions by software, and ``dac`` turns the output off
when it closes the device, so the last argument keeps the value on the pin for
1.5 s, or 3 s below, while ADC1 reads it::

    nsh> adc -n 4
    nsh> dac -c 1 put 2048 1500
    nsh> dac -c 1 put 2048 3000 &
    nsh> adc -p /dev/adc1 -n 4

The temperature of the die needs no jumper::

    nsh> sensortest -n 10 temp0

On the board V1.1 the wiper of VR1 goes from 0.65 V to 2.2 V, not from 0 V to
VREF.

CMP0 compares PB2, on the extension header JP8 (pin 18), with half of VREFINT,
about 0.6 V, with the low hysteresis. To drive it with DAC0 OUT1, connect JP8
pin 11 (PA5) to JP8 pin 18; JP8 pin 11 is PA5 itself, whatever the position
of JP35. Its output goes to 1 when PB2 rises above about 0.6 V, and back to 0
about 10 mV lower.

audio
-----

The ``sdio`` configuration with the console on the USB connector CN2, plus the
CS4344 DAC (U13) of the headphone jack J2 as ``/dev/audio/pcm0``, the CS4344
DAC (U14) of the headphone jack J3 as ``/dev/audio/pcm1`` and the two
microphones as ``/dev/audio/pcm_in0``. ``nxplayer`` plays WAV files from the
micro SD card, ``nxrecorder`` records the microphones to it, and Zmodem
(``rz`` and ``sz``) copies files between the PC and the card.

I2S1 sends the samples by DMA in the MSB-justified standard, with the master
clock (MCK) that the CS4344 needs, at 256 times the sample rate. Its kernel
clock is PLL2P at 135.23 MHz: 48 kHz runs at 48.02 kHz and 44.1 kHz at
44.02 kHz. The files must be stereo, with samples of 16 or 32 bits.

SAI1 sends to J3 by DMA, from its audio block 1, in the same MSB-justified
format and with the master clock (MCLK) at 256 times the sample rate. It also
takes its kernel clock from PLL2P and divides it by 256 times an integer:
48 kHz runs at 48.02 kHz, 44.1 kHz at 44.02 kHz and 16 kHz at 16.006 kHz.
The files can be mono, sent to both sides, or stereo, with samples of 16 or
32 bits. On both jacks the ``cs4344`` driver accepts 16, 22.05, 32, 44.1 and
48 kHz.

The two microphones share the clock CKOUT (PB0) and the data line (PB1). U12
has its L/R pin on GND and gives the left channel, on the rising edge of the
clock; U11 has it on 3.3 V and gives the right channel, on the falling edge.
The HPDF takes CKOUT from PLL2P, and picks the divider and the oversampling of
its Sinc4 filters to keep CKOUT between 1.2 and 3.25 MHz, the range of the
microphones: 16 kHz runs at 16.003 kHz, with CKOUT at 2.70 MHz, and 48 kHz at
48.02 kHz. A first order filter removes the DC offset that the microphones
give when they start. The recordings can be mono (the left microphone) or
stereo, with samples of 16 or 32 bits. The configuration multiplies the
samples by 64 (``CONFIG_GD32H7_HPDF_GAIN=6``) to record sounds some distance
away from the board: lower it if loud sounds close to the microphones
saturate.

======== ======================== ==========================================
Jumper   Position                 Function
======== ======================== ==========================================
JP38     Pin 2 to JP44            PC12 to the SD card CK
JP43     Pin 2 to JP45            PD2 to the SD card CMD
JP21     2-3                      PC8 to the SD card D0
JP20     2-3                      PC9 to the SD card D1
JP40     2-3                      PC10 to the SD card D2
JP64     2-3                      PC11 to the SD card D3
JP54     2-3                      PD3 to I2S1 CK
JP47     2-3                      PB9 to I2S1 WS
JP66     2-3                      PC3 to I2S1 SD
JP77     Removed, pin 2 to JP78   PC6 to I2S1 MCK
JP31     2-3                      PH2 to SAI1 SCK
JP32     2-3                      PH3 to SAI1 MCLK
JP62     2-3                      PG9 to SAI1 FS
JP63     2-3                      PG10 to SAI1 SD
JP48     2-3                      PB1 to the microphone data
JP49     2-3                      PB0 to the microphone clock
======== ======================== ==========================================

JP44, JP45 and JP78 are single pins next to JP38, JP43 and JP77. The SDRAM,
the LCD, ENET1 and the camera cannot be used together with the audio: they
need some of these jumpers in other positions.

To play a file on J2, then on J3::

    nsh> mount -t vfat /dev/mmcsd0 /mnt
    nsh> nxplayer
    nxplayer> play /mnt/music.wav
    nxplayer> device pcm1
    nxplayer> play /mnt/music.wav
    nxplayer> q

To record the two microphones at 48 kHz until ``stop``::

    nsh> nxrecorder
    nxrecorder> device /dev/audio/pcm_in0
    nxrecorder> record /mnt/rec.wav 2 16 48000
    nxrecorder> stop
    nxrecorder> q

``nxrecorder`` needs the ``.wav`` extension, but it writes the samples alone,
without the header of a WAV file: open the recording on the PC as raw data
(2 channels, 16-bit little endian, 48 kHz). The PCM decoder in front of the
CS4344 needs that header, so ``nxplayer`` does not play the recording and
``playraw`` does not play on this board.

``rz`` on the board receives a file sent by ``sz`` on the PC and writes it to
``/mnt``, and ``sz /mnt/rec.wav`` on the board sends a file to ``rz`` on the
PC.

cdcncm
------

A CDC/NCM USB device (USB Ethernet) on CN2, with the NuttShell over Telnet.
Connect CN2 to the PC: the board enumerates as 0525:a4a1 at high speed, the PC
uses its CDC/NCM driver (``cdc_ncm`` on Linux) and the board is ``eth0`` with
the address 192.168.7.2. Give the interface of the PC an address in the same
subnet and open a session::

    $ sudo ip addr add 192.168.7.1/24 dev <interface>
    $ ping 192.168.7.2
    $ telnet 192.168.7.2
    nsh> ping 192.168.7.1

The Telnet server asks for no password. The USB port needs no jumper other than
JP2. The console is also on USART0 (CN4), with the same jumpers as ``nsh``, but
it is not necessary: the Telnet session works without them.

To use CN3 instead, disable ``CONFIG_GD32H7_USBHS0``, enable
``CONFIG_GD32H7_USBHS1`` and put JP56 in the position 2-3.

crypto
------

The ``nsh`` configuration plus the CAU, the HAU and the PKCAU through
``/dev/crypto``, and the crypto tests. It does not register ``/dev/rtc0``, and
it needs the common jumpers only::

    nsh> aescbc
    nsh> aesctr
    nsh> hash
    nsh> hmac
    nsh> rsa
    nsh> ecdsa -s SECP256R1
    nsh> ecdh

The HAU has no SHA-384 and SHA-512, so ``hmac`` reports a failure in them.

drivers
-------

The ``nsh`` configuration with the octal flash on OSPI0 and the drivers of
blocks that the board does not use otherwise:

- ``/dev/otp`` (OTP, read only), ``/dev/ecnvm`` (the start of the extended
  flash as an MTD device) and the reset cause for ``resetcause``.
- ``/dev/timer5``, ``/dev/timer6`` and ``/dev/timer50`` (``timer``
  example), and ``/dev/oneshot51`` (``oneshot`` example).
- ``/dev/hwsem``, ``/dev/fac``, ``/dev/ctc`` and ``/dev/cpdm0`` to
  ``/dev/cpdm3``. Only CPDM2, the clock phase delay module of OSPI0, runs:
  the others belong to SDIO0, SDIO1 and OSPI1, which have no clock here, and
  answer ``-ENODEV``.
- The IPA and the RTDEC0 of OSPI0, for the code that uses them.
- ``/dev/edim``, ``/dev/rdcm``, ``/dev/gpsi``, ``/dev/mdio``,
  ``/dev/edout`` and the S/PDIF receiver as ``/dev/i2schar0``.

The last group needs hardware that the board does not have, on pins of blocks
that this configuration leaves off: the GPSI on PE3 (PIXCLK), PC6, PC7, PC8,
PC9, PH14, PD3, PE5 and PE6 (D0 to D7), the MDIO slave on the management pins
of ENET0 (PC1 and PA2, see ``netnsh``), the S/PDIF input on PG12 (ENET0 TXD1)
and the encoder output on PH7 and PH8 (I2C2, see ``eeprom``). PH7 also drives
LED2, so the configuration has no user LEDs.

eeprom
------

The ``nsh`` configuration plus I2C2 as ``/dev/i2c2``, with the ``i2c`` tool,
and the EEPROM as ``/dev/eeprom``. It does not register ``/dev/rtc0``.

======== ======================== ==========================================
Jumper   Position                 Function
======== ======================== ==========================================
JP19     2-3                      PH7 to I2C2 SCL
JP65     2-3                      PH8 to I2C2 SDA
======== ======================== ==========================================

LED2 is not available in this configuration. The commands below
overwrite the content of the EEPROM::

    nsh> i2c dev -b 2 03 77
    nsh> dd if=/dev/random of=/tmp/a bs=256 count=1
    nsh> dd if=/tmp/a of=/dev/eeprom bs=256 count=1
    nsh> dd if=/dev/eeprom of=/tmp/b bs=256 count=1
    nsh> cmp /tmp/a /tmp/b

fb
--

The ``sdram`` configuration plus the LCD as ``/dev/fb0``: RGB565, with two
frame buffers and a pixel clock of 9 MHz. The frame buffers take the last
510 KB of the AXI SRAM, where the drawing is faster than in the SDRAM, and
leave about 240 KB of it to the heap. ``CONFIG_GD32H7_TLI_FB_SDRAM`` moves
them to the SDRAM. The LCD also works without the SDRAM.

The LCD uses the TX pin of USART0, so the console is on the USB connector CN2,
as in ``usbnsh``, and the system log goes to a buffer in RAM that ``dmesg``
shows.

============ ==================== ==========================================
Jumper       Position             Function
============ ==================== ==========================================
JP28         1-2                  PC4 to the backlight
JP31 to JP36 1-2                  LCD
JP38 to JP43 1-2                  LCD
JP46 to JP55 1-2                  LCD
JP56         1-2                  SDRAM
JP57, JP58   2-3                  SDRAM
JP59 to JP66 1-2                  SDRAM
============ ==================== ==========================================

Remove the wires from JP36, JP38 and JP43 to JP37, JP44 and JP45. They leave
the LCD without one bit of red or blue, and the colors are wrong::

    nsh> fb
    nsh> dmesg

esphosted-uart
--------------

Wi-Fi through a co-processor on UART6, which runs a firmware compatible with
the esp-hosted-mcu 3.1.0 protocol. It was tested with a GD32VW553K-START
board. See :doc:`/os/drivers/special/wireless/esp_hosted` for the driver and
the firmware of the co-processor. The console is on the USB connector CN2, as
in ``usbnsh``, and the system log goes to a buffer in RAM that ``dmesg``
shows.

No UART of the extension headers is free of other functions, so UART6 uses
the JTAG pins PA15 and PB3, which SWD leaves free. PA15 and PB8 are also LCD
data lines: this configuration cannot be used with the LCD. The co-processor
is wired as below. Its pins depend on its firmware, these are the ones used in
the tests:

=============== ============= ========== ===================================
Signal          GD32H779I     GD32VW553  Notes
=============== ============= ========== ===================================
GND             JP5           GND
TX              PA15 (JP10-7) PA8        UART6_TX, AF11
RX              PB3 (JP10-27) PB15       UART6_RX, AF11
RESET           PB8 (JP10-33) PB0        GPIO, a low pulse restarts it
=============== ============= ========== ===================================

UART6 has no clock selector and runs from the 150 MHz APB1 clock, so
``CONFIG_UART6_BAUD=4000000`` gives 3.947 Mbaud, 1.3 % below. It receives with
DMA. Join a WPA2 network and get an address with DHCP::

    nsh> ifup wlan0
    nsh> wapi scan wlan0
    nsh> wapi psk wlan0 mypassphrase 3 2
    nsh> wapi essid wlan0 myssid 1
    nsh> renew wlan0
    nsh> ping -c 5 8.8.8.8

Then download a file to ``/tmp``, check it, and send a form::

    nsh> curl -o /tmp/f.bin http://<server>/f.bin
    nsh> md5 -f /tmp/f.bin
    nsh> curl -d hello=gd32h779 http://httpbin.org/post

The boot waits for the co-processor to start. If it does not answer, the
board boots without ``wlan0``.

littlefs
--------

The ``nsh`` configuration plus the octal NOR flash as ``/dev/ospiflash``. The
flash is mounted on ``/flash`` if it holds a LittleFS file system. It is never
formatted at boot. ``CONFIG_GD25X512ME_QSPI_FREQUENCY`` sets the clock of the
flash, 30 MHz by default.

======== ======================== ==========================================
Jumper   Position                 Function
======== ======================== ==========================================
JP41     2-3                      PD6 to IO6
JP69     2-3                      PB6 to CSN
JP72     2-3                      PC5 to the reset of the flash
JP73     2-3                      PD4 to IO4
JP75     2-3                      PD5 to IO5
======== ======================== ==========================================

With JP41, JP73 or JP75 in the wrong position the flash is still detected,
because the identification only uses IO0 and IO1, but the data is wrong.

The command below creates the file system if there is none, and **erases the
content of the flash**::

    nsh> mount -t littlefs -o autoformat /dev/ospiflash /flash
    nsh> fstest -n 4 -m /flash

The configuration also registers the last 512 KB of the internal flash
(0x08180000-0x081fffff) as ``/dev/progmem``. ``CONFIG_GD32H7_PROGMEM_SIZE``
changes the size; the region must stay above the firmware. An erased sector
reads 0x00. These commands erase it, write a file and read it back::

    nsh> flash_eraseall /dev/progmem
    nsh> dd if=/dev/random of=/tmp/r.bin bs=4096 count=128
    nsh> dd if=/tmp/r.bin of=/dev/progmem bs=65536
    nsh> md5 -f /tmp/r.bin
    nsh> md5 -f /dev/progmem

``/tmp`` needs ``CONFIG_FS_TMPFS``. With ``CONFIG_GD32H7_PROGMEM_ECNVM`` the
region is the start of the extended flash at 0x08200000 instead, in 4 KB
pages that read 0xff when erased, and it can also hold a LittleFS file
system::

    nsh> mount -t littlefs -o autoformat /dev/progmem /data

The content of the octal flash and of both progmem regions was checked after
a power cycle.

lvgl
----

The ``fb`` configuration plus the touch panel as ``/dev/input0`` and the LVGL
demos. It is for the 4.3" GD32 LCD module with a capacitive touch panel and a
GT911 controller. The schematic of the board names these pins after SPI5, for
the resistive touch panel of other modules, which is not supported.

It needs the jumpers of ``fb`` and:

============ ==================== ==========================================
Jumper       Position             Function
============ ==================== ==========================================
JP23         1-2                  PG14 to SDA
JP24         1-2                  PG12 to SCL
JP25         1-2                  PG13 to INT
JP26         1-2                  PA0 to RST
============ ==================== ==========================================

The keys are not available in this configuration. PG12 and PG14 have no I2C
function in the MCU, so the bus runs by software, with the interrupts disabled
during each transfer::

    nsh> tc
    nsh> lvgldemo widgets
    nsh> lvgldemo benchmark

lvglcam
-------

The live image of an OV2640 camera module on JP27, shown on the LCD by the
:ref:`lvglcam <lvglcam>` example. The camera is ``/dev/video``, with frames of
any size up to 800 x 600 in RGB565 or YUV 4:2:2, and JPEG pictures of up to
1600 x 1200. The input clock of the module is 23 MHz, from TIMER0.

It needs the jumpers of ``lvgl``, except JP58 and JP65, and:

======== ======================== ==========================================
Jumper   Position                 Function
======== ======================== ==========================================
JP18     1-2                      PH6 to XCLK
JP19     2-3                      PH7 to I2C2 SCL
JP20     1-2                      PC9 to D3
JP21     1-2                      PC8 to D2
JP22     1-2                      PA10 to D1
JP58     Pin 2 to JP70            PH14 to D4
JP65     2-3                      PH8 to I2C2 SDA
JP69     1-2                      PB6 to D5
JP77     2-3                      PC6 to D0
======== ======================== ==========================================

JP70 is a single pin. The camera uses two data lines of the SDRAM, so the bus
of the SDRAM is 16 bits wide in this configuration, and its size is 16 MB.
LED2 is not available.

The example picks the largest frame that fits its window. The button on the
screen saves the frame on it as a BMP file in ``/tmp``, which is in RAM::

    nsh> lvglcam &
    nsh> ls -l /tmp

The Zmodem ``sz`` command sends the picture to the PC through the USB console.
Start ``sz`` on the board, leave the serial terminal and run ``rz`` on the PC
(Linux, ``lrzsz`` package), where ``/dev/ttyACM0`` is the port of the board::

    nsh> sz /tmp/IMG_0001.BMP
    $ stty -F /dev/ttyACM0 raw -echo
    $ rz -b --zmodem < /dev/ttyACM0 > /dev/ttyACM0

``picocom`` can do it without leaving the terminal: start it with
``picocom --receive-cmd "rz -b --zmodem" /dev/ttyACM0``, run ``sz`` on the
board and press Ctrl-A Ctrl-R, then Enter.

A JPEG picture can take up to 255 KB: a larger one comes with the error flag
of its buffer.

The frame rate is 29 frames per second. RGB565 frames wider than 480 pixels
come at half of it, because at the full rate the sensor gets some of their
pixels wrong.

``dmesg`` shows an error if the camera did not answer at boot. In that case
check JP18, JP19 and JP65: the sensor needs its input clock to answer. A reset
of the board during a capture, with the Reset key or the debugger, can also
leave the sensor without an answer until the next power cycle: the input clock
floats during the reset, and JP27 has no reset line. Close the camera before a
reset or before programming the flash, or use the ``reboot`` command, which
resets the sensor first.

netnsh
------

NuttShell with the console on the USB connector CN2, as in ``usbnsh``, and the
two Ethernet ports as ``eth0`` (ENET0) and ``eth1`` (ENET1), with the
``ping``, ``iperf``, ``renew``, ``curl`` and ``md5`` tools. At boot ``eth0``
gets its address by DHCP in the background, so the board also boots without a
cable. ``eth1`` starts down. The system log goes to a buffer in RAM that
``dmesg`` shows.

============ ==================== ==========================================
Jumper       Position             Function
============ ==================== ==========================================
JP67, JP68   2-3                  Oscillators Y4 and Y5 to the 50 MHz
                                  reference clock of the PHYs
JP24         2-3                  PG12 to ENET0 TXD1
JP28         2-3                  PC4 to ENET0 RXD0
JP29         2-3                  PA2 to ENET0 MDIO
JP33         2-3                  PA1 to ENET0 REF_CLK
JP52         2-3                  PC1 to ENET0 MDC
JP55         2-3                  PA7 to ENET0 CRS_DV
JP72         1-2                  PC5 to ENET0 RXD1
JP23         2-3                  PG14 to ENET1 TXD1
JP25         2-3                  PG13 to ENET1 TXD0
JP38         2-3                  PC12 to ENET1 REF_CLK
JP39         2-3                  PG6 to ENET1 MDC
JP43         2-3                  PD2 to ENET1 CRS_DV
JP53         2-3                  PC7 to ENET1 TX_EN
JP73         1-2                  PD4 to ENET1 RXD0
JP75         1-2                  PD5 to ENET1 RXD1
JP77         1-2                  PC6 to ENET1 MDIO
============ ==================== ==========================================

The ports cannot be used with the LCD, the touch panel, the octal flash,
the camera or the micro SD card. A MAC that gets no reference clock never
leaves its reset, and ``dmesg`` shows ``ENETn reset failed, no RMII clock?``.
With JP67 and JP68 in 1-2 the clock comes from CKOUT0 on PA8 instead, with
JP42 in 2-3 and ``CONFIG_GD32H7_ENET_CKOUT0``.

The MAC addresses are derived from the unique ID of the MCU, so they do not
change between boots. To bring up the second port and test both::

    nsh> ifconfig
    nsh> ifup eth1
    nsh> renew eth1
    nsh> ping -c 5 -s 1472 192.168.15.1
    nsh> iperf -s -i 5 --devname eth1

``iperf`` listens on the address of ``eth0`` unless ``--devname`` names
another interface. Each TCP socket has buffers of 32 KB
(``CONFIG_NET_RECV_BUFSIZE`` and ``CONFIG_NET_SEND_BUFSIZE``). To download a
file to ``/tmp``, check it and send it back to a web server::

    nsh> curl -o /tmp/f.bin http://<server>/f.bin
    nsh> md5 -f /tmp/f.bin
    nsh> curl -F file=@/tmp/f.bin http://<server>/upload

nsh
---

NuttShell on the console, with the LEDs, the keys, the RTC with two alarms
(``/dev/rtc0``), the watchdogs (``/dev/watchdog0`` is the free watchdog and
``/dev/watchdog1`` the window watchdog), ``/dev/random``, the TMU as
``/dev/cordic0`` and the FFT accelerator as ``/dev/fft0``. It needs the
common jumpers, and the ones of the LEDs and the keys to use them::

    nsh> leds
    nsh> buttons
    nsh> alarm 3
    nsh> cordic

ostest
------

The NuttX operating system test on the console. It needs the common jumpers
only::

    nsh> ostest

rndis
-----

The same as ``cdcncm``, with an RNDIS USB device instead of CDC/NCM: the same
addresses, the Telnet session and the same jumpers. The board enumerates as
584e:5342 and the Linux driver is ``rndis_host``.

sdio
----

The ``nsh`` configuration plus the micro SD card socket as ``/dev/mmcsd0``,
on a 4-bit bus at 50 MHz.

======== ======================== ==========================================
Jumper   Position                 Function
======== ======================== ==========================================
JP38     Pin 2 to JP44            PC12 to CK
JP43     Pin 2 to JP45            PD2 to CMD
JP21     2-3                      PC8 to D0
JP20     2-3                      PC9 to D1
JP40     2-3                      PC10 to D2
JP64     2-3                      PC11 to D3
======== ======================== ==========================================

JP44 and JP45 are single pins next to JP38 and JP43. The card has to be in the
socket at boot, with a FAT file system::

    nsh> mount -t vfat /dev/mmcsd0 /mnt/sdcard
    nsh> fstest -n 10 -m /mnt/sdcard

sdram
-----

The ``nsh`` configuration plus the 32 MB of SDRAM at 150 MHz as a second heap
region, and the ``ramtest`` tool.

============ ==================== ==========================================
Jumper       Position             Function
============ ==================== ==========================================
JP56         1-2                  SDRAM
JP57, JP58   2-3                  SDRAM
JP59 to JP66 1-2                  SDRAM
============ ==================== ==========================================

The User key is not available in this configuration, and it cannot be combined
with I2C2 or SDIO0::

    nsh> free
    nsh> ramtest -w -s 33000000

socketcan
---------

SocketCAN on CAN0 (``can0``), CAN1 (``can1``) and CAN2 (``can2``), with the
``candump`` and ``cansend`` tools and the console on the USB connector CN2.
The controllers run CAN FD at 125 kbit/s in the arbitration phase and 1 Mbit/s
in the data phase.

============ ==================== ==========================================
Jumper       Position             Function
============ ==================== ==========================================
JP57         1-2                  PH13 to CAN0 TX
JP58         1-2                  PH14 to CAN0 RX
JP3          2-3                  PB4 to CAN1 TX
JP46         2-3                  PB5 to CAN1 RX
JP60         2-3                  PF7 to CAN2 TX
JP59         2-3                  PF6 to CAN2 RX
============ ==================== ==========================================

CAN0 is on JP13, CAN1 on JP12 and CAN2 on JP14, with CANH on the pin 1 and
CANL on the pin 2. Each port has a fixed 120 ohm termination: two ports on the
same bus give the 60 ohm that a CAN bus needs, so do not add another one.

With CAN0 and CAN2 on the same bus, to send a classic frame and a CAN FD frame
with bit rate switch::

    nsh> ifup can0
    nsh> ifup can2
    nsh> candump can2 &
    nsh> cansend can0 123#DEADBEEF
    nsh> cansend can0 321##1.00112233445566778899AABBCCDDEEFF

``CONFIG_GD32H7_CANn_BITRATE`` and ``CONFIG_GD32H7_CANn_DATA_BITRATE`` set the
bit rates of each controller, and ``CONFIG_GD32H7_CANn_SAMPLEP`` and
``CONFIG_GD32H7_CANn_DATA_SAMPLEP`` the sample points. They must be the same in
all the nodes of the bus.

A frame that is not sent in 100 ms
(``CONFIG_NET_CAN_RAW_DEFAULT_TX_DEADLINE``) is aborted, so a bus without any
other node does not block the transmission.

A socket keeps the frames that it receives until the program reads them, in
the 24 buffers (``CONFIG_IOB_NBUFFERS``) that all the sockets share. A program
that only sends still receives the frames of the other nodes: when they take
all the buffers, it fails with ``ENOMEM``.

spiflash
--------

The ``nsh`` configuration plus the SPI NOR flash (U23) as ``/dev/spiflash``,
with the console on the USB connector CN2. At boot the flash is mounted on
``/flash`` with LittleFS, and **formatted if it holds no LittleFS file
system**. SPI5 runs at 18.75 MHz, the highest rate up to the 20 MHz of
``CONFIG_GD25_SPIFREQUENCY``. Exchanges of 16 frames or more
(``CONFIG_GD32H7_SPI_DMA_THRESHOLD``) are moved by DMA.

======== ======================== ==========================================
Jumper   Position                 Function
======== ======================== ==========================================
JP23     1-2                      PG14 to MOSI
JP24     1-2                      PG12 to MISO
JP25     1-2                      PG13 to SCK
JP26     1-2                      PA0 to CS
======== ======================== ==========================================

The Wakeup key is not available. ``spiflash`` and ``lvgl`` cannot be used
together: the touch panel is on the same pins, and its reset is the chip
select of the flash.

To write a file, read it back and run the file system test::

    nsh> dd if=/dev/random of=/flash/r.bin bs=4096 count=64
    nsh> md5 -f /flash/r.bin
    nsh> fstest -n 5 -m /flash

``md5`` and ``dd`` also read the whole flash from ``/dev/spiflash``, through
the block driver of ``CONFIG_BCH``.

usbhost
-------

NuttShell with the console on the USB connector CN2, and the USB host on the
USB connector CN3 with mass storage and hub support.

======== ======================== ==========================================
Jumper   Position                 Function
======== ======================== ==========================================
JP56     2-3                      PB15 to the DP line of CN3
JP51     2-3                      PB10 to the 5 V switch of CN3 (U8)
======== ======================== ==========================================

In this configuration the board supplies 5 V to CN3: never connect CN3 to a PC
or to a charger. Plug the flash drive in CN3 with a USB Type-C to USB-A
receptacle adapter. It appears as ``/dev/sda``::

    nsh> mkdir /mnt
    nsh> mount -t vfat /dev/sda /mnt
    nsh> ls /mnt

The host runs at full speed (12 Mbit/s): a high-speed device enumerates at
full speed. The speed depends on the size of the blocks: a raw read takes
16 KB/s with blocks of 512 bytes and 800 KB/s with blocks of 64 KB.

usbnsh
------

The ``nsh`` configuration with the console on a CDC/ACM USB device instead of
USART0. Connect CN2 to the PC: the board enumerates as 0525:a4a7 at high speed
and the console is a ``/dev/ttyACMx`` port on Linux. Press Enter a few times
to get the prompt. It needs no jumper other than JP2, and the ones of the LEDs
and the keys to use them.

The number of the port can change after a reset of the board if a program keeps
the port open. The links in ``/dev/serial/by-id`` do not change.

To have the console on CN3 instead, disable ``CONFIG_GD32H7_USBHS0``, enable
``CONFIG_GD32H7_USBHS1`` and put JP56 in the position 2-3.

Status
======

Validated on a board V1.1:

- cold and warm boot, the console, the LEDs, the three keys and ``ostest``;
- the RTC and its alarms, the watchdogs and the random number generator;
- the CRC unit, the DMA and the internal channels of ADC0, ADC1 and ADC2;
- ``aescbc``, ``aesctr`` and ``hash``; ``hmac`` with MD5, SHA-1, SHA-224 and
  SHA-256;
- the EEPROM at 100 kHz and 400 kHz: written, read back, and kept after a
  power cycle; reads and page writes also moved by DMA (with
  ``CONFIG_GD32H7_I2C_DMA_THRESHOLD`` set to 4);
- the micro SD card at 50 MHz, with a 32 GB SDHC card: ``fstest``, and files
  with the same MD5 after a new mount and a reset;
- the SDRAM: ``ramtest`` on the 32 MB with 32-bit accesses;
- the SPI NOR flash at 18.75 MHz, with and without DMA: LittleFS, ``fstest``,
  files with the same MD5 after a reset and after a power cycle, and files
  written with DMA read back without it and the reverse;
- the octal NOR flash at 30 MHz and 75 MHz: LittleFS, ``fstest``, files with
  the same MD5 after a new mount and a reset, and the memory-mapped window;
- the USB console: 64 KB read without errors, and the connection after resets;
- CDC/NCM and RNDIS on CN2 with a Linux PC: ``ping`` from 0 to 1472 bytes,
  files from 1 byte to 200,000 bytes sent in both directions over TCP and
  compared, ``iperf`` in both directions at the same time, and the connection
  after each of 10 resets;
- the USB connector CN3 as a device: files from 1 byte to 200,000 bytes sent
  in both directions with Zmodem and compared, and the connection after
  resets;
- the USB connector CN3 as a host, with the console on CN2 at the same time: a
  flash drive found at boot after each of 10 resets and after being unplugged
  and plugged in again, files of up to 1 MB written, read back after a new
  mount and compared, and raw reads with blocks from 512 bytes to 256 KB;
- the three CAN ports, two at a time on a bus with a CANable 2 adapter, at
  500 kbit/s and 2 Mbit/s: classic, remote and CAN FD frames with standard and
  extended identifiers, sent by each node and received by the others;
- CAN0 and CAN2 at 125 kbit/s and 1 Mbit/s, 500 kbit/s and 5 Mbit/s, and
  1 Mbit/s and 5 Mbit/s: 3000 frames of 8 bytes and 3000 of 64 bytes sent at
  the full speed of the bus in each direction without losses;
- the error frames and the transmission deadline of a CAN port without a bus;
- the LCD with a 480 x 272 panel: the colors and the alignment of a test
  pattern, and ``ramtest`` on the SDRAM at the same time without underruns;
- the touch panel: the coordinates in the four corners and the center, and
  the LVGL demos;
- the OV2640 camera: the live image on the LCD, a picture saved and sent to
  the PC with Zmodem, the color bars of the sensor from 160 x 120 to
  800 x 600 in RGB565 and at 640 x 480 in YUYV, 900 frames of 800 x 600 in
  YUYV without losses during USB transfers, ``reboot`` during a capture, and a
  capture after each of 30 resets with the camera closed;
- the JPEG pictures of the OV2640 from 320 x 240 to 1600 x 1200, opened on the
  PC, and 250 changes between the video and a picture without losses;
- ADC2 against an oscilloscope: PC3_C from 0.15 V to 3.24 V within 14 mV, and
  the wiper of VR1 at both ends within 10 mV;
- ADC1 on PA5 against DAC0 OUT1, from code 0 to 4095: a gain of 1.0005 and a
  deviation from a straight line below 0.3 LSB from code 256 to 3840, with
  the software trigger, the timer and DMA, and an oversampling of 16, 100 and
  256 conversions; the same through the internal channel 20 of ADC1 with
  ``CONFIG_GD32H7_DAC_PERIPH``;
- the analog watchdog of ADC1 and ADC2: an event for a value out of the
  window and none inside, at 12 and 10 bits and with oversampling;
- DAC0 against an oscilloscope: both outputs from code 0 to 4095, with steps
  of 0.809 mV per code and a deviation from a straight line below 2.1 mV on
  OUT0;
- the CS4344 DAC on J2: WAV files at 48 kHz and 44.1 kHz with 16-bit stereo
  samples, played from the micro SD card and checked by ear, with I2S1 at
  48.02 kHz and 44.02 kHz (its divider read with the debugger) and moved by
  DMA;
- the microphones: recordings in mono at 8 kHz, and in stereo at 16 kHz with
  16-bit samples and at 48 kHz with 32-bit samples, while a loudspeaker
  played tones of 1 kHz and 2.5 kHz. The tones are in each recording at the
  expected times, with levels that differ between the two microphones, and
  their frequencies give rates of 8.002, 16.003 and 48.02 kHz. No DC offset
  is left after the first 100 ms;
- the CS4344 DAC on J3: WAV files with 16-bit samples, at 48 kHz and
  44.1 kHz in stereo and at 16 kHz in mono, played from the micro SD card and
  checked by ear, each channel on its side, with SAI1 at 48.02, 44.02 and
  16.006 kHz (its divider read with the debugger). The FIFO had no underrun
  over the 165 DMA transfers of a 7 s file;
- the two Ethernet ports at 100 Mbit/s full duplex, with a router: an
  address by DHCP on each port, ``ping`` with 56 and 1472 bytes to the router
  and from a PC to both ports at the same time, and ``ifdown`` and ``ifup``;
- ``iperf`` with a PC on the same router, on each port: TCP at 94 Mbit/s from
  the PC and 88 Mbit/s to the PC, both ports at the same time, and UDP at
  95 Mbit/s from the PC without lost frames;
- ``curl`` on each port: files from 1 byte to 256 KB downloaded to ``/tmp``,
  checked with ``md5``, sent back to the server and checked there. The same
  tests also passed with the D-cache in write-back mode;
- Wi-Fi through a GD32VW553K-START on UART6 at 3.947 Mbaud: the scan, WPA2,
  an address by DHCP, ``ping``, ``curl`` with DNS, a 256 KB file downloaded to
  ``/tmp`` with the same MD5 as on the server, and a form sent with POST.

Not validated yet: MMC cards, SD cards that only support the 25 MHz default
speed, USB hubs, the USB host on CN2, CDC/NCM and RNDIS on CN3, the three
CAN ports on the same bus, and 32-bit samples on J3.
