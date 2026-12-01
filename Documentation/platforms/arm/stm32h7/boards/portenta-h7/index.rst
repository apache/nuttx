===================
Arduino Portenta H7
===================

.. tags:: arch:arm, chip:stm32h7, vendor:st

This page discusses issues unique to NuttX configurations for the
Arduino Portenta H7 board. This port applies to all versions of
Portenta H7:

* Portenta H7
* Portenta H7 Little
* Portenta H7 Little Connected

Features
========

Arduino Portenta H7 boards come with:

* STM32H747 dual-core processor
* 8 MB SDRAM
* 16 MB NOR Flash
* 10/100 Ethernet Phy
* PMIC MC34PF1550A0EP
* Fuel Gauge Bat MAX1726
* USB HS
* Secure element: NXP SE0502 (Portenta H7) or Microchip ATECC608 (H7 Little and
  H7 Little Connected)
* Wi-Fi/Bluetooth Module (except H7 Lite)
* DisplayPort over USB-C (Portenta H7 only)

Documentation: https://docs.arduino.cc/hardware/portenta-h7/

Status
======

- NSH works on USART1.

Pin Mapping
===========

====== ============ ============== ================== =================
Pin    Pin Arduino  Signal Arduino Signal STM32       Notes
====== ============ ============== ================== =================
J1-33  D14          UART1_TX       USART1_TX (PA10)   Default Console
J1-35  D13          UART1_RX       USART1_RX (PA9)    Default Console
J1-34  N/A          UART0_TX       UART4_TX (PA0)
J1-36  N/A          UART0_RX       UART4_RX (PI9)
J1-43  N/A          I2C1_SDA       I2C1_SDA (PB7)
J1-45  N/A          I2C1_SCL       I2C1_SCL (PB6)
J1-44  D11          I2C0_SDA       I2C3_SDA (PH8)
J1-46  D12          I2C0_SDL       I2C3_SDC (PH7)
I2-40  D10          SPI1_CIPO      SPI2_MISO (PC2)
I2-38  D9           SPI1_CK        SPI2_SCK (PI1)
I2-42  D8           SPI1_COPI      SPI2_MOSI (PC3)
I2-36  D7           SPI1_CS        SPI2_NSS (PI0)
J1-49  N/A          CAN1_TX        FDCAN1_TX (PH13)
J1-51  N/A          CAN1_RX        FDCAN1_RX (PB8)
====== ============ ============== ================== =================

Flashing
========

.. note::
   The on-board PMIC isn't supported yet, so we rely on the Arduino bootloader.
   DO NOT ERASE the default bootloader, or you'll brick the board!

Flashing with dfu-utils
-----------------------

1. Press the reset button twice. The green LED should start flashing rapidly.
   You can check if dfu works with the ``dfu-util -l`` command. It should return::

     Found DFU: [2341:035b] ver=0200, devnum=75, cfg=1, intf=0, path="3-6.3", alt=3, name="@Arduino  boot  v.25   /0x00000000/0*4Kg", serial="003D00473133511137323532"
     Found DFU: [2341:035b] ver=0200, devnum=75, cfg=1, intf=0, path="3-6.3", alt=2, name="@Ext File Flash  0MB   /0x00000000/0*4Kg", serial="003D00473133511137323532"
     Found DFU: [2341:035b] ver=0200, devnum=75, cfg=1, intf=0, path="3-6.3", alt=1, name="@Ext RAW  Flash 16MB   /0x90000000/4096*4Kg", serial="003D00473133511137323532"
     Found DFU: [2341:035b] ver=0200, devnum=75, cfg=1, intf=0, path="3-6.3", alt=0, name="@Internal Flash  2MB   /0x08000000/01*128Ka,15*128Kg", serial="003D00473133511137323532"

2. Flash firmware after bootloader code (offset = 0x08040000)::

     dfu-util --device 0x2341:0x035b -D nuttx.bin -a0 --dfuse-address=0x08040000:leave

With ``CONFIG_BOARDCTL_RESET``, ``reboot 3`` (enter bootloader) starts the
DFU mode from NSH, so step 1 is not needed.

Flashing with debugger
----------------------

To connect an external debugger to Portent H7 you need Portenta Breakout and
20-pin MIPI connector. Another option is to solder directly to the test pins
on the board.

OpenOCD works with ``target/stm32h7x_dual_bank.cfg``.

Portenta Machine Control
========================

``CONFIG_PORTENTAH7_MACHINE_CONTROL`` adds support for the Arduino Portenta
Machine Control (AKX00032) carrier.  USART1 pins are RS-485 control lines on
this carrier, use the USB console or the J5 serial port instead.
The 24 V supply is needed for the carrier I/O.

============================ ============================================
Function                     Device
============================ ============================================
Digital outputs 0-7          ``/dev/dout0`` - ``/dev/dout7``
Output fault mode (latch)    ``/dev/dout_latch``, ``/dev/pdout_latch``
Digital inputs 0-7           ``/dev/din0`` - ``/dev/din7`` (TCA6424A)
Programmable DIO 0-11        ``/dev/pdout0-11``, ``/dev/pdin0-11``
Analog inputs 0-1            ``/dev/adc0`` (ADC3)
Analog input 2               ``/dev/adc1`` (ADC1)
Analog outputs 0, 1          ``/dev/pwm0`` (TIM1 CH2, CH1)
Analog output 3              ``/dev/pwm1`` (TIM3 CH2)
PT100 probes 0-2             ``/dev/uorb/sensor_temp0`` - ``2``
Encoders 0-1                 ``/dev/qe0``, ``/dev/qe1``
CAN                          ``/dev/can0`` (FDCAN1)
RS-232/RS-422/RS-485 (J5)    UART4
RTC                          PCF8563
============================ ============================================

Notes:

* Analog output 2 (PG7) has only an HRTIM channel and is not supported.
* The analog input modes (0-10 V, 4-20 mA, NTC), the serial transceiver
  mode and the number of PT100 wires are Kconfig options.  The
  thermocouple converter is not supported.  Temperature channels 0 and 2
  are swapped on rev 2 carriers.
* The encoders are decoded in software from GPIO interrupts.
* In RS-232 mode TXD is J5-4 (TXN 485), RXD is J5-5 (RXP 485), ground is
  J5-7.
* PA13 (SWDIO) is the CAN transceiver standby and PA14 (SWCLK) is digital
  output 7, so the debugger cannot be used with the carrier.

SDRAM
=====

The 8 MB SDRAM is on FMC SDRAM bank 1 (0xc0000000) with a 50 MHz clock.
With ``CONFIG_STM32_FMC`` and ``CONFIG_ARM_MPU`` it is mapped as normal
memory and added to the heap (one more ``CONFIG_MM_REGIONS``).

QSPI flash
==========

The 16 MB MX25L12833F is on QUADSPI bank 1 and registered as the MTD device
``/dev/mx25`` (``CONFIG_MTD_MX25RXX`` with ``CONFIG_MX25RXX_LXX``).

Battery
=======

The PF1550 charger and the MAX17262 fuel gauge on I2C1 are registered as
``/dev/charge0`` (``CONFIG_PF1550``) and ``/dev/batt0``
(``CONFIG_MAX1726X``). The battery parameters loaded into the gauge after
its reset are set with ``CONFIG_PORTENTAH7_BATTERY_CAPACITY``,
``CONFIG_PORTENTAH7_BATTERY_ICHGTERM`` and
``CONFIG_PORTENTAH7_BATTERY_VEMPTY``.

Secure element
==============

The ATECC608 on I2C1 is registered as ``/dev/atecc608``
(``CONFIG_DEV_ATECC608``).

Wi-Fi
=====

The Murata 1DX (CYW4343W) is on SDMMC1, WL_REG_ON is PJ1.  It is driven by
the ``bcm43xxx`` FullMAC driver (``CONFIG_IEEE80211_BROADCOM_BCM43438``).
The module has no pull-ups on the SDIO lines, so
``CONFIG_SDMMC1_SDIO_PULLUP`` is required.

The firmware is not part of NuttX.  Get ``4343WA1.bin`` and
``4343WA1.clm_blob`` from the Infineon Wi-Fi Host Driver repository
(Permissive Binary License) and set their absolute paths in
``CONFIG_PORTENTAH7_WLAN_FIRMWARE`` and ``CONFIG_PORTENTAH7_WLAN_CLM``.
Usage::

  nsh> ifup wlan0
  nsh> wapi scan wlan0
  nsh> wapi mode wlan0 2
  nsh> wapi psk wlan0 <passphrase> 3 2
  nsh> wapi essid wlan0 <ssid> 1
  nsh> renew wlan0

Bluetooth
=========

The Murata 1DX Bluetooth is on UART7 (PA15/PF6/PF8/PF9 with RTS/CTS),
BT_REG_ON is PJ12.  ``CONFIG_BLUETOOTH_BCM4343X`` loads the patch file and
registers ``bnep0``.  ``CONFIG_PORTENTAH7_BT_UART`` selects the UART7 device
(``/dev/ttyS1`` by default).

The patch file is not part of NuttX.  Get
``BCM43430A1_001.002.009.0159.0528.1DX.hcd`` from the Murata
``cyw-bt-patch`` repository (Cypress license) and set its absolute path in
``CONFIG_PORTENTAH7_BT_FIRMWARE``.  Usage::

  nsh> bt bnep0 info
  nsh> bt bnep0 scan start
  nsh> bt bnep0 scan stop
  nsh> bt bnep0 scan get

Configurations
==============

Each portenta-h7 configuration is maintained in a sub-directory and
can be selected as follow::

    tools/configure.sh portenta-h7:<subdir>

Where <subdir> is one of the following:

nsh_cm7
-------

Configures the NuttShell (nsh) located at apps/examples/nsh. This
configuration enables a serial console on UART1.
Configuration dedicated for CM7 core.

jumbo_cm7
---------

This configuration enables many Apache NuttX features.  This is
mostly to help provide additional code coverage in CI, but also
allows for user to see a wide range of features that are
supported by the OS.
Configuration dedicated for CM7 core.

usbnsh_cm7
----------

Configures the NuttShell (nsh) on CDC/ACM over the USB-C port (OTG HS
with external ULPI PHY). Press ENTER three times to start the session.
Syslog goes to RAMLOG, use ``dmesg`` to read it.
Configuration dedicated for CM7 core.

machine_control_cm7
-------------------

NSH on the USB console with the Portenta Machine Control carrier I/O,
Ethernet, Wi-Fi and Bluetooth.
Configuration dedicated for CM7 core.
