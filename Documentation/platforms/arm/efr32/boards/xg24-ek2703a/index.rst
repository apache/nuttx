=============================================
Silicon Labs EFR32xG24 Explorer Kit (EK2703A)
=============================================

.. tags:: chip:efr32, arch:arm, vendor:silabs

.. figure:: xg24-ek2703a.jpg
   :scale: 50 %
   :align: center
   :alt: EFR32xG24 Explorer Kit (BRD2703A)

   EFR32xG24 Explorer Kit (BRD2703A)

The EFR32xG24 Explorer Kit (xG24-EK2703A, board BRD2703A) is a small
development board from Silicon Labs with an EFR32MG24B210F1536IM48 wireless
SoC (Cortex-M33, 1536 KB flash, 256 KB RAM). The board includes an on-board
SEGGER J-Link debugger with a virtual COM port on its USB Type-C connector.

Features
========

* EFR32MG24B210F1536IM48 SoC, +10 dBm 2.4 GHz radio with a PCB antenna
* 39 MHz HFXO crystal and 32.768 kHz LFXO crystal
* Two user LEDs and two user buttons
* On-board J-Link debugger with a virtual COM port and packet trace
* mikroBUS socket, Qwiic connector and 20 breakout pads
* Powered from the USB Type-C connector

NuttX does not support the radio yet.

Buttons and LEDs
================

==========  ======  ===================================
Name        Pin     Use
==========  ======  ===================================
LED0        PA4     OS state (CONFIG_ARCH_LEDS) or user LED, active high
LED1        PA7     Panic (CONFIG_ARCH_LEDS) or user LED, active high
BTN0        PB2     User button, active low
BTN1        PB3     User button, active low
==========  ======  ===================================

With ``CONFIG_ARCH_LEDS``, LED0 turns on when the idle stack has been
created and LED1 blinks on a panic. Otherwise the LEDs are user LEDs
(``/dev/userleds`` with ``CONFIG_USERLED``).  The buttons are available
through ``/dev/buttons`` with ``CONFIG_INPUT_BUTTONS``; they interrupt on
press and release (``CONFIG_ARCH_IRQBUTTONS``, which needs
``CONFIG_EFR32_GPIO_IRQ``).

Serial Console
==============

The console is USART0 on PA5 (TX) and PA6 (RX), routed to the virtual COM
port of the on-board debugger, at 115200 8N1. The kit user guide calls this
port "USART1"; the EFR32MG24 has only USART0, which drives these pins here.
It is enabled with ``CONFIG_EFR32_USART0`` and ``CONFIG_USART0_SERIAL_CONSOLE``.

Pin Mapping
===========

=======  ==========  ==================================
Pin      Signal      Notes
=======  ==========  ==================================
PA0      TIMER0_CC0  PWM channel 1 (mikroBUS PWM)
PA1      SWCLK       Debugger
PA2      SWDIO       Debugger
PA3      SWO         Debugger
PA4      LED0
PA5      USART0_TX   Serial console (VCOM TX)
PA6      USART0_RX   Serial console (VCOM RX)
PA7      LED1
PA8      VCOM_RTS    Not used
PA9      VCOM_CTS    Not used
PB0      IADC0       ADC channel 0 (mikroBUS AN)
PB2      BTN0
PB3      BTN1
PB4      I2C0_SCL    mikroBUS SCL (J202 pin 5)
PB5      I2C0_SDA    mikroBUS SDA (J202 pin 6)
PC0      SPI_CS      mikroBUS CS (J201 pin 3), GPIO
PC1      SPI_SCK     mikroBUS SCK (J201 pin 4), EUSART1
PC2      SPI_MISO    mikroBUS MISO (J201 pin 5), EUSART1
PC3      SPI_MOSI    mikroBUS MOSI (J201 pin 6), EUSART1
PC4      I2C1_SCL    Qwiic SCL
PC5      I2C1_SDA    Qwiic SDA
PD4      UART_TX     mikroBUS TX (J202 pin 4), EUSART1
PD5      UART_RX     mikroBUS RX (J202 pin 3), EUSART1
=======  ==========  ==================================

SPI Bus
=======

EUSART1 drives the SPI pins of the mikroBUS socket: SCK on PC1, MISO on PC2
and MOSI on PC3 (also breakout pads 7, 6 and 5). The chip select on PC0
(breakout pad 8) is a GPIO, driven by ``efr32_spi1_select()`` for the
device with index 0. EUSART1 is enabled as an SPI master with
``CONFIG_EFR32_EUSART1`` and ``CONFIG_EFR32_EUSART1_ISSPI`` and registered
as ``/dev/spi1`` with ``CONFIG_SPI_DRIVER``.

There is no SPI device on the EFR32 side of the board: the serial flash
shown in the kit user guide is connected to the on-board debugger. MISO has
the internal pull-up, so it reads all ones with nothing connected.

EUSART1 runs from EM01GRPCCLK (78 MHz), so the SCK frequency is 78 MHz
divided by 4 to 256: 19.5 MHz at most and 304.7 kHz at least. Transfers use
programmed I/O. ``CONFIG_EFR32_EUSART_SPI_LOOPBACK`` connects the receiver
to MOSI inside the EUSART, so every exchange returns the data it sent; it
is meant for testing the driver with nothing connected.

mikroBUS UART
=============

EUSART1 can instead drive the UART pins of the mikroBUS socket: TX on PD4
and RX on PD5 (also breakout pads 7 and 8 on the left side). EUSART1 is
either the SPI bus or this UART, not both: select the UART with
``CONFIG_EFR32_EUSART1`` and ``CONFIG_EFR32_EUSART1_ISUART``. It is
registered as ``/dev/ttyS1`` (``/dev/ttyS0`` is the console) and takes its
settings from the UART1 options: ``CONFIG_UART1_BAUD``, ``CONFIG_UART1_BITS``
(7 or 8), ``CONFIG_UART1_PARITY`` and ``CONFIG_UART1_2STOP``. With
``CONFIG_SERIAL_TERMIOS`` they can be changed at run time. There is no
flow control and no DMA, and EUSART1 cannot be the console.

RX has the internal pull-up, so the line idles high with nothing
connected. EUSART1 runs from EM01GRPCCLK (78 MHz) with 16x oversampling and
a fractional divider: 115200 baud is within 0.02 %, and the rate can go up
to 4.875 Mbaud. ``CONFIG_EFR32_EUSART_UART_LOOPBACK`` connects the receiver
to TX inside the EUSART, so everything written is read back; it is meant
for testing the driver with nothing connected.

I2C Buses
=========

The kit has two separate I2C buses: I2C0 on the mikroBUS socket (PB4 SCL,
PB5 SDA, also breakout pads 6 and 5) and I2C1 on the Qwiic connector (PC4
SCL, PC5 SDA). The kit user guide says that the Qwiic connector shares the
mikroBUS I2C signals; the schematic shows two buses. They are enabled with
``CONFIG_EFR32_I2C0`` and ``CONFIG_EFR32_I2C1`` and registered as
``/dev/i2c0`` and ``/dev/i2c1`` with ``CONFIG_I2C_DRIVER``.

There is no I2C device and no pull-up resistor on the board. The pins are
open drain with the internal pull-up (about 44 kOhm), which only keeps an
empty bus idle. Connected devices need external pull-ups, which add-on boards
(Qwiic, mikroBUS click) usually have. I2C0 runs from LSPCLK (19.5 MHz) and
reaches 400 kHz; I2C1 runs from PCLK (39 MHz) and reaches 1 MHz.

Power Supply
============

The kit is powered from the USB Type-C connector of the on-board debugger.

Installation
============

The build needs the ``arm-none-eabi`` GNU toolchain. Flashing uses Silicon
Labs Simplicity Commander, which talks to the on-board J-Link.

Building NuttX
==============

.. code:: console

   $ ./tools/configure.sh xg24-ek2703a:nsh
   $ make -j

``CONFIG_EFR32_HFXO_CTUNE`` sets the HFXO tuning capacitance used when the
user data page holds no factory value.

Flashing
========

With Simplicity Commander through the on-board J-Link:

.. code:: console

   $ commander flash nuttx.hex --device EFR32MG24B210F1536IM48

Configurations
==============

.. code:: console

   $ ./tools/configure.sh xg24-ek2703a:<config-name>

nsh
---

NuttShell on USART0 at 115200 baud through the virtual COM port of the
on-board debugger, with ``/dev/userleds`` and ``/dev/buttons``.

ostest
------

``nsh`` with :doc:`ostest </applications/testing/ostest/index>`.

adc
---

``nsh`` with IADC0 as ``/dev/adc0`` (``CONFIG_EFR32_IADC0``) and the ``adc``
example (``CONFIG_EXAMPLES_ADC``) with a software trigger
(``CONFIG_EXAMPLES_ADC_SWTRIG``). Each trigger converts six channels:

=======  ==========  ==================================================
Channel  Input       Notes
=======  ==========  ==================================================
0        PB0         mikroBUS AN pin (J201 pin 1), breakout pad
                     BREAKOUT_RIGHT10; floating when nothing is connected
1        AVDD / 4    AVDD is VMCU, about 3.3 V
2        IOVDD / 4   IOVDD is VMCU, about 3.3 V
3        DVDD / 4    DVDD is the DC-DC output; NuttX leaves the DC-DC in
                     bypass, so DVDD is close to VMCU
4        DECOUPLE    Core supply, about 1.1 V
5        VSS         Ground
=======  ==========  ==================================================

The reference is the internal 1.21 V with a gain of 0.5x, a full scale of
2.42 V (``CONFIG_EFR32_IADC0_REF_INTERNAL``), or AVDD
(``CONFIG_EFR32_IADC0_REF_AVDD``), for 0 V to 3.3 V inputs. The results
have 16 bits by default; ``CONFIG_EFR32_IADC0_RES_12BIT``,
``CONFIG_EFR32_IADC0_RES_13BIT``, ``CONFIG_EFR32_IADC0_RES_14BIT``,
``CONFIG_EFR32_IADC0_RES_15BIT``, ``CONFIG_EFR32_IADC0_RES_16BIT`` and
``CONFIG_EFR32_IADC0_RES_17BIT`` choose 12 to 17 bits. With the internal
reference and 16 bits, a result ``n`` is ``n * 2.42 V / 65536``, so the
supplies read about 22300 and DECOUPLE about 29800.

``efr32_iadc_initialize()`` takes up to eight channels. The ADC upper half
keeps ``CONFIG_ADC_FIFOSIZE - 1`` results, so a list of ``n`` channels needs
``CONFIG_ADC_FIFOSIZE`` of at least ``n + 1`` (the default 8 fits the six
channels above; use 9 for eight channels). When the buffer is full, the rest
of the scan is dropped, and ``read()`` fails once with ``EIO`` after the
buffered results.

.. code:: console

   nsh> adc -n 1

i2c
---

``nsh`` with I2C0 and I2C1 as ``/dev/i2c0`` (mikroBUS) and ``/dev/i2c1``
(Qwiic), bus recovery (``CONFIG_I2C_RESET``) and the
:doc:`I2C tool </applications/system/i2c/index>`
(``CONFIG_SYSTEM_I2CTOOL``) at 100 kHz by default. For example, to scan
the Qwiic bus and read register 0xd0 of a device at address 0x77:

.. code:: console

   nsh> i2c dev -b 1 03 77
   nsh> i2c get -b 1 -a 77 -r d0

pwm
---

``nsh`` with TIMER0 as ``/dev/pwm0`` (``CONFIG_EFR32_TIMER0_PWM``) and the
``pwm`` example (``CONFIG_EXAMPLES_PWM``). Channel 1 is TIMER0 CC0 on PA0,
the PWM pin of the mikroBUS socket (breakout pad BREAKOUT_LEFT10). The
TIMER counts the 78 MHz EM01GRPACLK, so a period is a whole number of
12.8 ns clocks: 1 kHz has about 16 bits of duty resolution and 100 kHz
about 9.6 bits. 0 % and 100 % give a constant low and high level. The
counter stops, and the output holds its level, while a debugger halts the
core. The other TIMERs are enabled with ``CONFIG_EFR32_TIMER1_PWM``,
``CONFIG_EFR32_TIMER2_PWM``, ``CONFIG_EFR32_TIMER3_PWM`` or
``CONFIG_EFR32_TIMER4_PWM`` and a ``GPIO_TIMERn_CCc`` pin in ``board.h``.

.. code:: console

   nsh> pwm -f 1000 -d 25 -t 5

The example outputs 1 kHz at 25 % duty on PA0 for 5 seconds, then stops.
A stopped output is driven at its idle level (low, or high with
``PWM_DCPOL_HIGH``) while ``/dev/pwm0`` is open; when the last user closes it,
the pin is disabled and floats.

rtc
---

``nsh`` with the BURTC as ``/dev/rtc0`` (``CONFIG_EFR32_BURTC``), running from
the 32.768 kHz crystal, and the ``alarm`` example
(``CONFIG_EXAMPLES_ALARM``). See :ref:`efr32-rtc` for the resets that keep
the time. To set the time, and an alarm in 5 seconds:

.. code:: console

   nsh> date -s "Dec 30 18:30:00 2026"
   nsh> alarm 5

spi
---

``nsh`` with EUSART1 as ``/dev/spi1`` (mikroBUS socket) and the
:doc:`SPI tool </applications/system/spi/index>`
(``CONFIG_SYSTEM_SPITOOL``). For example, to exchange four bytes in mode 0
at 1 MHz with the device on the mikroBUS chip select:

.. code:: console

   nsh> spi exch -b 1 -m 0 -f 1000000 -x 4 deadbeef

temp
----

``nsh`` with the temperature sensor of the EMU as ``/dev/uorb/sensor_temp0``
(``CONFIG_EFR32_EMU_TEMP``) and the
:doc:`sensor test tool </applications/system/sensortest/index>`
(``CONFIG_SYSTEM_SENSORTEST``). The sensor measures the die, which is warmer
than the room. Each read averages 16 measurements and applies the third order
linearization of the reference manual, for which the datasheet gives an
accuracy of +/-2 degrees C. The factory calibration in the DEVINFO page is not
applied.

.. code:: console

   nsh> sensortest -n 10 temp0

timer
-----

``nsh`` with TIMER1 as ``/dev/timer0`` (``CONFIG_EFR32_TIMER1_TIMER``) and
the ``timer`` example (``CONFIG_EXAMPLES_TIMER``). The TIMER counts
microseconds (78 MHz EM01GRPACLK divided by 78). TIMER0 and TIMER1 are
32-bit, with intervals up to UINT32_MAX us (about 71.6 minutes); TIMER2-4
are 16-bit, up to 65536 us. A new interval set while the timer runs starts
after the current one. ``CONFIG_EFR32_TIMER0_TIMER``,
``CONFIG_EFR32_TIMER2_TIMER``, ``CONFIG_EFR32_TIMER3_TIMER`` and
``CONFIG_EFR32_TIMER4_TIMER`` enable the other TIMERs, which the board does
not register; a TIMER is either a PWM or a timer device.

.. code:: console

   nsh> timer

The example starts a 1 second periodic timer, prints its status (time left
and number of expiry signals) 20 times, 100 ms apart, and stops it.

uart
----

``nsh`` with EUSART1 as ``/dev/ttyS1`` on the UART pins of the mikroBUS
socket, at 115200 8N1, and ``CONFIG_SERIAL_TERMIOS``. For example, to send
a line to a device on the mikroBUS socket:

.. code:: console

   nsh> echo hello > /dev/ttyS1

watchdog
--------

``nsh`` with the WDOG0 watchdog (``CONFIG_EFR32_WDOG0``) as
``/dev/watchdog0`` and the ``wdog`` example (``CONFIG_EXAMPLES_WATCHDOG``).
``CONFIG_EFR32_WDOG1`` enables the second watchdog, WDOG1, which the board
does not register. The watchdog runs from the 1 kHz
ULFRCO, so the timeout is rounded up to the next of 16 steps from 9 ms to
262 s: 2000 ms gives 2049 ms. It is paused while a debugger halts the core.

.. code:: console

   nsh> wdog -t 2000 -p 100 -d 5000

The example pings the watchdog for 5 seconds, then stops pinging and the
board resets about 2 seconds later. The reset cause is bit 3 (WDOG0) of
``EMU_RSTCAUSE``, which can be read with ``mw 0x40004094``.
