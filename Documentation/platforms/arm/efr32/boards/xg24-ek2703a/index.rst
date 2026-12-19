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

NuttX does not support the radio, the mikroBUS socket (SPI, I2C, UART) or
the Qwiic connector (I2C) yet.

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
PB2      BTN0
PB3      BTN1
=======  ==========  ==================================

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
