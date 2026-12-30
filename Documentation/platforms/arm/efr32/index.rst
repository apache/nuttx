===========================
Silicon Labs EFR32 Series 2
===========================

The Silicon Labs EFR32 Series 2 are 2.4 GHz wireless SoCs built around an
Arm Cortex-M33 core. This port covers the EFR32xG24 family (EFR32MG24),
which has:

- Arm Cortex-M33 (ARMv8-M Mainline) at up to 78 MHz, FPU, DSP, TrustZone
- Up to 1536 KB flash and 256 KB RAM
- HFXO (39 MHz crystal), LFXO, HFRCODPLL with a DPLL, FSRCO, LFRCO
- USART0, EUSART0 and EUSART1, I2C0 and I2C1, TIMER0-4, IADC, LDMA
- Peripheral pins routed through the GPIO block; most peripherals reach
  ports A-D, some fewer (EUSART0, TIMER2 and TIMER4 only ports A and B,
  I2C1 and TIMER3 only ports C and D)
- 2.4 GHz radio (Bluetooth LE, 802.15.4)

The older EFM32 Series 0/1 parts are in ``arch/arm/src/efm32``. Their clock
controller, GPIO and USART register layouts differ, so the Series 2 parts
have their own directory, ``arch/arm/src/efr32``.

Supported chips
===============

======================== ========= ======== ======= =========
Chip                     Package   Flash    RAM     Radio
======================== ========= ======== ======= =========
EFR32MG24B210F1536IM48   QFN48     1536 KB  256 KB  +10 dBm
======================== ========= ======== ======= =========

Clocks
======

``efr32_clockconfig()`` starts the HFXO, loads the factory calibration of
the 80 MHz HFRCODPLL band and locks the HFRCODPLL to the HFXO with the
DPLL. The board gives the crystal frequency and the DPLL setting in
``board.h``:

============ =========== =================================================
Clock        Frequency   Notes
============ =========== =================================================
SYSCLK, HCLK 78 MHz      HFXO 39 MHz x (N + 1) / (M + 1), N = 3839, M = 1919
PCLK         39 MHz      HCLK / 2 (USART0, I2C1)
LSPCLK       19.5 MHz    PCLK / 2 (I2C0)
EM01GRPCCLK  78 MHz      HFRCODPLL, reset source (EUSART1)
RHCLK        39 MHz      SYSCLK / 2 (radio AHB, at most 40 MHz)
============ =========== =================================================

The flash runs with one wait state above 40 MHz. The HFXO tuning
capacitance comes from the factory value in the user data page when there is
one, otherwise from ``CONFIG_EFR32_HFXO_CTUNE`` (default 140).

The LFXO only runs when the RTC is enabled. ``CONFIG_EFR32_LFXO_CTUNE`` and
``CONFIG_EFR32_LFXO_GAIN`` set the tuning capacitance and the start-up gain
for the 32.768 kHz crystal of the board. The defaults, 44 and 1, suit the
xG24-EK2703A.

NuttX runs in secure state and uses the secure aliases of the peripherals.

Peripheral support
==================

========== ======= ==========================================================
Peripheral Support Notes
========== ======= ==========================================================
GPIO       Yes     Input, output, pin interrupts on pins 0-11 (EXTI)
USART      Yes     USART0, asynchronous mode (console)
EMU        Yes     Die temperature sensor as a uORB topic
                   (``CONFIG_EFR32_EMU_TEMP``): 16-sample average, linearized.
                   No temperature limits, no energy modes
EUSART     Yes     EUSART1 as SPI master (see SPI) or as UART, one mode at
                   a time. UART: 7 or 8 data bits, none, even or odd
                   parity, 1 or 2 stop bits, termios, interrupt driven, no
                   DMA, no flow control
I2C        Yes     I2C0 and I2C1 as bus leader (master): 7- and 10-bit
                   addresses, repeated START, bus recovery
                   (CONFIG_I2C_RESET); up to 400 kHz on I2C0 and 1 MHz on
                   I2C1. No follower mode, no DMA, no polled mode
SPI        Yes     EUSART1 in synchronous mode as SPI master: modes 0-3,
                   8-16 bit words, MSB or LSB first (CONFIG_SPI_BITORDER),
                   304.7 kHz to 19.5 MHz, chip selects as GPIOs. Programmed
                   I/O, no DMA, no slave mode
TIMER      Yes     PWM on TIMER0-4, up to 3 channels each; no capture, no
                   dead-time insertion. Timer device counting
                   microseconds. The system tick is the SysTick
LETIMER    No
BURTC      Yes     Real-time clock (``CONFIG_EFR32_BURTC``) with one alarm,
                   from the LFXO, or from the LFRCO if the crystal does not
                   start. See :ref:`efr32-rtc`
SYSRTC     No
IADC       Yes     Normal mode, scan of up to 8 channels started by
                   ANIOC_TRIGGER; internal 1.21 V or AVDD reference, 12 to
                   17 bits; factory calibration applied. No timer or PRS
                   trigger, no DMA, no window compare
LDMA       No
MSC        No      Flash wait states only, no programming
WDOG       Yes     WDOG0, WDOG1 from the 1 kHz ULFRCO, 9 ms to 262 s; no
                   warning interrupt
Radio      No
========== ======= ==========================================================

.. _efr32-rtc:

Real-time clock
===============

``CONFIG_EFR32_BURTC`` makes the BURTC the RTC of NuttX. It counts the
seconds since 1970, up to the year 2106, with a resolution of 1/32768 s. The
latter is used with ``CONFIG_RTC_HIRES`` (and ``CONFIG_RTC_FREQUENCY=32768``)
or ``CONFIG_RTC_DATETIME``.

* The time is kept through a software or a watchdog reset. A reset by the
  RESET pin, which debug tools may use too, or a power cycle clears it. The
  time then starts at ``CONFIG_START_YEAR``, ``CONFIG_START_MONTH`` and
  ``CONFIG_START_DAY``, and the ``RTC_HAVE_SET_TIME`` ioctl returns false
  until the time is set.
* The alarm has a resolution of 1 second. A relative alarm expires up to
  1 second late, never early. A reset cancels the alarm.
* The first start of the LFXO adds about 0.15 s to the boot. If the crystal
  does not start in 1 second, the RTC runs from the LFRCO, which is only
  accurate to +/-3 %, and a warning is logged.
* There is no periodic interrupt, and no wake-up from EM2, EM3 or EM4.

Supported boards
================

.. toctree::
   :glob:
   :maxdepth: 1

   boards/*/*
