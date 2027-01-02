===================
PortalPlayer PP502x
===================

.. tags:: arch:arm, chip:pp502x

The PortalPlayer PP502x family has two ARM7TDMI cores, a 128 KiB internal SRAM,
an SDRAM interface and the peripherals of a portable media player. The port
runs the main core (CPU) from SDRAM and keeps the second core (COP) asleep:
the ARM7TDMI support of NuttX is for one core.
The PP5022C of the iPod Video 5.5G is the part that the port was developed on.

Supported Features
==================

* Both banks of the interrupt controller, with the high bank cascaded through
  bit 30 of the normal bank
* System timer on Timer 1, and ``up_udelay()`` on the free-running microsecond
  counter
* The 16550 compatible UART 0 through the generic 16550 driver, as console
* Core clock: the 24 MHz crystal, or the 80 MHz PLL when
  ``CONFIG_PP502X_PLL_BOOST`` is set (the default)
* Idle by stopping the core until an interrupt
* The CPU cache, turned on during start-up
* The size of the SDRAM (32 MiB or 64 MiB), probed during start-up
* GPIO ports A to L: pin function, direction and value, and a handler per
  pin on the three GPIO interrupts. A pin interrupts on a level or on each
  change
* The I2C controller as a polled master (``CONFIG_PP502X_I2C``), with these
  limits:

  * every transfer ends with a stop, so there is no repeated start and
    ``I2C_M_NOSTOP`` is not honoured;
  * a write, with the ``I2C_M_NOSTART`` messages that continue it, holds at
    most four bytes;
  * a read is split into transfers of four bytes with a stop between them,
    which reads correctly from a device whose register address advances
    across a stop;
  * the frequency of a message is not used: the driver sets the bus clock
    divider to ``CONFIG_PP502X_I2C_CLKDIV``, by default the value that the
    boot code of the iPod Video leaves;
  * zero-length messages and 10-bit addresses are refused.

  A transfer that the slave does not acknowledge returns ``-ENXIO``. A
  controller that stays busy for a second is reset and the transfer returns
  ``-ETIMEDOUT``. On the iPod Video the first transfer after that reset
  returns ``-ENXIO`` and the next one succeeds, so the caller repeats it.
  The cause is not known.
* PWM channel 0 as a PWM lower half (``CONFIG_PP502X_PWM``). The output
  frequency is the crystal frequency / 256 divided by an integer divider.
  The driver divides the crystal frequency / 256 by the request, which is in
  whole Hz, and rounds the result to the nearest integer, which must be from
  2 to 65536. On the iPod Video requests of 2 Hz to 62500 Hz are accepted and
  the output is 2 Hz to 46875 Hz. The duty has 255 steps, and a duty of 0
  stops the output.
* Timer 2 as a oneshot timer lower half (``CONFIG_PP502X_ONESHOT``). It
  counts microseconds, and the longest delay is 0x1fffffff microseconds,
  about 537 seconds. The current count is a 32-bit microsecond counter, which
  wraps after about 71 minutes.
* The serial opto port (``CONFIG_PP502X_SERIAL_OPTO``), which receives 32-bit
  words on a clock from the sender: the lower half of the iPod click wheel
  driver (``CONFIG_INPUT_IPOD_CLICKWHEEL``)

Not Supported
=============

DMA, I2S, the ATA controller, USB and the LCD interface have no driver. Of the
power management unit only the real-time clock has a driver. The register maps
of the blocks that the port does not use are not defined.
The iPod Video does not use the LCD interface: its panel is behind a Broadcom
BCM2722 video co-processor, which the LCD driver of the board drives.

The common ARM7TDMI code selects ``CONFIG_ARCH_DCACHE`` and
``CONFIG_ARCH_ICACHE``. Their operations in ``arm_cache.S`` use CP15
instructions, which an ARM7TDMI does not have. The ``nsh`` and ``ostest``
configurations do not link them. A configuration that reaches them, such as
the ELF loader, ``mmap`` or reset on assert, is not supported.

The port builds with Make and with CMake.

Supported Boards
================

.. toctree::
   :glob:
   :maxdepth: 1

   boards/*/*
