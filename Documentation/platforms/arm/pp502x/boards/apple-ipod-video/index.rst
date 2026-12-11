================
Apple iPod Video
================

.. tags:: arch:arm, chip:pp502x, vendor:apple

The Apple iPod Video, 5th generation (5G) and 5.5G (A1136), has a PortalPlayer
PP502x, 32 MiB or 64 MiB of SDRAM and a hard drive. The 5.5G is model MA446LL/A.
One board covers both generations. The port was developed on a 5.5G
(MA446LL/A) and also runs on a 5G with 32 MiB; ``ostest`` passes on both
in a build that reports over USB in place of the UART.

The start-up code finds the size of the SDRAM and gives the heap all of it. The
image is linked in the first 32 MiB.

The PP502x is described in :doc:`../../index`.

Serial Console
==============

The console is UART 0, which the port routes to the dock connector, at the
default of the 16550 driver (115200 baud, 8N1). The UART takes the 24 MHz
crystal as its clock. The UART 0 console was not tested on hardware: the tests
on hardware used an out-of-tree USB CDC ACM driver as the console instead.

GPIO
====

With ``CONFIG_DEV_GPIO`` the board registers up to three pins:

=============== ========= ================================================
Device          Type      Pin
=============== ========= ================================================
``/dev/gpio0``  input     USB power (port L, pin 4), high with 5 V present
``/dev/gpio1``  output    backlight LED switch (port L, pin 7); set low
                          when registered; not registered when the LCD
                          driver is enabled
``/dev/gpio2``  interrupt hold switch (port A, pin 5), low with hold on;
                          interrupts on each change, and is an input when
                          the click wheel takes the interrupt
                          (``CONFIG_PP502X_SERIAL_OPTO``)
=============== ========= ================================================

The LED switch alone does not light the backlight: the dimmer circuit
(port B, pin 3 and port D, pin 7) has to be enabled as well, which the LCD
driver does.

LCD
===

The 320x240 panel is driven by a Broadcom BCM2722 video co-processor, whose
host registers the CPU sees on the external bus from 0x30000000, one per
64 KiB. With ``CONFIG_LCD`` the board provides an LCD driver
(``CONFIG_APPLE_IPOD_VIDEO_LCD``), and with ``CONFIG_LCD_FRAMEBUFFER`` and
``CONFIG_VIDEO_FB`` it registers the panel as ``/dev/fb0`` from
``board_late_initialize()``. The format is RGB565. The driver keeps a copy of the frame in SDRAM and sends each update to
the co-processor widened to an even column and an even width, because the
co-processor takes whole pairs of pixels. The LCD power setting switches the
backlight on and off at the brightness the dimmer circuit starts at.

The co-processor has to be powered and running its firmware, and its window on
the external bus set up, when the driver starts. The boot ROM does this before
it loads the OS image, and the driver relies on it: it does not load
co-processor firmware, and it fails with ``-ENODEV`` when the co-processor is
not powered or does not answer.

Click Wheel
===========

With ``CONFIG_PP502X_SERIAL_OPTO`` the board registers the click wheel as the
keyboard ``/dev/kbd0``. The serial opto port of the chip receives the frames
of the wheel module, and ``drivers/input/ipod_clickwheel.c`` decodes them.
Every key is a special key (``KEYBOARD_SPECPRESS`` and
``KEYBOARD_SPECREL``):

======================= ================= ===================================
Control                 Keycode           Events
======================= ================= ===================================
Select                  ``KEYCODE_ENTER`` press, and release when let go
Menu                    ``KEYCODE_MENU``  press, and release when let go
Play/Pause              ``KEYCODE_PAUSE`` press, and release when let go
Left                    ``KEYCODE_LEFT``  press, and release when let go
Right                   ``KEYCODE_RIGHT`` press, and release when let go
Wheel, clockwise        ``KEYCODE_DOWN``  a press and a release for each step
Wheel, counterclockwise ``KEYCODE_UP``    a press and a release for each step
======================= ================= ===================================

The wheel has 96 positions in a turn, and a step is
``CONFIG_INPUT_IPOD_CLICKWHEEL_STEPS`` positions (4 by default, 24 steps in a
turn). A finger that rests on the wheel is not reported.

The port is switched on while ``/dev/kbd0`` is open and off when the last
reader closes it.

The board also gives the driver the hold switch. The wheel module sends
nothing while hold is on and resumes when hold is off. The driver reports
hold on as a press of ``KEYCODE_LSCROLLLOCK``, after the release of any
button that is still down, and hold off as its release; ``/dev/gpio2`` still
reads the switch.

Installing
==========

The image is a flat binary that is linked at address 0 and starts with the
exception vector table. The boot ROM loads the OS image of the firmware
partition to the start of SDRAM and enters it at its first byte. The start-up
code copies the image to the start of SDRAM if it was loaded elsewhere.

Writing the image over the OS image of the firmware partition replaces the
installed OS. Save the installed image first and keep it outside the iPod, and
use an iPod that holds nothing you need. ``ipodpatcher`` from the Rockbox
utilities reads and writes the firmware partition; the
`Rockbox wiki <https://www.rockbox.org/wiki/IpodPatcher>`__ has the binaries
for Linux, macOS and Windows and points at the source. It needs raw disk
access, so run it as root, and give it the device node if it finds more than
one disk or the iPod is formatted for macOS.

1. Put the iPod in disk mode and connect it to the host.
2. Check the layout. Continue only if the tool reports the iPod Video::

     ipodpatcher --scan
     ipodpatcher -l

3. Save the installed OS image and the firmware partition::

     ipodpatcher -rf original.ipod
     ipodpatcher -r firmware-partition.bin

4. Build ``nuttx.bin`` with ``make`` and pack it into the file format of
   ``ipodpatcher``. The file is a 4 byte checksum, the 4 byte model tag
   ``ipvd`` and the image. The checksum is big-endian and is 5 plus the sum of
   all bytes of the image, modulo 2^32. For example::

     python3 - <<'PY'
     import struct
     d = open("nuttx.bin", "rb").read()
     d += b"\0" * (-len(d) % 4)
     open("nuttx.ipod", "wb").write(
         struct.pack(">I", (5 + sum(d)) & 0xffffffff) + b"ipvd" + d)
     PY

5. Write the image over the OS entry. ``-wf`` checks the tag and the
   checksum::

     ipodpatcher -wf nuttx.ipod

6. Restart the iPod. To return to the saved OS, write it back with
   ``ipodpatcher -wf original.ipod``.
   With the replaced entry the disk mode gesture of the installed OS is not
   available, so use the one of the boot ROM: slide Hold on and off, hold Menu
   and Select to reset the iPod, then hold Select and Play/Pause until the
   disk mode screen shows.

Configurations
==============

nsh
---

Configures the NuttShell (NSH) on the console. The configuration has no
board-specific start-up commands. It registers three pins with the GPIO
driver and has the ``gpio`` example of ``apps/examples/gpio``.
The I2C bus of the power management unit and the audio codec is ``/dev/i2c0``,
and the ``i2c`` tool is built in.
The system time is set from the real-time clock of the power management unit
(PCF50605) at start-up, and ``date -s`` sets that clock. A clock that holds no
valid time leaves the system time at 1970 until ``date -s``.
PWM channel 0, which drives the piezo speaker, is ``/dev/pwm0``, and the
``pwm`` example is built in. It sounds a tone on the speaker::

    nsh> pwm -f 440 -d 50 -t 4
    pwm_main: starting output with frequency: 440 channel: 1 duty: 00007fff
    pwm_main: stopping output

The click wheel is registered as ``/dev/kbd0`` and the ``kbd`` command of
``apps/system/kbd`` prints its events: ``kbd /dev/kbd0``.

tone
----

The ``nsh`` configuration with the audio tone driver in place of the ``pwm``
example. The piezo speaker is ``/dev/tone0``, on PWM channel 0 and the
oneshot timer, and ``/dev/pwm0`` is not registered. A string written to the
device plays as a tune::

    nsh> echo "L8eefggfedccdeL6eL16dL4d" > /dev/tone0

ostest
------

Configures the OS test of ``apps/testing/ostest`` as the init program. On
completion the console shows ``ostest_main: Exiting with status 0``.

fb
--

The ``nsh`` configuration with the LCD frame buffer front end and the ``fb``
example of ``apps/examples/fb``. ``fb`` draws six nested rectangles, and
``fb -p smpte`` draws seven colour bars. The LCD driver takes the backlight
LED pin, so ``/dev/gpio1`` is not registered::

    nsh> fb
    nsh> fb -p smpte
