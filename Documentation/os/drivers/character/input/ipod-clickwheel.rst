================
iPod Click Wheel
================

``drivers/input/ipod_clickwheel.c`` decodes the frames of the click wheel
module of the iPod and reports the five buttons, the rotation of the wheel
and the hold switch as a keyboard through the keyboard upper half. It is
enabled with
``CONFIG_INPUT_IPOD_CLICKWHEEL``.

The Module
==========

The module is a wheel with five buttons and a controller of its own. The
controller sends 32-bit frames on a clock that it generates, the least
significant bit first, without a chip select. With the bit that is received
first in bit 0, a frame is:

========= ===============================================================
Bits      Meaning
========= ===============================================================
7:0       ``0x1a``
12:8      Buttons: Select, Right, Left, Play/Pause and Menu, from bit 8
22:16     Position of the finger, 0 to 95, increasing clockwise
30        A finger is on the wheel
31        1
========= ===============================================================

The driver sends the command ``0x8001052a`` when the device is opened, after
which the module of the iPod Video sends frames.

Compatibility
=============

The driver was tested with the module of the iPod Video (5th generation).
Published captures of the module of the iPod (4th generation) and of the iPod
photo show the same frame, and other firmware for the iPod decodes the same
frame on the iPod mini (2nd generation), the iPod nano (1st to 3rd
generation) and the iPod classic. The iPod nano (4th generation) adds a frame
for two fingers, which the driver does not decode. The earlier models with a wheel
that is read through GPIO pins are a different design.

Keys
====

Every key is a special key (``KEYBOARD_SPECPRESS`` and ``KEYBOARD_SPECREL``):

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

A step is ``CONFIG_INPUT_IPOD_CLICKWHEEL_STEPS`` of the 96 positions (4 by
default, 24 steps in a turn). A finger that rests on the wheel is not
reported.

Hold Switch
===========

The module sends no frame while the hold switch of the iPod is on and
resumes when hold is off. A board that reads the switch passes the driver a
``struct ipod_clickwheel_hold_s`` with two callbacks:

``state``
  Return true while hold is on.

``attach``
  Attach and enable an interrupt on each change of the switch, or disable
  and detach it when the handler is ``NULL``. The driver attaches it when the
  device is first opened and detaches it when the last reader closes the
  device.

The handler queues a job that reads the switch and reports a change. The
driver reports the switch as ``KEYCODE_LSCROLLLOCK``, the locking key of the
USB HID usage table, which stays down while it is locked as a slide switch
does:

* At hold on, it reports the release of each button that is still down,
  because no later frame carries that release, drops a partial step of the
  wheel, and then reports the press of ``KEYCODE_LSCROLLLOCK``.
* At hold off, it reports the release of ``KEYCODE_LSCROLLLOCK``.
* When the device is opened with hold on, the press of
  ``KEYCODE_LSCROLLLOCK`` is the first event.

The application decides what hold means for the other keys.

Lower Half
==========

The receiver of the frames is the lower half. It implements the methods of
``struct ipod_clickwheel_ops_s`` in
``include/nuttx/input/ipod_clickwheel.h`` and passes each frame to ``ipod_clickwheel_frame()`` from a thread:

``start``
  Switch the receiver on. The driver calls it when the device is first opened
  and then sends the command with ``send``.

``stop``
  Switch the receiver off. The driver calls it when the last reader closes the
  device.

``send``
  Send one 32-bit command word to the module. A receiver without a line to
  the module leaves it ``NULL``.

``ipod_clickwheel_frame()`` returns ``-EPROTO`` for a word that is not a frame
of the module, as after a slip of the bit count, so that the receiver can
synchronize again.

The board registers the device with
``ipod_clickwheel_register(lower, hold, "/dev/kbd0")``, where ``hold`` is
``NULL`` on a board without the switch. The serial opto port of the
PortalPlayer PP502x (``arch/arm/src/pp502x/pp502x_serial_opto.c``) is a lower
half.
