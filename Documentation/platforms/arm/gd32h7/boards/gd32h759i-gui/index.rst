==================
GD32GUI-WSVGA-H759
==================

.. tags:: arch:arm, chip:gd32h7, vendor:gigadevice

The GigaDevice GD32GUI-WSVGA-H759 is a graphics demonstration board for the
GD32H759IMK6 (Cortex-M7 at 600 MHz, 3840 KB flash, 1024 KB SRAM, BGA176),
with a 1024x600 LCD and a touch panel.

.. figure:: gd32h759i-gui.jpg
   :align: center
   :width: 450px

   GD32GUI-WSVGA-H759.

Features
========

- GD32H759IMK6 MCU, 25 MHz oscillator (HXTAL in bypass mode), 32.768 kHz
  crystal (LXTAL)
- Core supplied by the SMPS only (``CONFIG_GD32H7_PMU_SMPS``)
- 32 MB of SDRAM, 16-bit bus, at 165 MHz
- 1024x600 LCD with a 24-bit RGB interface
- GT911 capacitive touch controller
- GD25X512ME octal SPI NOR flash, 64 MB
- TF card socket
- Mini-USB connector on USBHS0 with the embedded PHY
- WM8978 audio codec, not supported yet

The board has no LED, no user key and no USB to serial bridge.

.. warning::

   Use a 5 V supply that can give 2 A. With a lower limit, the 3.3 V supply
   can drop and reset the board when the LCD backlight and the TF card are
   in use.

Pin mapping
===========

============ ============================ ==================================
Function     Pins                         Notes
============ ============================ ==================================
LCD          See ``board.h``              TLI, 51.25 MHz pixel clock
Backlight    PB8                          Active high
Touch I2C    PB6 (SCL), PB7 (SDA)         I2C0, GT911 at address 0x5d
Touch INT    PA5                          EXTI line 5
Touch reset  PA7                          Active low
TF card      PC12 (CK), PD2 (CMD),        SDIO0, 50 MHz. CMD needs the
             PC8 to PC11 (D0 to D3)       internal pull-up
NOR flash    PB2 (SCK), PB10 (CSN),       OSPI0, DQS is not connected
             PF8, PF9, PF7, PF6 (IO0 to
             IO3), PD4 to PD7 (IO4 to
             IO7)
SDRAM        See ``board.h``              EXMC device 0, at 0xc0000000
============ ============================ ==================================

Console
=======

The console of all the configurations is the mini-USB connector, as a
CDC/ACM device (0525:a4a7, ``/dev/ttyACM0`` on Linux). The system log goes
to the RAM log: read it with ``dmesg``.

To use the console through a J-Link instead, without the USB, disable
``CONFIG_CDCACM`` and ``CONFIG_USBDEV`` and enable
``CONFIG_SERIAL_RTT_CONSOLE``.

Flashing
========

The SWD signals are on the P1 header: pin 1 is 3V3, pin 2 SWDIO, pin 3 SWCLK
and pin 4 GND. With a J-Link::

    $ JLinkExe -device GD32H759IMK6 -if SWD -speed 4000 -autoconnect 1
    J-Link> loadfile nuttx.hex
    J-Link> r
    J-Link> g

Configurations
==============

fb
--

The ``sdram`` configuration plus the LCD as ``/dev/fb0``: RGB565, with two
frame buffers in the SDRAM and 60 frames per second. Test it with the ``fb``
example.

littlefs
--------

The ``nsh`` configuration plus the octal NOR flash as ``/dev/ospiflash``. The
flash is mounted on ``/flash`` if it holds a LittleFS file system. It is
never formatted at boot, because the board is shipped with data in it. The
command below creates the file system if there is none, and **erases the
factory data**::

    nsh> mount -t littlefs -o autoformat /dev/ospiflash /flash
    nsh> fstest -n 4 -m /flash

lvgl
----

The ``fb`` configuration plus the touch controller as ``/dev/input0`` and the
LVGL demos::

    nsh> lvgldemo widgets
    nsh> lvgldemo benchmark

nsh
---

NuttShell on the USB console, without any external memory.

sdio
----

The ``nsh`` configuration plus the TF card socket as ``/dev/mmcsd0``. The card
detect contact is not connected, so the card has to be in the socket at
boot::

    nsh> mount -t vfat /dev/mmcsd0 /mnt/sdcard

sdram
-----

The ``nsh`` configuration plus the SDRAM as a second heap region and the
``ramtest`` tool.

Status
======

Validated on hardware, with the console on RTT:

- the SDRAM: ``ramtest`` on the 32 MB;
- the LCD and the touch panel: ``lvgldemo widgets`` for 30 minutes, with
  stable memory;
- the TF card at 50 MHz: 32 MB written, read back and compared, at
  10 MB/s (write) and 17 MB/s (read);
- the octal NOR flash: LittleFS, ``fstest`` and files kept across resets.

Not validated yet: the USB console. The audio codec is not supported yet.
