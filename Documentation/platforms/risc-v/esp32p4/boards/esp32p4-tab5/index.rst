.. _esp32p4-tab5:

==============
M5Stack Tab5
==============

.. tags:: arch:risc-v, chip:esp32p4, vendor:espressif

.. figure:: esp32p4-tab5-m5stack-1.png
   :align: center
   :alt: M5Stack Tab5

   M5Stack Tab5 (front)

The `M5Stack Tab5 <https://docs.m5stack.com/en/products/sku/k145>`_ is a
portable HMI tablet built around the ESP32-P4 (dual RISC-V) application
processor, paired with an ESP32-C6 companion module for Wi-Fi 6 / BLE /
Thread connectivity over SDIO.

This NuttX port brings up the parts of the board that work with the upstream
ESP32-P4 drivers only — no out-of-tree driver patches are required.  The
display and the other peripherals are **not** implemented yet; their pin
assignments are documented below so they can be added later.

.. figure:: esp32p4-tab5-m5stack-2.png
   :align: center
   :alt: M5Stack Tab5 rear view

   M5Stack Tab5 (rear): PCB, NP-F550 battery bay and M5-Bus connector

Features
========

* ESP32-P4 (dual RISC-V @ 360 MHz), 16 MB flash, 32 MB Octal PSRAM
* ESP32-C6-MINI-1U companion (Wi-Fi 6 / BLE / Thread) over SDIO2
* 5" MIPI-DSI IPS display, 720x1280 (ST7121 or ST7123 on supported
  units; older revisions use ILI9881C + GT911)
* ES8388 audio codec + NS4150B speaker amp, ES7210 microphone array
* SC2356 2 MP MIPI-CSI camera
* BMI270 6-axis IMU, RX8130CE RTC, INA226 power monitor
* Two PI4IOE5V6408 I2C IO expanders
* NP-F550 battery via IP2326 charger, USB Type-C (OTG) + Type-A host
* RS485 (SIT3088), microSD, M5-Bus 30-pin + Grove HY2.0-4P

Supported features
==================

+------------------------+--------------------------------------------------+
| Peripheral             | Status                                           |
+========================+==================================================+
| UART / USB-Serial-JTAG | Yes (NSH console on the USB-C port, ``ttyACM``)  |
+------------------------+--------------------------------------------------+
| I2C0                   | Yes (``/dev/i2c0``, SDA=GPIO31, SCL=GPIO32)      |
+------------------------+--------------------------------------------------+
| PSRAM                  | Yes (32 MB Octal)                                |
+------------------------+--------------------------------------------------+
| GPIO / BOOT button     | Yes                                              |
+------------------------+--------------------------------------------------+
| IO Expander (both)     | Yes                                              |
+------------------------+--------------------------------------------------+
| MIPI-DSI host          | Yes                                              |
+------------------------+--------------------------------------------------+
| ST7121/ST7123          | Yes                                              |
+------------------------+--------------------------------------------------+
| microSD                | Yes (SPI3 or experimental native SDMMC)          |
+------------------------+--------------------------------------------------+

Not yet implemented (pins and I2C addresses documented below):

* Audio (ES8388 / ES7210), camera (SC2356)
* INA226 power monitor — battery rail, 5 mOhm shunt (bus voltage = battery
  voltage; positive current = discharging, negative = charging)
* RX8130CE RTC, ESP32-C6 Wi-Fi

Pin mapping
===========

The SPI signals listed for GPIOs 39 to 44 correspond to the
``sdmmc_spi`` configuration.

============ =========================================================
GPIO         Function
============ =========================================================
5            M5-Bus SCK
6            PC_TX (debug UART)
7            PC_RX (debug UART)
8-15         ESP32-C6 SDIO2 bus (D3-D0, IO2, RST, CK, CMD)
16, 17       M5-Bus general / PB_IN
18           M5-Bus MOSI
19           M5-Bus MISO
20           RS485 TX
21           RS485 RX
22           LCD backlight enable (LEDA, via ME2212 boost)
23           Touch interrupt (TP_INT; ST7121/ST7123 or GT911)
26           I2S DSDIN (audio data to ES8388)
27           I2S SCLK (audio bit clock)
29           I2S LRCK (audio word clock)
30           I2S / camera MCLK
31           I2C0 SDA (touch, audio, IMU, RTC, power-mon, IO exp)
32           I2C0 SCL
34           RS485 direction (DE/RE)
35           BOOT button
36           Camera MCLK
37           M5-Bus TXD0
38           M5-Bus RXD0
39           SD DAT0 (SPI MISO)
40           SD DAT1
41           SD DAT2
42           SD DAT3 (SPI CS)
43           SD CLK (SPI SCK)
44           SD CMD (SPI MOSI)
52           M5-Bus PB_OUT
53           Grove SDA
54           Grove SCL
============ =========================================================

.. note::
   The MIPI-DSI data/clock lanes are dedicated MIPI pins (powered by
   ``VDD_MIPI_DPHY``) and are not part of the GPIO matrix.  The panel has no
   GPIO reset line (``BSP_LCD_RST = NC``); it is reset by the board power-on
   reset.  ``LCD_EN`` and ``TOUCH_EN`` are driven by IO expander 0x43
   (P4 = LCD_EN, P5 = TOUCH_EN).

I2C device address map
======================

======= ====================================================
Address Device
======= ====================================================
0x10    ES8388 audio codec
0x14    GT911 touch (older ILI9881 units)
0x32    RX8130CE RTC
0x40    ES7210 microphone array
0x41    INA226 power monitor
0x43    PI4IOE5V6408-1 IO expander (LCD_EN / TOUCH_EN)
0x44    PI4IOE5V6408-2 IO expander (USB / Wi-Fi enables)
0x55    ST7123 touch controller
0x68    BMI270 IMU
======= ====================================================

Chip revision
=============

The Tab5 ships with ESP32-P4 **revision v1.0**.  The ``nsh`` defconfig sets
``CONFIG_ESP32P4_SELECTS_REV_LESS_V3=y`` accordingly.  A harmless boot warning
is printed because the upstream default targets rev >= 3.0.

Display panel and touch controller
==================================

The Tab5 ships in two hardware variants, and they always come as a pair:

======================= ============================ ==========================
Variant                 Panel                        Touch controller
======================= ============================ ==========================
Earlier units           ILI9881C                     GT911 (I2C ``0x14``)
Later units             ST7121 / ST7123              ST7123 (I2C ``0x55``)
======================= ============================ ==========================

The panels need different initialization tables and different display
timings, so the wrong selection leaves the panel lit but black, and the wrong
touch selection fails the bring-up with::

    ERROR: failed to register ST7123: -5

Identify the board by scanning I2C0 with the ``nsh`` configuration. The
address that answers tells which variant is fitted, and therefore which
panel family to select::

    nsh> i2c dev -b 0 0x03 0x77

Select the panel with ``ESP32P4_TAB5_LCD_ST7121`` (the default),
``ESP32P4_TAB5_LCD_ST7123`` or ``ESP32P4_TAB5_LCD_ILI9881C``, and the touch
controller with ``ESP32P4_TAB5_TOUCH_ST7123`` (the default) or
``ESP32P4_TAB5_TOUCH_GT911``, both under the board menu.

For later units, select ``ESP32P4_TAB5_LCD_AUTO`` to use a single
firmware configuration with either Sitronix panel. The board resets the
LCD via the low I/O expander, releases the reset as an input with pull-up,
and reads the firmware ID at I2C address ``0x55`` before DSI initialization.
ID ``0x01`` selects ST7121 and ID ``0x03`` selects ST7123. Unrecognized IDs
or failed transfers after bounded retries fail LCD initialization rather
than selecting a guessed panel. When touchscreen support is enabled in
AUTO mode, use the ST7123 touch driver.

AUTO is opt-in; the existing manual selections and the default ST7121
configuration remain available. ILI9881C and GT911 require manual
selection. AUTO uses native MADCTL 0x00 for both Sitronix panels (also used in
manual Sitronix selection). The framebuffer remains 720 by 1280 RGB565.
Applications must use a common native-coordinate convention for both
panels; landscape presentation and matching touch mapping remain the
application's responsibility. This changes the previous ST7123 scan
direction, so applications using the old orientation must adapt their
drawing and touch mapping. No framebuffer rotation or PPA copy is added. Manual Sitronix selection
uses the same reset and power sequencing as AUTO. Optional 180-degree
rotation belongs to the application, which may use PPA when appropriate.
The application must keep its touch mapping consistent. The driver does
not change scan direction on keyboard attachment.

For ST7121 the DSI link uses 900 Mbps, 70 MHz DPI, continuous HS clock
and no per-frame ACK. Its DCS setup completes before video starts.
The working ST7121 link and command settings were referenced from
`98TAB5 by mochimochi-man <https://github.com/mochimochi-man/98TAB5>`_.

Both panels report their identification at boot, which confirms the
selection. The ILI9881C answers ``98 81`` in the first two ID registers::

    ili9881c: panel ID 98 81 5c
    gt911: product "911" (39 31 31 00) fw 1060

On the GT911 units the touch interrupt line has a pull-up to 3V3 that keeps
the controller from scanning, so the board drives it low instead of using it
as an interrupt. Contacts are picked up when the device is read.

Configurations
==============

gpio
----

This is a test for the GPIO driver. It uses GPIO2 as output and
GPIO3 as an interrupt pin.

At the nsh, we can turn the outputs on and off with the following::

    nsh> gpio -o 1 /dev/gpio0
    nsh> gpio -o 0 /dev/gpio0

We can use the interrupt pin to send a signal when the interrupt fires::

    nsh> gpio -w 1 /dev/gpio1

The pin is configured as a rising edge interrupt, so after issuing the
above command, connect it to 3.3V.

lvgl_demo
---------

LVGL demo configuration with touch support.

.. note::
   This configuration redirects the console to UART0 instead of the USB Serial/JTAG port
   and sets a custom entry point to open LVGL demo on screen.

.. code-block:: console

   $ ./tools/configure.sh esp32p4-tab5:lvgl_demo
   $ make -j


lvgl_term
---------

LVGL terminal configuration with touch support.

.. note::
   This configuration starts the LVGL terminal on the panel as its entry
   point, and it runs its own NSH on a pseudo-terminal. The console is kept
   on the USB Serial/JTAG port (exposed as ``ttyACM`` on the host), which
   carries the system log.

.. code-block:: console

   $ ./tools/configure.sh esp32p4-tab5:lvgl_term
   $ make -j


nsh
---

Basic NuttShell configuration (console enabled over the USB Serial/JTAG port,
exposed as ``/dev/ttyACM0`` on the host).  Brings up the I2C0 bus.

python
------

This configuration enables the Python for ESP32-P4 on Tab5.
Please refer to the :doc:`Python Interpreter </applications/interpreters/python/index>` page.

sdmmc_native
------------

This experimental configuration uses the four-bit SDMMC bus on slot 0
of pre-v3 ESP32-P4 boards. It requires exclusive use of the SD host.
Leave SMP, SPI card access and the companion SDIO interface disabled.

Use an SDHC or SDXC card with a FAT volume.
The NuttX MMCSD driver issues CMD17 and CMD18 reads.
When CMD18 ends at the last sector and both byte counts and DMA
completion checks pass, the next CMD13 may report OUT_OF_RANGE.
The driver accepts only status ``0x80000900`` for the same card in
this case. This indicates a card ready for data in transfer state.

The driver compares sector zero before and after bus configuration.
It registers a read-only
block device at ``/dev/mmcsd0`` and attempts to mount it on ``/mnt``.
The boot process can continue if the mount fails. Check the mount
before reading any files::

   nsh> mount
   nsh> ls /mnt

The DMA transfer size is limited to 8192 bytes per chunk. If the host
cannot safely recover a failed read, subsequent reads may fail until
reinitialization. This configuration does not support hot swapping.

sdmmc_native_rw
---------------

This opt-in variant permits writes to a fixed microSD card. It uses
the same MMCSD upper half and 16-sector limit as sdmmc_native.
The controller issues CMD24 or CMD25 and waits for the card to return
to transfer state. An uncertain write stops further I/O until restart.
A failed multi-block request may already have changed the medium.

The socket has no mechanical write-protect switch. Card protection
reported in the CSD is honored. A protected card is mounted read-only.
No test file is created by the board driver. Unmount before shutdown.
Do not remove the card while powered.

Both native configurations support CONFIG_PXSD_P4_ONEBIT to skip
the wide transition. A data mismatch after a completed width switch
causes a single narrow verification attempt before mounting. A timeout
with uncertain DMA ownership requires a restart.

sdmmc_spi
---------

This configuration is used to mount a FAT/FAT32 SD Card into the OS' filesystem.
It uses SPI to communicate with the SD Card, defaulting to SPI3.

The SD slot number, SPI port number and minor number can be modified in ``Application Configuration → NSH Library``,
however those are fixed by board design.

The bringup process will automatically mount the SD Card to ``/mnt`` if SD Card is present.

To manually mount the SD Card, make sure ``/dev/mmcsd0`` exists and then execute the following commands::

    nsh> ls /dev
    /dev:
    console
    mmcsd0
    null
    ttyS0
    zero
    nsh> mount -t vfat /dev/mmcsd0 /mnt

This will mount the SD Card to ``/mnt``. Now, you can use the SD Card as a normal filesystem.
For example, you can read a file and write to it::

    nsh> ls /mnt
    /mnt:
    hello.txt
    nsh> cat /mnt/hello.txt
    Hello World
    nsh> echo 'NuttX RTOS' >> /mnt/hello.txt
    nsh> cat /mnt/hello.txt
    Hello World!
    NuttX RTOS
    nsh>

Building and flashing
=====================

.. code-block:: console

   $ ./tools/configure.sh esp32p4-tab5:nsh
   $ make -j

The NuttX image must be flashed at offset ``0x2000`` (the SIMPLE_BOOT
application offset for the ESP32-P4):

.. code-block:: console

   $ esptool.py -c esp32p4 -p /dev/ttyACM0 -b 921600 write_flash 0x2000 nuttx.bin

Then open the console:

.. code-block:: console

   $ picocom -b 115200 /dev/ttyACM0
   nsh>
