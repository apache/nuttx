==============
mthCoreH743-v1
==============

The mthCoreH743-v1 carrier board uses the digiLABs.pro coreH743-v1.0
MCU module.

.. figure:: mthcoreh743-v1-carrier.jpg
   :alt: Carrier board with the green coreH743 module and connectors
   :align: center
   :width: 85%

   Component side of the mthCoreH743-v1 carrier board.

The carrier provides:

1. USB HS HOST (by ULPI)
2. USB FS Device (by internal PHY)
3. ETHERNET 10/100 (RMII)
4. RGB888 (7 inch display 1024*600 pixels with capacitive touch)
5. Free GPIO by i2c io-expander
6. Power 1 - USB Type C
7. Power 2 - POE (IEEE 802.3af compliant PD interface)
8. Power 3 - DC Jack 24V
9. ESP32 (WiFi, Bluetooth)
10. LORA 433MHz with onboard & external antennas
11. uSD card memory
12. RS-485 interface on UART8

.. figure:: mthcoreh743-v1-display.jpg
   :alt: Front view of the carrier with the LCD and push buttons
   :align: center
   :width: 85%

   Display side with the 7-inch capacitive touchscreen.

coreH743-v1.0 MCU module
========================

The module integrates the STM32H743XIH6, its clock sources, power
regulator and external memory.  The board configures the Cortex-M7 core
for 480 MHz using the 12 MHz HSE.  A 32.768 kHz LSE is also available.

The following memory devices are on the module, not on the carrier:

* 32 MiB SDRAM (256 Mbit) on a 32-bit data bus
* 16 MiB Quad-SPI flash (128 Mbit)
* 4 GB eMMC on SDMMC1

The module measures 35 x 35 x 3.1 mm.  Its nominal input is 5 V (4 to
6 V allowed), and its 3.3 V regulator provides short-circuit and thermal
protection.  The module is rated for operation from -40 to +85 °C.

Configurations
==============

``nsh``
  NSH with FAT microSD support, without the emulator.

``nxSega``
  NSH with the ``sega`` application, an indexed L8 framebuffer and USB
  host input.  The board reserves memory for display buffers, the tile
  cache and tightly coupled code and data.

From a clean NuttX tree with the applications in ``../nuttx-apps``::

  ./tools/configure.sh -l -a ../nuttx-apps mthCoreH743-v1:nxSega
  make -j4

For CPU display transfers, run ``make menuconfig`` before building and
clear **Use DMA2D for STM32H743 L8 display transfers** under
**Application Configuration → Games → Sega Genesis**.

At the NSH prompt, run ``sega`` with a FAT microSD card containing
raw cartridge images in its ``sega`` directory.  No images are bundled.

.. figure:: mthcoreh743-v1-nxsega.jpg
   :alt: Game title screen on the LCD beside a USB Xbox controller
   :align: center
   :width: 85%

   The nxSega configuration running on the mthCoreH743-v1.

Build and boot
==============

Use matching NuttX and nuttx-apps checkouts with an Arm GNU embedded
cross compiler, GNU Make and the NuttX Kconfig tools.  The emulator uses
the Make build and also needs a host C compiler, Bash, curl, GNU tar,
sha256sum and patch.  See ``games/sega_genesis/README.md`` in nuttx-apps
for the verified source cache and offline build procedure.  To build
only the board and shell, substitute ``mthCoreH743-v1:nsh`` above.
Use a clean build directory when switching configurations.

Program the ELF ``nuttx`` over SWD with the target set to STM32H743XI,
or load ``nuttx.bin`` at ``0x08000000``.  Verify the image before reset.
No external flash loader or option byte changes are required for an
internal flash boot.  Use an RS-485 adapter, not a TTL serial cable.
UART8 uses PJ8 (TX), PJ9 (RX) and PA4 (direction).

Storage and input
=================

Insert a FAT microSD card before boot.  To check it without writing
to it, run::

  nsh> ls /dev
  nsh> mount -t vfat -o ro /dev/mmcsd0p0 /mnt
  nsh> ls /mnt/sega
  nsh> sega

The last command requires ``nxSega``.  Skip mounting if already mounted.
USB OTG HS uses an external ULPI PHY.  Connect a controller before launch.
Check for ``/dev/xboxa`` or ``/dev/kbda`` after a warm reset without
replugging the device.  The launcher prefers Xbox 360, then a USB HID
keyboard, then the serial console.

Display and memory
==================

With LTDC enabled the SDRAM heap is limited to 26 MiB from ``0xc0000000``.
The LTDC framebuffer reservation starts at ``0xc1c00000``.  The renderer
allocates its second scanout page from SDRAM and switches pages during
vertical blanking.  DMA2D copies pairs of indexed pixels without color
conversion.  The renderer requires exclusive access to the layer and
palette.  Do not place other buffers in the framebuffer reservation.

The accelerated preset uses 210 KiB of AXI SRAM for native frames, 128 KiB
of SRAM2 at ``0x30020000`` for decoded tiles, and the upper 16 KiB of DTCM
for hot state.  The board linker script and startup code load ITCM routines
from flash.  Keep the heap boundaries and linker script in sync.

To check display stability, exercise a moving scene at full resolution,
then quit and inspect the LTDC statistics.  ``fifo_windows`` counts
intervals with at least one underrun, not individual missed reads.
A stable test has zero windows and no pending underrun.  A static menu
alone is not a test of SDRAM contention.
