========================================
``sega`` Sega Genesis emulator
========================================

The ``sega`` application runs a raw cartridge image from a filesystem.
It uses Musashi for the Motorola 68000, a silent Z80 for shared-memory
handshakes and a software video display processor (VDP).  No games are
included.  Changing cartridges does not require rebuilding NuttX.

Requirements
============

* A flat Cortex-M7 build with mount points, ``CONFIG_VIDEO_FB`` and
  ``CONFIG_FB_CMAP``.  The application writes an 8-bit indexed framebuffer
  at ``/dev/fb0`` and programs its palette.  Give it exclusive use of the
  display.  A true-color framebuffer is not a substitute.
* A heap large enough to hold the entire image in one allocation, the CPU
  tables, 64 KiB of work RAM, 8 KiB of Z80 RAM, video state and optional
  caches.  External RAM is normally needed.  CPU tables are reused across
  launches; cartridge and raster storage are released on exit.
* The Make build requires a host C compiler, Bash, curl, GNU tar,
  sha256sum and patch. It prepares pinned CPU sources after verifying
  their SHA-256 digests. For offline use, set ``GENESIS_DOWNLOADS`` to
  an absolute path containing the files listed in the application README.
  The build generates the opcode tables on the host.

Configuration
=============

In ``make menuconfig``, select **Application Configuration → Games →
Sega Genesis** (``CONFIG_GAMES_SEGA_GENESIS``).  The default priority is
100 and the default stack is 16384 bytes.  Choose a startup resolution.
The viewport is centered and fitted to the panel;
changing it does not change LCD timing.

The ``mthCoreH743-v1:nxSega`` preset enables DMA2D transfers and TCM.
For CPU copies, clear **Use DMA2D for STM32H743 L8 display transfers**
(``CONFIG_GAMES_SEGA_GENESIS_DMA2D``) in the Sega Genesis menu.  This
also disables AXI frame storage and the overlapping pipeline.  The generic
STM32 DMA2D driver can remain enabled for other users.

With DMA2D enabled, ``nxSega`` reserves 210 KiB in AXI SRAM for the
working image and two page histories. The CPU can prepare a second band
while DMA2D transfers the first one to the inactive SDRAM page. Under
load PAL can step down to 25 presentations per second before 20 or 15.

The menu also offers **Adaptive frame rate** and, when hardware counters
are available, **Show performance statistics on exit**.  The renderer
manages its 128 KiB tile cache automatically.  The mthCoreH743-v1 uses
reserved SRAM2; other boards use the heap.  Dispatch caching and idle
loop detection are internal settings.  No per-game options are needed.

Starting a cartridge
====================

Use a raw, non-interleaved image that you are authorized to run.  Extract
archives first.  The browser accepts ``.bin``, ``.gen`` and ``.md`` names
without regard to case.  An image must have an even size from 512 bytes to
8 MiB, a SEGA header and an aligned reset address within the image.

Put files under ``/mnt/sega`` and run::

  nsh> sega

The launcher reuses an existing FAT mount at ``/mnt`` or tries to mount
``/dev/mmcsd0p0`` as VFAT on ``/mnt``.  Enable FAT and the appropriate
storage driver for automatic mounting.  If the directory is absent, it
scans ``/mnt`` instead.  The scan is not recursive.  Enter the number
shown on the console.  The LCD browser additionally needs a 1024 by 600
indexed display and ``CONFIG_NXFONT_MONO5X8``.

To skip the browser, pass an absolute path, for example::

  nsh> sega /mnt/sega/example.gen

Normal quit returns to the list after a browser launch and to the shell
after a direct launch.  Only one session may own the emulator at a time.

Controls
========

Connect devices before starting ``sega``.  The game list and each game
select the first available input in this order: Xbox 360, USB HID
keyboard, NSH console.  The ``nxSega`` preset enables both USB drivers.

* **Console:** ``P`` sends Start.  ``A`` and ``D`` move horizontally,
  ``S`` stops, ``W`` and ``V`` pulse up and down.  ``Z``, ``X`` and ``C``
  send the three action buttons.  ``Q`` quits.
* **USB keyboard:** use the arrows or WASD, ``Z``/``X``/``C``, Enter for
  Start and Escape to quit.  The keyboard must provide key events rather
  than raw scancodes or a byte stream.
* **Xbox 360:** use the D-pad and A/B/X for the three action buttons.
  Hold Start+A+B+X for 120 guest frames to quit.  If USB input is lost,
  the console takes over until the next menu or game starts.

Press ``R`` on the console or keyboard, or Y on the controller, to change
resolution.  Hold keyboard Enter or controller Start for three seconds to
end the session and open the list, even after a direct launch.  Release
before choosing a new image.  This does not save progress.

Limitations
===========

Audio output, cartridge bank switching and persistent cartridge saves are
not implemented.  Z80 execution is deferred until a shared RAM read and
FM status is approximated.  Timing is derived from the region header.
The adaptive scheduler can reduce display submissions without skipping
guest scanlines.  Guest updates and LCD submissions are different rates.
