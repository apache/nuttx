===========================
GigaDevice GD32VW553K-START
===========================

.. tags:: arch:risc-v, chip:gd32vw55x, vendor:gigadevice

The GD32VW553K-START is the GigaDevice evaluation board for the GD32VW553KMQ
(Nuclei N307, Wi-Fi 6 + BLE 5.3).  It carries an on-board GD-Link debug probe
which also provides the USB serial console.

.. figure:: gd32vw553k-start.png
   :align: center
   :width: 500px

   The GD32VW553K-START, carrying the GD32VW553-MINI module.

Features
========

- GD32VW553-MINI module with the GD32VW553KMQ (QFN32, 4096 KB flash,
  320 KB SRAM) and a PCB antenna
- On-board GD-Link probe: SWD/JTAG plus a USB CDC virtual COM port, both
  over the single USB Type-C connector
- Two test pin headers (J1, J2) breaking out the GPIOs
- BOOT0/BOOT1 jumpers, a power jumper, the J5 jumpers that route the console
  UART to the GD-Link virtual COM port, and a reset button (NRST); there is no
  user button
- Three user LEDs (red, green, blue)

Serial Console
==============

The console is UART2 (PA6 TX / PA7 RX), wired to the GD-Link virtual COM port.
It shows up on the host as ``/dev/ttyACM0`` at 115200 8N1.  The J5 jumpers must
be in place for the UART to reach the probe.

LEDs
====

The three LEDs are driven push-pull, active HIGH:

====== ===== ======
LED    Pin   Color
====== ===== ======
LED1   PB0   red
LED2   PA12  green
LED3   PB4   blue
====== ===== ======

The three pins are also broken out on the J1 and J2 headers.  PB4 comes out of
reset as JNTRST with its pull-up enabled, so the blue LED is lit until the pin
is configured as an output.  PB0 is also ADC_IN8: the ADC channel is only
routed there when the LEDs are not in use, and the red LED still loads an
analog signal applied to it.

With ``CONFIG_USERLED`` they belong to the application and are exposed as
``/dev/userleds``.  With ``CONFIG_ARCH_LEDS`` the OS takes them over instead
and uses them to show its state: LED1 comes on once NuttX has started, LED2
joins it when the idle stack exists, and LED3 signals an assertion or a
panic.  The two modes are mutually exclusive.

Button
======

The board only has the reset button. For an application, connect a button, or a
wire, between **PA5** (J1) and GND: pressed is low, with the internal pull-up.
Enable ``CONFIG_ARCH_BUTTONS``, ``CONFIG_ARCH_IRQBUTTONS``, ``CONFIG_INPUT``,
``CONFIG_INPUT_BUTTONS`` and ``CONFIG_INPUT_BUTTONS_LOWER`` to get it as
``/dev/buttons``. ``CONFIG_INPUT_BUTTONS_DEBOUNCE_DELAY=20`` removes the bounces of
the contact.

Pin headers
===========

The user I/O of the module is broken out on two 2x8 test-pin headers, J1 and
J2.  The tables below follow the board silkscreen (AN154 Figure 1-1) top to
bottom: the first two columns are the left row of the header, the last two the
right row.  Several positions are wired to nothing (``NC``); the alternate
functions listed are the ones this port uses or reserves, and every other line
is a plain GPIO.  The silkscreen abbreviates the port letter (``A0`` is PA0,
``B15`` is PB15, ``C15`` is PC15).

.. table:: J1 -- user GPIO, +5V and GND

   ======== =================== ======== ===================
   Signal   Function            Signal   Function
   ======== =================== ======== ===================
   PA0      GPIO                PA1      GPIO
   PA2      GPIO                PA3      GPIO
   PA4      GPIO                PA5      GPIO
   PA6      UART2_TX (console)  PA7      UART2_RX (console)
   PB0      LED1 / ADC_IN8      NC       --
   NC       --                  NC       --
   NC       --                  PB15     I2C0_SCL (SPI on)
   GND      ground              +5V      power in/out
   ======== =================== ======== ===================

.. table:: J2 -- user GPIO (shared with JTAG), +3V3 and GND

   ======== =================== ======== ===================
   Signal   Function            Signal   Function
   ======== =================== ======== ===================
   PC15     GPIO                PC14     GPIO
   NC       --                  PA15     JTDI
   PA14     JTCK                PA13     JTMS
   PB4      JNTRST / LED3       PB3      JTDO
   PA12     LED2                NC       --
   NC       --                  NC       --
   PA8      I2C0_SDA (SPI on)   GND      ground
   +3V3     3.3V power test     GND      ground
   ======== =================== ======== ===================

.. note::
   PA13/PA14/PA15/PB3 on J2 are the chip's JTAG pins (JTMS, JTCK, JTDI, JTDO),
   wired to the on-board GD-Link through the J4 shorting caps.  Keep the J4
   caps closed to flash and debug through the GD-Link.  To use an external
   probe such as a SEGGER J-Link, or to use those pins as plain GPIO, remove
   the caps first, or the GD-Link and the other user will fight over the
   lines.  PB4 (JNTRST) drives LED3.

Flashing
========

The board is programmed with OpenOCD through the on-board GD-Link probe, with
the J4 caps closed.  The GigaDevice OpenOCD fork (shipped with the vendor SDK)
is required::

  $ openocd -f openocd_gdlink.cfg \
            -c "program nuttx.bin 0x08000000 verify reset exit"

To use an external programmer instead, a SEGGER J-Link works: remove the J4
caps and wire it to J2 (VTref to +3V3, TMS to PA13, TCK to PA14, TDI to PA15,
TDO to PB3, and GND).  With a command file holding
``loadbin nuttx.bin, 0x08000000``, ``r`` and ``g``::

  $ JLinkExe -nogui 1 -device GD32VW553KMQ7 -if JTAG -JTAGConf -1,-1 \
             -speed 4000 -autoconnect 1 -CommandFile flash.jlink

NuttX is linked at 0x08000000, bypassing the vendor MBL bootloader.

.. note::
   The chip mask ROM uses the first 0x200 bytes of SRAM.  The linker script
   starts the application at 0x20000200 for that reason; do not move it.

Flash layout
============

The full map is in the :doc:`chip documentation <../../index>`.  What matters
when flashing this board:

======================== ============== ====================================
Range                    Size           Purpose
======================== ============== ====================================
0x08000000 -- 0x083db000 3948 KiB       Available to the firmware.  This is
                                        what the linker script gives out;
                                        overflowing it is a link error
0x083db000 -- 0x083fb000 128 KiB        progmem / LittleFS
0x083fb000 -- 0x08400000 20 KiB         NVDS (BLE bonding data)
======================== ============== ====================================

For reference, the configurations use a small part of that budget: ``nsh``
135 KiB (3%), ``periph`` 154 KiB (4%), ``littlefs`` 195 KiB (5%), ``wapi``
610 KiB (15%) and ``sta_softap`` 613 KiB (16%).  The ``ble`` config (BLE on top
of ``wapi``) brings the image to about 971 KiB (25%).

.. note::
   The last 20 KiB of the flash hold the NVDS of the vendor stack, where the
   BLE stack keeps its bonding data.  The progmem region ends where the NVDS
   begins.  Erasing the NVDS only loses the BLE bonds: the RF calibration and
   the MAC address come from the chip EFUSE.

The region handed to progmem is set with
``CONFIG_GD32VW55X_PROGMEM_START_ADDR`` and ``CONFIG_GD32VW55X_PROGMEM_SIZE``;
nothing outside it is ever erased or written.

Configurations
==============

Each configuration is built with::

  $ ./tools/configure.sh gd32vw553k-start:<config>
  $ make

nsh
---

Basic NuttShell configuration over the UART2 console.  No radio.

wapi
----

NSH plus the Wi-Fi station support.  The interface is registered as ``wlan0``
with the MAC address read from the chip eFuse, and is driven with the standard
network tools::

  nsh> wapi scan wlan0
  nsh> wapi psk wlan0 <passphrase> 3
  nsh> wapi essid wlan0 <ssid> 1
  nsh> ifup wlan0
  nsh> renew wlan0
  nsh> ifconfig
  nsh> ping 8.8.8.8

.. note::
   Use ``ifup wlan0``, not ``ifconfig wlan0 up``: ``ifconfig`` interprets its
   second argument as an IP address.

.. note::
   The station is WPA2-only. A WPA3-transition network (WPA2/WPA3 mixed
   mode) associates through WPA2-PSK; a WPA3(SAE)-only network is refused
   up front with ``ENOTSUP`` and a console message naming the unsupported
   AKM, instead of letting the prebuilt supplicant attempt the SAE
   handshake (which faults).

The RTC and the SNTP client are enabled, so the clock can be set from the
network::

  nsh> ntpcstart
  nsh> date

httpserver
----------

``wapi`` plus the :doc:`/applications/examples/httpserver/index` example, a web page
with the tasks, the red LED, the button and the network of the board. Connect to
the network as in ``wapi``, and start the server::

  nsh> httpserver &
  HTTP server on port 80

Then open the address that ``ifconfig`` shows in a browser. The button is an
external one, see `Button`_. The board works without it: the page shows it as
released.

The same data is available to ``curl`` on a PC. Here, the board has the address
192.168.15.231::

  $ curl http://192.168.15.231/api/status
  {"board":"gd32vw553k-start","tasks":true,"io":true,"network":true,"scan":true}
  $ curl -X PUT "http://192.168.15.231/api/io?led=1"
  {"led":true,"button":{"pressed":false,"presses":0}}
  $ curl -X PUT "http://192.168.15.231/api/io?led=0"
  {"led":false,"button":{"pressed":false,"presses":0}}
  $ curl -X PUT "http://192.168.15.231/api/io?led=7"
  HTTP error 400

The memory with the server running, after more than 200 requests::

  nsh> free
        total       used       free    maxused    maxfree  nused  nfree name
       226656      43664     182992      51584     159008     96      3 Umem

The files and the shell of the page are disabled, because anyone in the network
could use them. The page of the example shows how to enable them.

periph
------

NSH plus every peripheral driver (DMA, GPIO/EXTI, SPI, I2C, ADC, PWM, input
capture, both watchdogs, progmem, TRNG and CRC), registered as ``/dev/i2c0``,
``/dev/spi0``, ``/dev/adc0``, ``/dev/pwm0``, ``/dev/capture0``,
``/dev/watchdog0`` and ``/dev/watchdog1``.  No radio.

sht3x
-----

NSH plus I2C0, the i2ctool and the Sensirion SHT3x temperature/humidity
driver -- a small example to validate the I2C master port against a real
device. Because SPI is *off* here, I2C0 is routed to the J1 header on
**PA2 (SCL)** and **PA3 (SDA)** (adjacent pins on the second row of J1, both
AF4); with SPI on (the ``periph`` case) it falls back to PB15 (SCL, J1) and
PA8 (SDA, J2). I2C1, when enabled, uses the same PB15/PA8 pair (AF6), so it
cannot be combined with that fallback. See the pin-header tables above.

Wire the sensor to J1: SCL -> PA2, SDA -> PA3, VCC -> +3V3 (J2) or the module
3.3 V, GND -> GND. A breakout with its own pull-ups is assumed; the pins are
configured with the internal pull-ups as a fallback.

The bus is registered as ``/dev/i2c0`` and the sensor as ``/dev/temp0``
(``gd32_bringup()`` registers it at address 0x44). Confirm the address with
the i2ctool using a zero-byte write probe (``-z``); the SHT3x NACKs the
default one-byte read probe when it has no measurement pending, so plain
``i2c dev`` would not show it::

  nsh> i2c dev -z 0x03 0x77
       0  1  2  3  4  5  6  7  8  9  a  b  c  d  e  f
  00:          -- -- -- -- -- -- -- -- -- -- -- --
  10: -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- --
  20: -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- --
  30: -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- --
  40: -- -- -- -- 44 -- -- -- -- -- -- -- -- -- -- --
  50: -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- --
  60: -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- --
  70: -- -- -- -- -- -- -- --

The ``44`` above is the SHT3x acknowledging. Then read it through the
driver::

  nsh> sht3x
  Converting...
  Temperature = 26.530098
  Humidity    = 47.998001

.. note::
   If the sensor sits at 0x45, change the address passed to
   ``sht3x_register()`` in ``gd32_bringup.c`` (the i2ctool still finds it at
   its real address regardless).

pwm
---

NSH plus the PWM driver on TIMER1, registered as ``/dev/pwm0`` and driven by
the ``pwm`` example. Channel 0 (TIMER1_CH0) is routed to **PA0** on the J1
header (AF1), so the waveform can be probed there.

Run the example -- it drives a 5 s pulse train at the configured frequency and
duty (100 Hz, 50 % by default)::

  nsh> pwm
  pwm_main: starting output with frequency: 100 channel: 1 duty: 00007fff
  pwm_main: stopping output

``pwm -f <hz> -d <pct> -t <seconds>`` overrides the frequency, duty and
duration for a single run. Put an LED (with a series resistor) or a scope on
PA0 to see it.

sdcard
------

NSH plus an SD card on SPI0 with a FAT filesystem. The card is registered as
``/dev/mmcsd0`` and ``gd32_bringup()`` mounts it on ``/mnt/sd``.

Wire the card (or a microSD-over-SPI breakout) to the J1 header:

======== ==========
Signal   Pin
======== ==========
SCK      PA2
MISO     PA1
MOSI     PA0
CS       PA4
======== ==========

.. note::
   Power the breakout from **5 V**, not 3.3 V. These breakouts carry their
   own 3.3 V regulator, and the SD card draws current bursts while it powers
   up; feeding 3.3 V directly leaves the card stuck in the ACMD41 init loop
   (it answers CMD0/CMD8 but never leaves the idle state). A decoupling
   capacitor close to the card and short leads help too.

The SPI runs its initialisation at ~625 kHz (PCLK2 / 256), slightly above the
400 kHz of the SD spec, which the vast majority of cards tolerate.

The block device shows up as ``/dev/mmcsd0`` and the bringup already mounts it
on ``/mnt/sd``, so no manual ``mount`` is needed::

  nsh> ls /dev/
  /dev:
   console
   mmcsd0
   null
   ttyS0
   zero
  nsh> mount
    /mnt/sd type vfat
  nsh> echo "GD32 on NuttX" > /mnt/sd/hello.txt
  nsh> cat /mnt/sd/hello.txt
  GD32 on NuttX
  nsh> ls -l /mnt/sd

adc
---

NSH plus the ADC driver, registered as ``/dev/adc0`` and read by the ``adc``
example. Channel 8 (ADC_IN8) is routed to **PB0** on the J1 header, so an
analog voltage applied there is sampled.  PB0 also drives the red LED, which
loads the input; with ``CONFIG_USERLED`` or ``CONFIG_ARCH_LEDS`` the pin stays
an LED output and the ADC is registered without an analog pin.

The ADC converts on demand rather than continuously, so the example is built
with ``CONFIG_EXAMPLES_ADC_SWTRIG``: it issues a software trigger and then
reads a group of samples. It is bounded to 20 groups
(``CONFIG_EXAMPLES_ADC_NSAMPLES``) so it returns to the prompt::

  nsh> adc
  adc_main: g_adcstate.count: 20
  adc_main: Hardware initialized. Opening the ADC device: /dev/adc0
  Sample:
  1: channel: 8 value: 2108
  Sample:
  1: channel: 8 value: 2115
  Sample:
  1: channel: 8 value: 2112
  ...

The reported ``value`` is the 12-bit conversion (0..4095) spanning 0..3.3 V; a
1.65 V input (half of the reference) reads about 2048, and tying PB0 to GND or
3.3 V drives it to the rails.

littlefs
--------

NSH with the last 128 KiB of usable flash (below the NVDS) exposed as an
MTD device, ``/dev/gd32flash``, and mounted as LittleFS on ``/data``.

.. note::
   The erase page is 4 KiB, so the LittleFS size factors must be left at 1
   (``CONFIG_FS_LITTLEFS_PROGRAM_SIZE_FACTOR`` and friends).  With the default
   factor of 4 the program size becomes 16 KiB on a 4 KiB block: littlefs then
   writes past the page it erased, and the filesystem corrupts in confusing
   ways (``ENAMETOOLONG`` on a short name, ``ENOSPC`` on an empty volume).

Build and flash it::

  $ ./tools/configure.sh gd32vw553k-start:littlefs
  $ make
  $ openocd -f openocd_gdlink.cfg \
            -c "program nuttx.bin 0x08000000 verify reset exit"

The partition is formatted on the first boot (the board mounts it from
``gd32_bringup()``), so it is ready to use as soon as NSH comes up::

  nsh> mount
    /data type littlefs
    /proc type procfs

  nsh> df -h
    Filesystem      Size      Used  Available Mounted on
    littlefs        128K        8K       120K /data
    procfs            0B        0B         0B /proc

Write and read a file back::

  nsh> echo "NuttX on GD32VW553" > /data/hello.txt
  nsh> cat /data/hello.txt
  NuttX on GD32VW553

  nsh> ls -l /data
  /data:
   drwxrwxrwx           0 .
   dr--r--r--           0 ..
   -rw-rw-rw-          19 hello.txt

The contents survive a reset, since they are in flash::

  nsh> reboot
  NuttShell (NSH) NuttX-13.0.0

  nsh> mount
    /data type littlefs
    /proc type procfs

  nsh> cat /data/hello.txt
  NuttX on GD32VW553

.. note::
   The NSH command is ``reboot`` (there is no ``reset`` command).  It needs
   ``CONFIG_BOARDCTL_RESET``, which every configuration of this board enables;
   the board resets the core through the Nuclei SysTimer software reset
   request, the same way the vendor SDK does.

To start from a clean volume, erase the region with the debug probe and let
the next boot format it again::

  $ openocd -f openocd_gdlink.cfg \
            -c "init; halt; flash erase_address 0x083db000 0x20000; reset; exit"

.. note::
   Erase only the progmem region.  The NVDS lives immediately above it, at
   0x083fb000, and holds the BLE bonding data.

pm
--

NSH with the power management (``CONFIG_PM``, activity governor) and the
RTC.  After a few seconds without activity the governor selects
``PM_STANDBY``, which is the deep-sleep mode of the GD32VW55x: the core and
bus clocks stop, the SRAM and the registers keep their contents.  The RTC
wake-up timer ends the deep-sleep at the next system timer event, at most
``CONFIG_GD32VW55X_PM_WAKEUP_MS`` (1 s) later, and so does any EXTI
interrupt.  On the way out the PLL is set up again and the system timer is
advanced by the time spent asleep, measured on the RTC calendar.  The
system time then follows the IRC32K while the board sleeps (within about
0.1 percent here, the board has no 32.768 kHz crystal), and the timers keep
their time.  A character received while the board sleeps is lost: press
Enter until NSH answers, then the console activity keeps the board awake.
The radios are not supported in deep-sleep.

::

    nsh> cat /proc/pm/state0
    DOMAIN0                   WAKE           SLEEP          TOTAL
    normal                   18s  10%        9s   5%       27s  15%
    idle                      9s   5%        0s   0%        9s   5%
    standby                 134s  78%        0s   0%      134s  78%
    sleep                     0s   0%        0s   0%        0s   0%

.. note::
   The debug module does not answer while the core is in deep-sleep, so
   OpenOCD fails to examine a sleeping board.  Keep the board awake by
   pressing Enter on the console (or by sending characters in a loop) while
   it is programmed, or press RESET right before.

sta_softap
----------

NSH plus the Wi-Fi softAP: the board becomes an access point and a DHCP server.
The single-VIF firmware does station *or* AP at a time (not both at once), so
this is a softAP, not the simultaneous STA+AP of some other parts.

Bring it up with the standard tools::

  nsh> wapi mode  wlan0 3            # 3 = master (softAP)
  nsh> wapi psk   wlan0 12345678 3   # WPA2-PSK
  nsh> wapi essid wlan0 nuttxwifi 1  # start the AP
  nsh> dhcpd_start wlan0             # DHCP server, in the background

A client then sees ``nuttxwifi``, associates with WPA2, and gets an address
from the 10.0.0.0/24 pool (the AP is 10.0.0.1).

.. note::
   Use WPA2, not WPA3.  The SAE (WPA3) handshake on the AP side is deep on the
   stack; with the default task stacks it overflows inside the elliptic-curve
   crypto and faults.  This configuration raises ``CONFIG_INIT_STACKSIZE`` to
   8192 and ``CONFIG_DEFAULT_TASK_STACKSIZE`` to 4096 for the same reason -- the
   radio tasks need the headroom.

.. note::
   ``dhcpd_start`` spawns the server as a background task and returns.  The
   plain ``dhcpd`` command, confusingly, runs the server *blocking* in the
   foreground.

ble
---

``wapi`` plus BLE (``CONFIG_GD32VW55X_BLE``) and the demo GATT service
(``CONFIG_GD32VW55X_BLE_GATT_DEMO``).  The board advertises a connectable set
named ``NuttX`` and registers a minimal "transparent UART" service (16-bit
UUIDs ``0xffe0`` / RX ``0xffe1`` / TX ``0xffe2``). Advertising restarts on
every disconnection, so the device stays discoverable across connections. A
central connects, discovers the service, and a write to the RX characteristic
is logged on the board console::

  nsh> BLE RX (11): Hello world

.. note::
   The central -> board write is exercised with a write command
   (write-without-response), which is reliable.  The prebuilt vendor
   controller does not complete a write-request (write-with-response) or the
   CCCD subscribe issued by a Linux BlueZ host, so the TX **notification** echo
   (board -> central) is best exercised from a phone app such as nRF Connect.
   This is why BLE keeps ``CONFIG_EXPERIMENTAL``.

ostest
------

``nsh`` plus the NuttX OS test suite (``CONFIG_TESTING_OSTEST``).  Run it from
the shell to exercise the scheduler, synchronisation primitives and the FPU
context switch::

  nsh> ostest
  ...
  ostest_main: Exiting with status 0

The ``rr_test`` (round-robin with a 30000-prime workload) makes the full run
take a couple of minutes on this core; every sub-test reports ``nerrors=0``.

Status
======

All seven configurations were validated on hardware:

- ``nsh``: boots, console, heap and task list are healthy.
- ``littlefs``: the partition is formatted on the first boot, files are written
  and read back, and they survive both a ``reboot`` and a re-flash.
- ``periph``: every driver registers (``/dev/i2c0``, ``/dev/spi0``,
  ``/dev/adc0``, ``/dev/pwm0``, ``/dev/capture0``, ``/dev/watchdog0``,
  ``/dev/watchdog1``, ``/dev/userleds``, ``/dev/random``).  The TRNG returns
  fresh entropy on each read, and the three LEDs (PB0, PA12, PB4) light in
  sequence under the ``leds`` example.
- ``wapi``: full station path over a live AP -- ``wapi scan`` lists the nearby
  networks, WPA2 associates through the four-way handshake, DHCP obtains an
  address, and ``ping`` reaches the internet.
- ``sta_softap``: the board's own AP -- a client sees the SSID, associates with
  WPA2, gets an address from the board's DHCP server, and pings the board.
- ``ble``: advertises ``NuttX``, a central connects, the demo GATT service
  enumerates, and a write to the RX characteristic is received on the board
  console (central -> board).
- ``ostest``: the OS test suite runs to completion (every sub-test reports
  ``nerrors=0`` and it ends with ``ostest_main: Exiting with status 0``).

BLE (``CONFIG_GD32VW55X_BLE``) is marked EXPERIMENTAL and off by default.  The
prebuilt ``libble`` is an all-in-one controller plus RivieraWaves host with no
HCI transport, so the port drives the vendor host directly (it does not
register a NuttX ``bt_driver_s``).  The ``ble`` configuration enables it along
with a demo GATT service; see that section above for what is validated and the
notification caveat.  A reusable test tool for this is kept with the
out-of-tree port notes.

.. note::
   ``CONFIG_ARCH_LEDS`` must stay off on this board.  With the OS driving the
   LEDs, the serial console dies in the Wi-Fi configurations (the console UART
   shares the work queue path); the LEDs belong to the application
   (``CONFIG_USERLED``), and every defconfig here disables ``ARCH_LEDS``
   explicitly.
