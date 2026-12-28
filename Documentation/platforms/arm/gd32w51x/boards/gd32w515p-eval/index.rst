==============
GD32W515P-EVAL
==============

.. tags:: arch:arm, chip:gd32w51x, vendor:gigadevice

The GigaDevice GD32W515P-EVAL (V1.1) is the evaluation board of the
GD32W515PIQ6 (Cortex-M33, 2 MB flash, 448 KB SRAM, 2.4 GHz Wi-Fi). The MCU,
its 40 MHz crystal and the PCB antenna are on a module plugged into the base
board.

.. figure:: gd32w515p-eval-top.jpg
   :align: center
   :width: 300px

   GD32W515P-EVAL with the LCD module, top side.

.. figure:: gd32w515p-eval-bottom.jpg
   :align: center
   :width: 300px

   GD32W515P-EVAL, bottom side.

Features
========

- GD32W515PIQ6 module: 40 MHz crystal, PCB antenna
- Three LEDs, a Tamper/Wakeup key (K2) and a reset key (K1)
- microSD socket on the SDIO bus (4 bits, no card detect line)
- Two TSI touch keys (TK1, TK2), an I2C EEPROM, an SPI LCD connector, a
  USBFS connector, an IR LED and receiver
- On-board GD-Link (CMSIS-DAP) on the mini-USB connector CN2
- CH340E USB-serial bridge on the mini-USB connector CN5

Pin mapping
===========

The pins below follow the board schematic (GD32W515P-EVAL V1.1) and the
GigaDevice demo suite of the board.

============== ==================================== ==========================
Function       Pins                                 Notes
============== ==================================== ==========================
Console        PB10 (TX), PB11 (RX), AF7            USART2, to the CH340E
LEDs           PB6, PA15, PA6                       LED1..LED3, active high
Key K2         PA2                                  Pulled up, low if pressed
I2C1           PB15 (SCL), PA8 (SDA), AF6           AT24C02C EEPROM at 0x50
Touch keys     PB0 (sampling), PB1 (TK1), PB2 (TK2)  TSI group 1, AF4
Analog input   PA0 (ADC channel 0)                  VR1 potentiometer, 1 kOhm
PWM            PA6 (TIMER0_CH1), AF8                LED3, ``/dev/pwm0``
LCD (SPI1)     PB13 (SCK), PB14 (MISO), PB9 (MOSI)  AF5, JP13..JP15 on 2-3
LCD control    PB12 (CS), PC7 (D/C), PC6 (RESET)    ILI9341, 240x320
USBFS          PB12 (DP), PB13 (DM), AF10           CN1, JP13..JP15 on 1-2
SDIO           PA9 (CMD), PA11 (CK), AF2            10 kOhm pull-ups on board
SDIO           PA10 (D0, AF2), PA12 (D1, AF12)
SDIO           PB3 (D2, AF12), PB4 (D3, AF12)
============== ==================================== ==========================

K1 is the reset key: button 0 of ``/dev/buttons`` is K2, and the touch keys
TK1 and TK2 are buttons 1 and 2.

TrustZone and flashing
======================

The board ships with the TrustZone option bit (TZEN) clear: the core runs in
non-secure state and the security registers read as zero. The GD32W51x port
detects TZEN at boot (see the chip documentation), so no option byte has to
be changed on this board.

Program the image with the OpenOCD fork of GigaDevice and the on-board
GD-Link (``28e9:058f``), at the flash base address::

  openocd -c "adapter driver cmsis-dap; cmsis_dap_vid_pid 0x28e9 0x058f" \
    -f target/openocd_gdlink_gd32w51x.cfg \
    -c "program nuttx.bin 0x08000000 verify reset exit"

Serial console
==============

The console is USART2 at 115200 8N1, on the CN5 mini-USB connector
(CH340E). The CN2 connector only carries the GD-Link and the power.

Configurations
==============

Each configuration is selected with::

  $ ./tools/configure.sh gd32w515p-eval:<subdir>

nsh
---

Basic NuttShell configuration on the serial console.

crypto
------

The CAU and the HAU behind ``/dev/crypto``, with the tests of
``apps/testing/drivers/crypto``: ``aescbc``, ``aesctr``, ``hash``, ``hmac``
and ``clone``. ``hmac`` reports a failure for SHA-384, SHA-512 and
RIPEMD-160, and ``clone`` for AES-CMAC: these are not in the hardware driver.

periph
------

The LEDs as ``/dev/userleds`` (``leds`` example), the keys as
``/dev/buttons`` (``buttons`` example), the ADC as ``/dev/adc0`` (``adc``
example, software trigger), the RTC (``date``), the TRNG as
``/dev/random``, the efuse as ``/dev/efuse`` (read only), the PWM of TIMER0
as ``/dev/pwm0`` (``pwm`` example), I2C1 as ``/dev/i2c1`` (``i2ctool``) and
the AT24C02C EEPROM (256 bytes, 8-byte pages) as ``/dev/eeprom``::

    nsh> i2c dev -b 1 0x03 0x77
    ...
    50: 50 -- -- -- -- -- -- -- -- -- -- -- -- -- -- --
    nsh> echo GD32W515P-EVAL AT24C02C 0123456789 > /dev/eeprom
    nsh> hexdump /dev/eeprom
    /dev/eeprom at 00000000:
    0000: 47 44 33 32 57 35 31 35 50 2d 45 56 41 4c 20 41 GD32W515P-EVAL A
    0010: 54 32 34 43 30 32 43 20 30 31 32 33 34 35 36 37 T24C02C 01234567
    0020: 38 39 0a ff ff ff ff ff ff ff ff ff ff ff ff ff 89..............

``/dev/adc0`` converts the VR1 potentiometer (channel 0, PA0), the
temperature sensor (channel 9) and the internal reference voltage (channel
10). The VREFINT calibration value of the factory (``EFUSE`` at
0x40022908, high half-word, measured at VDDA = 3.3 V) gives the actual
VDDA: ``VDDA = 3.3 * VREFINT_CAL / channel10``. The temperature is
``(1.42 - Vsense) / 0.0043 + 25`` degrees Celsius (typical values of the
datasheet)::

    nsh> adc -n 2
    ...
    Sample:
    1: channel: 0 value: 1594
    2: channel: 9 value: 1728
    3: channel: 10 value: 1514

The DMA moves the results (``CONFIG_GD32W51X_ADC_DMA``), so each read returns
the three channels of a trigger.

The RTC runs from the IRC32K, as in the GigaDevice example of the board.
It keeps the time across a reset or a ``reboot``, but not across a power
cycle: VBAT is not backed by a battery on this board. The IRC32K is an RC
oscillator: the RTC of the board ran 0.5 % slow (605 s in 608 s, about 7
minutes a day), so resynchronize it (over the network, for instance) when
the time matters. ``date`` reads the
system time, which the RTC sets at boot::

    nsh> date -s "Nov 26 21:27:08 2026"
    nsh> reboot
    nsh> date
    Thu, Nov 26 21:30:17 2026

``/dev/random`` reads the TRNG at about 8.5 MB/s. 16 KB of it have an
entropy of 7.988 bits per byte, a chi-square of 274 (255 degrees of
freedom) and no repeated 32-bit word::

    nsh> dd if=/dev/random of=/dev/null bs=1024 count=256
    262144 bytes (256 blocks) copied, 30000 usec, 8533 KB/s

``/dev/buttons`` holds K2 (button 0, EXTI interrupt on both edges) and the
touch keys TK1 and TK2 (buttons 1 and 2). The touch keys are TSI electrodes
of group 1 (PB1, PB2) with the sampling capacitor on PB0: the board samples
them every 50 ms on the work queue while a handler is attached. Untouched,
TK1 counts about 1740 transfer cycles and TK2 about 4850; a finger brings
both to about 30 %. A key is touched below 70 % of the reference measured
at boot (do not touch the keys then) and released above 85 %::

    nsh> buttons
    button_daemon: Supported BUTTONs 0x07
    Sample = 2
    Sample = 6
    Sample = 4
    Sample = 0

``/dev/pwm0`` is TIMER0, an advanced timer, with its channel 1 on LED3
(PA6): it is channel 2 of the ``pwm`` example. The GigaDevice breath LED
example drives TIMER0_CH0 on PA8 and needs a wire to LED1, but PA8 is the
SDA of the EEPROM on this board. Once ``/dev/pwm0`` has been used, LED3
stays connected to the timer until the next reset::

    nsh> pwm -f 1000 -d 10 -t 5
    pwm_main: starting output with frequency: 1000 channel: 2 duty: 00001999
    pwm_main: stopping output

littlefs
--------

A LittleFS volume on the end of the internal flash (``/dev/gd32flash``),
mounted on ``/data``, formatted on the first boot and kept across a reboot.

fb
--

The 2.2" ILI9341 LCD module (240x320, RGB565) on SPI1 as ``/dev/fb0``
(``fb`` example), through the ILI9341 driver and ``CONFIG_LCD_FRAMEBUFFER``
(a 150 KB frame buffer in SRAM). Fit JP13, JP14 and JP15 in position 2-3
(LCD): in position 1-2 the pins go to the USB connector. The board writes
the panel tuning of the GigaDevice example (power, VCOM, gamma) after the
initialization of the driver. The SPI clock is 11.25 MHz (APB1 / 4 at
180 MHz), as in the example. The backlight of the module (pin 8 of JP20) is
wired to 3.3 V: it is on whenever the module is fitted, and software cannot
turn it off or dim it.

::

    nsh> fb
    VideoInfo:
          fmt: 11
         xres: 240
         yres: 320
      nplanes: 1
    ...
    Test finished

cdcacm
------

A CDC/ACM serial port on the USBFS (CN1 connector), as ``/dev/ttyACM0``,
next to the console on the USART2. Fit JP13, JP14 and JP15 in position
1-2 (USB): in position 2-3 the pins go to the LCD connector. Keep JP21 in
position 2-3 (USART): in position 1-2 PB11, the RX of the console, goes to
the USB ID line.

The USBFS clock is 48 MHz from the PLL: this configuration runs the
system at 168 MHz (``CONFIG_GD32W51X_SYSCLK_168MHZ``), as the GigaDevice
USB examples do. VBUS is not sensed. The host sees a "NuttX CDC ACM
Serial" device (0525:a4a7)::

    nsh> echo hello from NuttX over USB > /dev/ttyACM0
    nsh> cat /dev/ttyACM0 > /dev/ttyACM0 &

The board sends about 760 KB/s to the host (``dd`` from ``/dev/zero``), and
echoes data back at about 490 KB/s in each direction.

cdcncm
------

Ethernet over USB with the CDC-NCM class on the USBFS (CN1 connector), as
``eth0`` (jumpers and clock as in ``cdcacm``), tested with a Linux host.
CDC-NCM is a USB-IF class: hosts support it without a vendor driver. The
device uses 0525:a4a1, the ID of the Linux NCM gadget: with 0525:a4a2, the
Linux ``cdc_subset`` driver claims the data interface before ``cdc_ncm``.

The DHCP client asks for an address at boot; if the host configures the
interface later, ``renew eth0`` asks again. To give the board access to
the Internet, share the connection of the host on the new
interface, named after the MAC address that the board reports to the host
(02:00:00:11:22:33). With NetworkManager::

    $ nmcli con add type ethernet ifname enx020000112233 con-name nuttx-ncm \
          ipv4.method shared ipv6.method disabled

Then::

    nsh> ifconfig eth0
    eth0    Link encap:Ethernet HWaddr 00:e0:de:ad:be:ef at RUNNING mtu 1500
            inet addr:10.42.0.68 DRaddr:10.42.0.1 Mask:255.255.255.0
    nsh> ping -c 4 8.8.8.8
    nsh> mount -t tmpfs /tmp
    nsh> wget -o /tmp/index.html http://example.com/

TCP (``iperf``) runs at about 4.7 Mbit/s from the board to the host and
4.0 Mbit/s from the host to the board.

rndis
-----

The ``cdcncm`` configuration with the RNDIS class instead, for hosts that
only support RNDIS. Prefer ``cdcncm``, a USB-IF class; RNDIS is a
Microsoft protocol. The host side of the link has the same MAC address as
with ``cdcncm`` (02:00:00:11:22:33), so the NetworkManager profile above
serves both configurations.

TCP (``iperf``) runs at about 5.7 Mbit/s from the board to the host and
4.6 Mbit/s from the host to the board: the RNDIS driver keeps four write
requests in flight.

usbmsc-sdcard
-------------

The microSD card exported to the host as a USB mass storage device on
CN1 (jumpers as in ``cdcacm``), with the ``msconn`` and ``msdis``
commands. The card is not mounted by NuttX in this configuration: while
it is exported, the host owns its file system. ``CONFIG_USBMSC_WRMULTIPLE``
with ``CONFIG_USBMSC_NWRREQS=8`` writes 8 sectors at a time (4 KB): host
writes go from 250 KB/s to about 640 KB/s, reads run at about 870 KB/s.

::

    nsh> msconn
    mcsonn_main: Creating block drivers
    mcsonn_main: Configuring with NLUNS=1
    mcsonn_main: Bind LUN=0 to /dev/mmcsd0
    mcsonn_main: Connected

The host sees a "NuttX Mass Storage" disk. Unmount it on the host before
``msdis``; the card can then be mounted on NuttX again::

    nsh> msdis
    nsh> mount -t vfat /dev/mmcsd0 /mnt/sd

usbhost
-------

The USBFS in host mode with the mass storage class: a USB flash drive on
CN1 becomes ``/dev/sda``. The board switches the 5 V VBUS of CN1 with PC4
(low to supply it). CN1 is a mini-AB receptacle: connect the drive through
a mini-A OTG cable, and never connect a host (a PC) to CN1 with this
configuration. Not tested on the hardware yet.

sdcard
------

The microSD card as ``/dev/mmcsd0`` (SDIO, 4-bit bus, DMA1 channel 3),
mounted on ``/mnt/sd`` at boot if it holds a FAT file system. There is no
card detect line: the card is probed at boot only, so reboot after
inserting it.

::

    nsh> mount
      /mnt/sd type vfat
      /proc type procfs
    nsh> df -h
      Filesystem      Size      Used  Available Mounted on
      vfat             29G       96K        29G /mnt/sd
      procfs            0B        0B         0B /proc
    nsh> dd if=/mnt/sd/test.bin of=/dev/null bs=32768
    2097152 bytes (64 blocks) copied, 209000 usec, 9799 KB/s

The card runs at 22.5 MHz (21 MHz in the 168 MHz configurations): reads
of 32 KB blocks reach about 9.8 MB/s, and
writes 2.5 to 7 MB/s depending on the card. ``CONFIG_USEC_PER_TICK=1000``
matters for small writes: the MMC/SD driver sleeps one tick while it polls
the card after each write.

wapi
----

Wi-Fi station on ``wlan0`` (``CONFIG_GD32W51X_WIFI``, experimental), with
the ``wapi`` tool, DHCP client, ``ping`` and ``iperf``. The build fetches the
GigaDevice Wi-Fi SDK (prebuilt radio libraries) by itself, see the chip
documentation. Open, WPA2-PSK and WPA3-SAE networks are supported::

    nsh> ifup wlan0
    nsh> wapi scan wlan0
    nsh> wapi psk wlan0 <passphrase> 3
    nsh> wapi essid wlan0 <ssid> 1
    nsh> renew wlan0
    nsh> ping -c 3 <host>

The TCP write buffers and 256 I/O buffers give about 7 Mbit/s of TCP
transmit and 5.6 Mbit/s of receive with ``iperf``; UDP reaches 34 Mbit/s.

sta_softap
----------

The ``wapi`` configuration plus a DHCP server: ``wlan0`` switches between
station and access point (WPA2-PSK) modes::

    nsh> wapi mode wlan0 3
    nsh> wapi psk wlan0 <passphrase> 3
    nsh> wapi essid wlan0 nuttxwifi 1
    nsh> dhcpd_start wlan0

``dhcpd_start`` gives ``wlan0`` the address 10.0.0.1 and leases the
addresses from 10.0.0.2 on. ``wapi mode wlan0 2`` returns to station mode.

curl
----

The ``wapi`` configuration plus the ``curl`` HTTP client command
(``system/curl`` on top of ``netutils/webclient``), the SD card (mounted on
``/mnt/sd`` at boot, as in ``sdcard``), a RAM disk for small files
(``tmpfs``) and a larger console line (``CONFIG_LINE_MAX=256``) for long URLs
and JSON bodies.

``curl`` implements a subset of the options of the real one: ``-X``
(method), ``-H`` (header), ``-d`` (request body, also ``-d @file``),
``-F name=@file`` (multipart/form-data upload), ``-o`` (save the response
to a file) and ``-v`` (verbose). It is HTTP only (no HTTPS). Join the
network as in ``wapi``, then download to the SD card (``httpbin.org`` is a
public HTTP test service)::

    nsh> curl -o /mnt/sd/dl.json http://httpbin.org/json
    curl: HTTP 200
    nsh> curl -o /mnt/sd/img.png http://httpbin.org/image/png
    curl: HTTP 200
    nsh> ls -l /mnt/sd/img.png
     -rwxrwxrwx        8090 /mnt/sd/img.png

Send a JSON body (``-d`` selects POST) or upload a file; ``httpbin.org``
echoes back what it received::

    nsh> curl -H Content-Type:application/json -d '{"temp":25.3,"hum":60}' http://httpbin.org/post
      ...
      "json": {
        "hum": 60,
        "temp": 25.3
      },
    curl: HTTP 200
    nsh> mount -t tmpfs /tmp
    nsh> echo hello > /tmp/up.txt
    nsh> curl -F file=@/tmp/up.txt http://httpbin.org/post
      ...
      "files": {
        "file": "hello\n"
      },
    curl: HTTP 200
