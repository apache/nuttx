========================================
Wi-Fi Co-processor (esp-hosted Protocol)
========================================

This driver gives Wi-Fi, and optionally Bluetooth LE, to a board whose MCU
has no radio. A second chip, the *co-processor*, runs the Wi-Fi stack, the WPA
supplicant and the Bluetooth controller. The MCU that runs NuttX, the *host*,
exchanges Ethernet frames, commands and HCI packets with it through SPI, UART or
SDIO.

.. figure:: esp_hosted_architecture.png
   :align: center
   :width: 600px

   The driver between the NuttX stacks and the co-processor. The same driver
   works with the ESP32 chips and with the GD32VW553.

For the network stack it is like any other Wi-Fi interface: the driver
registers a ``wlanN`` network device that is configured with the standard
wireless IOCTLs, for example with the
:doc:`wapi </applications/wireless/wapi/index>` tool.

The driver is located in ``drivers/wireless/esp_hosted``. It is a NuttX
implementation of the host side of the protocol used by Espressif's
`esp-hosted-mcu <https://github.com/espressif/esp-hosted-mcu>`_, and it does
not contain the host code of that project.

Compatibility
=============

By default the driver talks to firmware compatible with **esp-hosted-mcu 3.1.0**, using
the **RPC V2** commands (``rpc_v2.proto``). Firmware built for the older RPC V1
commands, which use different numbers, requires separate support.

For an ESP32-C6 on SDIO, the experimental option
``CONFIG_WL_ESP_HOSTED_C6_AUTO`` recognizes a tagged 3.x boot or checks the
version of a known untagged C6 before using the 1.4.1 station commands.
Other profiles are rejected. This option excludes Bluetooth and OTA.
With 1.4.1, use WPA2-PSK. A driver-initiated reset triggers an experimental
attempt to verify the same firmware and rejoin. An unexpected legacy boot
requires a host restart. Only the first eight legacy scan results
are considered, even for a requested SSID.

The default mode was tested with the following co-processors:

.. list-table::
   :header-rows: 1
   :widths: 18 42 20 20

   * - Co-processor
     - Firmware
     - Transport
     - Functions
   * - ESP32-C3
     - Espressif ``esp_hosted`` component 3.1.0. Unmodified with SPI. With
       UART it needed a fix, see :ref:`esp_hosted_reset`.
     - SPI, UART (4 Mbaud)
     - Wi-Fi station, Bluetooth LE
   * - ESP32-C5
     - Espressif ``esp_hosted`` component 3.1.0, unmodified.
     - SPI, SDIO (one data line, see :ref:`esp_hosted_sdio`)
     - Wi-Fi station, Bluetooth LE
   * - ESP32-C6
     - Espressif ``esp_hosted`` component 3.1.0, with a lower drive strength
       of the SDIO pins, see :ref:`esp_hosted_sdio`.
     - SDIO (four data lines, 24 MHz)
     - Wi-Fi station, Bluetooth LE
   * - GD32VW553
     - Independent implementation of the same protocol on top of the
       GigaDevice SDK. It is not part of the SDK or of NuttX.
     - SPI, UART (4 Mbaud)
     - Wi-Fi station, Bluetooth LE

The Espressif component also supports other chips of the ESP32 family. They use
the same protocol, but they were not tested with this driver.

The firmware of these chips is built from the component with its configuration
only.
Use an ESP-IDF version that supports the revision of the chip: the revision 1.2
of the ESP32-C5 needs ESP-IDF 5.5.2 or later.
These options matter:

.. list-table::
   :header-rows: 1
   :widths: 50 50

   * - Option of the firmware
     - Description
   * - ``CONFIG_ESP_HOSTED_CP_FOR_MCU``, ``CONFIG_ESP_HOSTED_CP_RPC_V2``
     - Host is an MCU, RPC V2 commands.
   * - ``CONFIG_EH_TRANSPORT_CP_SPI``, ``CONFIG_EH_TRANSPORT_CP_SPI_MODE_3``
     - SPI, mode 3. Select both: the default transport of the chips that have
       it is SDIO (the original ESP32 and the ESP32-C6, for example), and the
       default SPI mode of the original ESP32 is 2.
   * - ``CONFIG_EH_TRANSPORT_CP_UART``,
       ``CONFIG_EH_TRANSPORT_CP_UART_BAUDRATE``
     - UART, with the same baud rate as the board.
   * - ``CONFIG_EH_TRANSPORT_CP_UART_CHECKSUM``
     - Leave it enabled, as it is by default. The driver finds the frames in
       the received bytes by their checksum.
   * - ``CONFIG_EH_TRANSPORT_CP_SDIO``
     - SDIO. The other options of this transport may keep their defaults.
   * - ``CONFIG_EH_TRANSPORT_CP_SDIO_NSEND_PSAMPLE``
     - Optional, needs ``CONFIG_EH_TRANSPORT_CP_SDIO_DEFAULT_SPEED``. The
       co-processor changes the data in the falling edge of the clock. Better
       if the boards are connected with wires, see :ref:`esp_hosted_sdio`.
   * - ``CONFIG_EH_TRANSPORT_CP_SPI_GPIO_RESET``,
       ``CONFIG_EH_TRANSPORT_CP_UART_GPIO_RESET``
     - Pin of the RESET line, if it is not connected to EN. Prefer EN, see
       :ref:`esp_hosted_reset`.
   * - ``CONFIG_ESP_HOSTED_CP_FEAT_WIFI``
     - Wi-Fi.
   * - ``CONFIG_ESP_HOSTED_CP_FEAT_BT``, ``CONFIG_ESP_HOSTED_CP_BT_ENABLED``,
       ``CONFIG_BT_CONTROLLER_ONLY``
     - Bluetooth LE controller, with the Bluetooth stack in the host.

Without automatic detection the driver logs the boot version and accepts
other versions. The tests above used 3.1.0.

Architecture
============

::

   +--------------------------------+  +-------------------------+
   |  NuttX network stack           |  |  Bluetooth stack        |
   |  wapi / dhcpc                  |  |  (native or ttyHCI)     |
   +--------------------------------+  +-------------------------+
   |  esp_hosted_netdev.c           |  |  esp_hosted_bt.c        |
   |  netdev lower half,            |  |  HCI driver             |
   |  wireless operations           |  |                         |
   +--------------------------------+--+-------------------------+
   |  esp_hosted_rpc.c    commands and events (protocol buffers) |
   +-------------------------------------------------------------+
   |  esp_hosted_core.c   frame dispatch, start and restart      |
   |  esp_hosted_proto.c  frame format                           |
   +--------------------+--------------------+-------------------+
   |  esp_hosted_spi.c  |  esp_hosted_uart.c | esp_hosted_sdio.c |
   +--------------------+--------------------+-------------------+
   |  board lower half (esp_hosted_lower_s)                      |
   +-------------------------------------------------------------+
        SPI + 3 GPIOs, UART + 1 GPIO, or SDIO + 1 GPIO
   +-------------------------------------------------------------+
   |  co-processor: Wi-Fi stack, supplicant, BLE controller      |
   +-------------------------------------------------------------+

- The commands, the Ethernet frames and the HCI packets share the link. The
  commands go first.
- Only one command is sent at a time. The IOCTL that needs it blocks until the
  response comes, for up to 5 seconds.
- If the co-processor restarts by itself, the driver notices it, initializes it
  again and joins the last network. The carrier of the interface goes down
  meanwhile.

External files
==============

The driver is Apache-2.0 licensed. The commands are protocol buffers, encoded
with `nanopb <https://github.com/nanopb/nanopb>`_ (zlib license). The driver
needs ``CONFIG_LIBC_NANOPB``, that downloads the sources at build time to
``libs/libc/nanopb/nanopb``. ``make distclean`` removes them, unless that
directory is a git repository.

``esp_hosted_rpc.pb.c`` and ``esp_hosted_rpc.pb.h`` are generated from
``esp_hosted_rpc.proto`` and are part of the NuttX sources: the nanopb generator
is only needed to change the commands.

Configuration
=============

.. list-table::
   :header-rows: 1
   :widths: 45 55

   * - Option
     - Description
   * - ``CONFIG_WL_ESP_HOSTED``
     - Enable the driver.
   * - ``CONFIG_WL_ESP_HOSTED_SPI``, ``CONFIG_WL_ESP_HOSTED_UART``,
       ``CONFIG_WL_ESP_HOSTED_SDIO``
     - Transport (default SPI).
   * - ``CONFIG_WL_ESP_HOSTED_PRIORITY``
     - Priority of the transport threads (default 120). Keep it higher than
       the one of the network.
   * - ``CONFIG_WL_ESP_HOSTED_STACKSIZE``
     - Stack of the transport threads (default 3072).
   * - ``CONFIG_WL_ESP_HOSTED_NET_PRIORITY``
     - Priority of the thread that gives the received packets to the network
       (default 100).
   * - ``CONFIG_WL_ESP_HOSTED_CONNECT_TIMEOUT``
     - Time the connect request waits for the link (default 15 s).
   * - ``CONFIG_WL_ESP_HOSTED_BT``
     - Register the Bluetooth LE controller of the co-processor.
   * - ``CONFIG_WL_ESP_HOSTED_BT_STACKSIZE``
     - Stack of the Bluetooth receive thread (default 2048).
   * - ``CONFIG_WL_ESP_HOSTED_BT_RXBUFSIZE``
     - Bluetooth receive buffer (default 4096). Advertising reports are dropped
       when it is half full.
   * - ``CONFIG_WL_ESP_HOSTED_OTA``
     - Register ``/dev/esp_hosted_fw``, to update the firmware of the
       co-processor.
   * - ``CONFIG_WL_ESP_HOSTED_RPC_BUFSIZE``
     - Largest command response (default 4096). A scan result takes about 100
       bytes per network.

The driver depends on ``CONFIG_DRIVERS_IEEE80211``, ``CONFIG_NET``,
``CONFIG_NETDEV_WIRELESS_HANDLER``, ``CONFIG_LIBC_NANOPB`` and
``CONFIG_SCHED_LPWORK``. The transports depend on ``CONFIG_SPI``,
``CONFIG_SERIAL_TERMIOS`` (UART) or ``CONFIG_MMCSD_SDIO``. Enable these options
first, or the ones of the driver are not shown. These other options matter:

- ``CONFIG_NET_ETH_PKTSIZE=1514``, for packets of 1500 bytes.
- ``CONFIG_NET_ARP_MAXAGE_UNREACHABLE=0``. With the default value, a lost ARP
  answer makes the destination unreachable for 10 seconds. This was seen after
  a restart of the co-processor.
- SPI: use DMA. Every transaction has 1600 bytes, so a DMA bounce buffer must
  have at least that size (e.g. ``CONFIG_STM32_SPI2_DMA_BUFFER=1600``).
- UART: at high baud rates, use DMA to receive (e.g. ``CONFIG_USART1_RXDMA``).
- SDIO: ``CONFIG_MMCSD_SDIO``, plus the options of the SDIO controller for cards
  with interrupts and, without external resistors, for its pull-ups
  (e.g. ``CONFIG_SDMMC1_SDIO_MODE`` and ``CONFIG_SDMMC1_SDIO_PULLUP``). The
  buffers are static, its DMA has to reach the ``.bss`` section.

Board interface
===============

Signals
-------

============ ========= ======================================================
Signal       Direction Description
============ ========= ======================================================
SCK, MOSI    Output    SPI mode 3, the host is the master. SPI only.
MISO         Input     SPI only.
CS           Output    Active low. Driven by the board ``<spi>select()``
                       function for ``devid``. SPI only.
HANDSHAKE    Input     Active high, rising edge interrupt. The co-processor is
                       ready for one transaction. SPI only.
DATA READY   Input     Active high, rising edge interrupt. The co-processor has
                       a frame to send. SPI only.
TX, RX       Both      8N1 without hardware flow control. UART only.
CLK          Output    SDIO only.
CMD, D0-D3   Both      Need pull-ups. D1 is also the interrupt of the
                       co-processor. SDIO only.
RESET        Output    Rests high, a low pulse restarts the co-processor.
============ ========= ======================================================

HANDSHAKE and DATA READY need a pull-down, because the co-processor releases
them during a reset.

RESET is required with every transport: it is how the driver recovers a
co-processor that does not answer.

.. _esp_hosted_reset:

RESET of the ESP32 chips
------------------------

Connect RESET to the EN pin of the ESP32, and set the RESET pin of its firmware
to -1. The firmware can also use a GPIO for this line, but then:

- The reset is done by software, so it cannot recover a firmware that hangs.
- Version 3.1.0 may restart by itself. Its interrupt handler takes a pulse that
  is already over when the handler runs, for example noise on the line, as a
  long reset. This was seen on an ESP32-C3 using UART, with data being
  transferred. The UART tests were made with a firmware that ignores these
  pulses.

.. _esp_hosted_sdio:

SDIO
----

The co-processor needs a dedicated SDIO bus. A board may share the
controller with a card on separate pins if it serializes access.
Boards that release reset and wait for the co-processor before routing the
bus can select ``CONFIG_WL_ESP_HOSTED_SDIO_PRESTARTED`` to skip the initial
reset. On subsequent opens, the board must restore the identification
clock during reset. The first probe after reset queries the OCR directly.
Retries use the normal SDIO reset sequence.
In the ESP32 chips the pins of SDIO are fixed.

The driver uses the bus with four data lines, or with D0 only if the SDIO
controller is configured for it (e.g. ``CONFIG_SDMMC1_WIDTH_D1_ONLY``). The board
sets the clock. D1 has to be connected in both cases, because of the interrupt.

SDIO is more sensitive to the wiring than the other transports: several lines
switch at the same time as the clock. Use a printed circuit board or very short
wires, with more than one ground.

It was only tested with jumper wires of a bench setup, with a WeAct STM32H743 as
the host:

- ESP32-C6-DevKitC-1: it worked with four data lines at 4, 10 and 24 MHz, after
  two changes in the firmware of the co-processor. With its default options the
  reads failed with four data lines, also at 4 MHz.

  - ``CONFIG_EH_TRANSPORT_CP_SDIO_NSEND_PSAMPLE``, to change the data in the
    falling edge of the clock.
  - The lowest drive strength in CMD and D0-D3 (``GPIO_DRIVE_CAP_0``). ESP-IDF
    sets the highest one in ``sdio_slave.c`` and has no option for it, so the
    code of the firmware has to be changed. Without this, the reads failed when
    the four data lines went high at the same time.

- ESP32-C5-DevKitC-1, with the unmodified firmware: it worked with one data line
  at 4 MHz, still with a few bus errors, and not with four data lines. The two
  changes above were not tested with it.

Registration
------------

The board logic describes the connection with a ``struct esp_hosted_lower_s``
(``include/nuttx/wireless/esp_hosted.h``) and registers the driver, usually in
``board_late_initialize()``:

.. code-block:: c

   #include <nuttx/wireless/esp_hosted.h>

   static const struct esp_hosted_lower_s g_esp_hosted_lower =
   {
     .devid     = SPIDEV_WIRELESS(0),
     .frequency = 18750000,
     .reset     = esp_hosted_reset,      /* true: drive the line low */
     .handshake = esp_hosted_handshake,  /* true: the line is high */
     .dataready = esp_hosted_dataready,
     .attach    = esp_hosted_attach,     /* Attach both interrupts */
   };

   int board_esp_hosted_initialize(void)
   {
     struct spi_dev_s *spi = stm32_spibus_initialize(2);

     return esp_hosted_register(spi, &g_esp_hosted_lower);
   }

With the UART transport the structure only has ``baud`` and ``reset``, and the
driver is registered with ``esp_hosted_register_uart()``. With SDIO it has
``reset`` and ``interrupt``, which enables the interrupt of D1, and the driver is
registered with ``esp_hosted_register_sdio()``.
``boards/arm/stm32h7/weact-stm32h743/src/stm32_esp_hosted.c`` is a complete
example of the three, and
``boards/risc-v/esp32c6/common/src/esp_board_esp_hosted.c`` a shorter one, only
for SPI.

.. c:function:: int esp_hosted_register(FAR struct spi_dev_s *spi, \
                FAR const struct esp_hosted_lower_s *lower)

   Reset the co-processor, wait for it to boot and register its network
   interface. It blocks for about two seconds.

   :param spi: SPI bus the co-processor is connected to.
   :param lower: Board lower half. It must persist for the lifetime of the
                 driver.

   :return: ``OK`` on success, ``-ENODEV`` if the co-processor does not answer,
            or another negated errno value.

.. c:function:: int esp_hosted_register_uart(FAR const char *path, \
                FAR const struct esp_hosted_lower_s *lower)

   The same for a co-processor connected to the UART ``path``, e.g.
   ``/dev/ttyS1``.

.. c:function:: int esp_hosted_register_sdio(FAR struct sdio_dev_s *sdio, \
                FAR const struct esp_hosted_lower_s *lower)

   The same for a co-processor connected to the SDIO bus ``sdio``.

Usage
=====

Wi-Fi
-----

Join a WPA2 network and get an address with DHCP::

   nsh> ifup wlan0
   nsh> wapi scan wlan0
   nsh> wapi psk wlan0 mypassphrase 3 2
   nsh> wapi essid wlan0 myssid 1
   nsh> renew wlan0

The last argument of ``wapi psk`` is the WPA version: 1 for WPA, 2 for WPA2 and
3 for WPA3. The driver does not join a network with a weaker security than the
one requested.

``wapi`` does not print a message when the connection fails, for example
because of a wrong passphrase. Check its result with ``echo $?``.

The Wi-Fi power save is disabled by default. ``wapi power_save wlan0 on``
enables it.

Bluetooth LE
------------

With ``CONFIG_WL_ESP_HOSTED_BT`` the driver registers the controller in one of
two ways:

- ``CONFIG_NET_BLUETOOTH``: as the ``bnep0`` network device, for the NuttX
  Bluetooth stack and the :doc:`btsak </applications/wireless/btsak/index>`
  tool.
- ``CONFIG_UART_BTH4``: as the ``/dev/ttyHCI0`` device, for a Bluetooth stack
  that uses the H4 protocol.

For example, with ``btsak``::

   nsh> bt bnep0 scan start
   nsh> bt bnep0 scan get
   nsh> bt bnep0 scan stop

If the co-processor has no Bluetooth, the driver logs a warning and only
registers the Wi-Fi.

When the co-processor restarts, the driver enables the controller again and
gives the stack an HCI *Hardware Error* event. The NuttX Bluetooth stack
ignores this event: start the scan or the advertising again. The stack does not
repeat its HCI initialization either, so a firmware for another co-processor
must start with the LE events enabled.

Firmware update
---------------

With ``CONFIG_WL_ESP_HOSTED_OTA`` the driver registers ``/dev/esp_hosted_fw``.
Reading it gives the version of the firmware that is running. A firmware image
written to it replaces the firmware of the co-processor, which restarts with
the new one when the device is closed. For example, with an image downloaded
to an SD card::

   nsh> cat /dev/esp_hosted_fw
   3.1.0
   nsh> curl -o /mnt/sd/fw.bin http://10.0.0.2:8000/fw.bin
   nsh> cp /mnt/sd/fw.bin /dev/esp_hosted_fw
   nsh> cat /dev/esp_hosted_fw
   3.1.1

The image is the one the firmware of the co-processor accepts. For the
Espressif firmware it is the application image of its build,
``network_adapter.bin``.

The co-processor writes the new image while the old one runs, so it needs room
for two images. It checks the new one before it switches to it. If the check
fails, ``close()`` returns ``-EBADMSG`` and the old firmware keeps running; an
image larger than the room for it is ``-EFBIG``. An update that is interrupted
also leaves the old firmware. ``cp`` does not report the result of
``close()``: the driver also logs it.

Only one program can write to the device at a time. The data goes in pieces of
1400 bytes, one command each, so an update takes tens of seconds.

Adding another co-processor
===========================

To use another Wi-Fi chip, write a firmware for it that implements the protocol
below. The driver does not change, and the board only describes the wiring. For
example, a Raspberry Pi Pico 2 W could be the co-processor of another MCU this
way, although there is no firmware for it in NuttX.

.. note::

   This is only for a chip that is *next to* the MCU that runs NuttX. If NuttX
   runs in the Pico 2 W itself, use the native driver of its radio: see
   :doc:`/platforms/arm/rp23xx/boards/raspberrypi-pico-2-w/index`.

Frames
------

Every frame has a 12-byte header, little endian, and up to 1588 bytes of
payload:

======= ====== =============================================================
Offset  Size   Field
======= ====== =============================================================
0       1      Interface type (bits 0-3) and number (bits 4-7)
1       1      Flags. Bit 0: more fragments of this message follow
2       2      Payload length
4       2      Payload offset, always 12
6       2      Checksum: sum of all the bytes of the frame, with this field
               as zero
8       2      Sequence number
10      1      Throttle (bits 0-1) and UART receive credit (bits 2-7)
11      1      Packet type: 0x33 in the boot event, the H4 type in the HCI
               packets sent by the host
======= ====== =============================================================

The interface type tells what the payload is:

===== ======================================================================
Type  Payload
===== ======================================================================
1     Ethernet frame of the station
2     Ethernet frame of the access point (not used by the driver yet)
3     Command, response or event
4     HCI packet. From the co-processor, its first byte is the H4 type
5     Boot event
===== ======================================================================

Transport
---------

- **SPI**: every transaction moves 1600 bytes in both directions. The
  co-processor raises HANDSHAKE when it is ready for a transaction and lowers it
  when CS falls. It keeps DATA READY high while it has a frame to send. A side
  with nothing to send sends an all zero header. The host does not check the
  checksum.
- **UART**: the frames follow each other without padding. The checksum is
  required, because it is used to find the start of the frames. The firmware
  should announce a receive credit in the boot event, or the host may overrun
  its buffer. Then every frame it sends carries how many units it has taken out
  of that buffer, modulo 64. If it has no data to send, it reports them with a
  frame without payload.
- **SDIO**: the one of the SDIO slave peripheral of the ESP32 chips. The
  registers and the data window are described at the beginning of
  ``esp_hosted_sdio.c``. A frame has up to 1536 bytes. The checksum is not
  required.

Boot event
----------

After a reset the firmware sends a frame of type 5 and packet type 0x33. Over
UART it must come within 3 seconds. Over SPI the host waits 1.5 seconds before
it starts the transactions and then 1 second more. Over SDIO it comes after the
host sets the bit 0 of the register 0x8c. The firmware must accept
commands at most 500 ms after this frame. The payload is
``0x22``, the length of the rest, and a list of ``{tag, length, value}``. The
driver reads these tags and skips the others:

===== ======================================================================
Tag   Value
===== ======================================================================
0x17  Firmware version, 4 bytes: ``(major << 16) | (minor << 8) | patch``
0x1b  SDIO: its second byte tells how the frames are packed. 1: one right after
      the other. Otherwise each one starts in a multiple of 4 bytes
0x1c  Largest frame, 4 bytes
0x1d  UART receive credit: unit and window, both in bytes, 2 bytes each
===== ======================================================================

Commands
--------

The payload of a frame of type 3 is ``01 06 00``, the name ``RPCRsp`` (commands
and responses) or ``RPCEvt`` (events), ``02``, the length in 2 bytes and a
protocol buffer message. The messages are in
``drivers/wireless/esp_hosted/esp_hosted_rpc.proto``, a subset of
``rpc_v2.proto``. The identifier of a response is the one of the command plus
256, it repeats its ``uid``, and its result is an ESP-IDF error code, zero on
success.

The firmware needs to implement these commands:

.. list-table::
   :header-rows: 1
   :widths: 15 45 40

   * - Identifier
     - Command
     - Used for
   * - 278, 260, 280
     - Initialize, set the mode, start
     - Start. A firmware may ignore the values of the initialization, which are
       the ones of the ESP-IDF Wi-Fi driver.
   * - 385
     - Get the MAC address
     - Start
   * - 270, 271
     - Set and get the power save
     - Start, ``wapi power_save``
   * - 286, 288, 289
     - Start a scan, with the time to spend in each channel, get the number of
       networks, get the networks
     - ``wapi scan``
   * - 284, 282, 283
     - Set the network, connect, disconnect
     - ``wapi essid``, ``wapi disconnect``
   * - 294
     - Get the information of the access point
     - ``wapi sense``, ``wapi freq``
   * - 387
     - Control a feature
     - Bluetooth. Without it, return the error 0x106 (not supported).
   * - 272, 273, 274, 266
     - Begin a firmware update, write a piece of the image, end it, activate
       it
     - ``/dev/esp_hosted_fw`` (optional). End checks the image: on failure
       return 0x1503. Write returns 0x104 when the image does not fit.
       Activate restarts the co-processor after its response is sent.

And to send these events: 774 (scan done), 775 (connected) and 776
(disconnected, also when it fails to connect). Send 776 only when the firmware
stops trying, because the driver takes it as the result of the command 282.

The network of the command 284 has the weakest security that the host accepts,
in ``threshold``. The firmware must refuse a weaker network, the driver cannot
check it.

Adding a transport
==================

Only ``esp_hosted_spi.c``, ``esp_hosted_uart.c`` and ``esp_hosted_sdio.c`` know
how the frames are moved. Another transport is one more file with these functions,
declared in ``esp_hosted.h``:

- ``esph_transport_initialize()``: start the transport thread.
- ``esph_transport_reset()``: stop, reset the co-processor and start again.
- ``esph_transport_kick()``: there is a frame to send.

The thread gets the frames to send from ``esph_core_txnext()`` and gives the
received ones to ``esph_core_rx()``. It also needs an option in the transport
choice of the ``Kconfig``, its fields in ``esph_dev_s`` and
``esp_hosted_lower_s``, and a register function in ``esp_hosted_core.c``.

Troubleshooting
===============

- **No boot event from the co-processor** (``-ENODEV``): check the power, the
  ground and the RESET line, and that the firmware was built for the same
  transport and, with SPI, for mode 3.
- **The commands time out but the boot event came**: check that the firmware
  uses the RPC V2 commands.
- **The co-processor restarts by itself**: if it is an ESP32 and RESET is
  connected to a GPIO, see :ref:`esp_hosted_reset`.
- **Errors in the SPI data**: use short wires, with a ground next to SCK, or
  a lower ``frequency``.
- **No SDIO card, or errors in the SDIO bus**: check the pull-ups, and that
  D0-D3 are in the right order. Try with one data line and with a lower clock,
  which tell if the problem is the wiring. If only the reads with four data
  lines fail, check the ground between the boards and lower the drive strength
  of the co-processor, see :ref:`esp_hosted_sdio`. A co-processor that is not
  reset with the host may not start: check the RESET line.
- **UART data lost at a high baud rate**: check that the reception uses DMA and
  that the firmware announces the receive credit.
- **The Wi-Fi is slow with Bluetooth enabled**: the NuttX Bluetooth stack starts
  advertising at boot. If it is not needed, stop it with
  ``bt bnep0 advertise stop``.
- Enable ``CONFIG_DEBUG_WIRELESS_ERROR``, ``_WARN`` and ``_INFO`` for more
  messages.

Limitations
===========

- Only the station mode is supported (no access point yet).
- Only one co-processor.
- WEP and WPA Enterprise are not supported. WPA3 was only tested with the
  GD32VW553.
- The channel and the bit rate cannot be set, the co-processor chooses them.
- The firmware update was only tested with the GD32VW553 and the ESP32-C6.
