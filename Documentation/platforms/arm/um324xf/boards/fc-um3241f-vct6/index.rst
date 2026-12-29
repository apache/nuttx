===============
fc-um3241f-vct6
===============

.. tags:: arch:arm, chip:um324xf, part:um3241f, vendor:unicmicro

The **Unicmicro FC-UM3241F-VCT6** is a flight controller board based on the
Unicmicro ``UM3241F-VCT6`` (LQFP100, 336 MHz ARM Cortex-M4F, 512 KB internal
eFlash, 192 KB internal SRAM, and 2 MB SiP QSPI PSRAM).

Features
========

* **MCU**: Unicmicro ``UM3241F-VCT6`` @ 336 MHz (8.000 MHz crystal on
  ``PH0`` / ``PH1``)
* **Onboard Flash**:
  * ``U9``: Winbond ``W25Q128JVSIQ`` 16 MB SPI NOR Flash on ``SPI1``
  * ``U19``: Winbond ``W25Q32JVSNIQ`` 4 MB SPI NOR Flash on ``SPI3``
* **Sensors & Peripherals**:
  * ``U16``: InvenSense ``ICM-42688-P`` 6-axis IMU on ``SPI2``
  * ``U10``: Goertek ``SPA06-003`` barometer on ``I2C1`` (``0x76``)
  * ``U5``: ``AT7456E`` analog OSD on ``SPI0``
  * ``U6``: ``SN65HVD230DR`` CAN transceiver on ``CAN1`` (``PB12`` / ``PB13``)
  * **USB**: USB Type-C Full-Speed Device on ``PA11`` (DM) / ``PA12`` (DP)
  * **Status LEDs**: Active-low Blue LED (``PC4``) and Green LED (``PC5``)

Pin Mapping
===========

========== ============= ===================================================
Interface  Pins          Function
========== ============= ===================================================
UART4      PC12 / PD2    Default NSH serial console (115200 8N1)
UART0      PB6 / PA10    VTX / telemetry (PB7 strapped to PB6, kept high-Z)
UART1      PA2 / PA3     Telemetry 1
UART2      PD8 / PB11    RC receiver input
UART3      PA0 / PA1     GNSS port
UART5      PC6 / PC7     Telemetry 2
SPI0       PA5/PA6/PA7   AT7456E OSD (CS: ``PA4``)
SPI1       PB10/PC2/PC3  W25Q128JVSIQ 16 MB NOR Flash (CS: ``PC15``)
SPI2       PC10/PC11/PB5 ICM-42688-P IMU (CS: ``PC14``, INT: ``PC13``)
SPI3       PE3/PE5/PE6   W25Q32JVSNIQ 4 MB NOR Flash (CS: ``PE4``)
I2C1       PB14 / PB15   SPA06-003 barometer + external compass
CAN1       PB12 / PB13   SocketCAN ``can0`` (SN65HVD230DR)
USB FS     PA11 / PA12   USB CDC-ACM console / device
LEDs       PC4 / PC5     Active-low user/status LEDs (``/dev/userleds``)
========== ============= ===================================================

Configurations
==============

nsh
---

Configures the NuttShell (``nsh>``) on ``UART4`` (``PC12`` TX, ``PD2`` RX at
``115200`` baud), mounts ``/proc``, and registers ``/dev/userleds``
(``PC4`` / ``PC5``):

.. code:: console

   $ ./tools/configure.sh fc-um3241f-vct6:nsh
   $ make -j$(nproc)

Flashing
========

Flash ``nuttx.bin`` to internal eFlash alias ``0x08000000`` (or flash
``nuttx.hex`` directly) via the built-in ROM USB DFU bootloader (hold
``BOOT0`` while connecting USB Type-C ``PA11`` / ``PA12``):

.. code:: console

   $ dfu-util -a 0 -s 0x08000000:leave -D nuttx.bin

or via SWD (``PA13`` SWDIO / ``PA14`` SWCLK) using J-Link or pyOCD.
