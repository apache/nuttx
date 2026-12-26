===================
``mcuboot`` MCUboot
===================

Description
-----------

The NuttX port of MCUboot secure boot library expects that the platform provides
a Flash storage with the following partitions:

- ``CONFIG_MCUBOOT_PRIMARY_SLOT_PATH``: MTD partition for the application
  firmware image PRIMARY slot;
- ``CONFIG_MCUBOOT_SECONDARY_SLOT_PATH``: MTD partition for the application
  firmware image SECONDARY slot;
- ``CONFIG_MCUBOOT_SCRATCH_PATH``: MTD partition for the Scratch area;

Also, these are optional features that may be enabled:

- ``CONFIG_MCUBOOT_WATCHDOG``: If ``CONFIG_WATCHDOG`` is enabled, MCUboot shall
  reset the watchdog timer indicated by ``CONFIG_MCUBOOT_WATCHDOG_DEVPATH`` to
  the current timeout value, preventing any imminent watchdog timeouts.
  ``CONFIG_MCUBOOT_WATCHDOG_TIMEOUT`` (default 10000 ms) is the timeout that
  MCUboot sets before it starts the watchdog. MCUboot feeds the watchdog while
  it copies and erases the images, and the application that MCUboot starts
  must keep feeding it: once started, the watchdog cannot be stopped.

The porting layer of MCUboot library consists of the following interfaces:

- ``<flash_map_backend/flash_map_backend.h>``, for enabling MCUboot to manage
  the application firmware image slots in the device storage.
- ``<mcuboot_config/mcuboot_config.h>``, for configuration of MCUboot's features.
- ``<mcuboot_config/mcuboot_logging.h>``, for providing logging capabilities.
- ``<os/os_malloc.h>``, for providing MCUboot access to the OS memory management interfaces.
- ``<sysflash/sysflash.h>``, for configuration of the system's flash area organization.

The NuttX port of MCUboot is implemented at application-level and requires minimal
knowledge about characteristics of the underlying storage device. Each slot is an
MTD partition (for example from ``mtd_partition()``) registered as a character device
with ``register_mtddriver()``, and MCUboot manages it with standard POSIX file
operations (e.g. ``open()`` / ``close()`` / ``read()`` / ``write()`` / ``ioctl()``).

MCUboot expects raw flash semantics: a write programs the flash without erasing it
first, and only ``flash_area_erase()`` erases. So the slots are opened with
``O_DIRECT | O_SYNC``, which makes the ``FTL`` layer program the MTD directly
instead of doing a read-modify-erase-write of the whole erase block.
``flash_area_erase()`` writes back a partly written block (``BIOC_FLUSH``), erases
whole erase blocks with ``MTDIOC_ERASESECTORS`` and drops the cached data with
``BIOC_DISCARD``.

Creating MCUboot-compatible application firmware images
-------------------------------------------------------

One common use case for MCUboot is to integrate it to a firmware update agent, which
is an important component of a secure firmware update subsystem. Through MCUboot APIs
an application is able to install a newly received application firmware image and,
once this application firmware image is assured to be valid, the application may
confirm it as a stable image. In case that application firmware image is deemed
bogus, MCUboot provides an API for invalidating that update, which will induce a
rollback procedure to the most recent stable application firmware image.

The ``CONFIG_EXAMPLES_MCUBOOT_UPDATE_AGENT`` example demonstrates this workflow by
downloading an application firmware image from a webserver, installing it and triggering
the firmware update process for the next boot after a system reset. There is also the
``CONFIG_EXAMPLES_MCUBOOT_SLOT_CONFIRM``, which is a fairly simple example that just
calls an MCUboot API for confirming the executing application firmware image as stable.

For more information about all MCUboot examples, see ``examples/mcuboot`` directory.

The ``mcuboot`` command
-----------------------

``CONFIG_MCUBOOT_COMMAND`` adds an NSH command that shows and changes the MCUboot
state of the running application, like the ``mcuboot`` shell command of Zephyr. It
handles every image that the NuttX port of MCUboot is built for
(``MCUBOOT_IMAGE_NUMBER``):

- ``mcuboot``: for each image, the swap type and, for each slot, the image version
  and size and the trailer state.
- ``mcuboot confirm``: confirm the running images.
- ``mcuboot request_upgrade [permanent] [image]``: boot the secondary slot next, as
  a test or for good, of one image or of every image that has one.
- ``mcuboot erase <area_id>``: erase a slot that is not a primary one.

With ``CONFIG_MCUBOOT_COMMAND_SMP``, ``mcuboot smp`` is an SMP (MCUmgr) server on
the console for the image management of MCUmgr clients (``mcumgr``, ``smpmgr``,
``smpclient``). The command takes the console, as ``rz`` and ``sz`` do: the client
types ``mcuboot smp`` at the NSH prompt and then sends its requests in the SMP
console framing (base64 lines that start with ``0x06 0x09`` or ``0x04 0x14``). NSH
gets the console back on Ctrl-C, when the console closes, or when no input arrives
for ``CONFIG_MCUBOOT_COMMAND_SMP_IDLE`` seconds.

The server answers the OS echo, reset and MCUmgr parameters requests and the image
state (list, test, confirm), upload and erase requests. An upload goes straight to
the secondary slot of the image that the request names, so the image needs no copy
in a file system. The first chunk must start with an MCUboot image header, and at
the end the SHA-256 of the whole file must match the one that the client sent;
MCUboot checks the signature at the next boot. The erase slots are numbered as in
Zephyr: ``2n + 1`` is the secondary slot of image ``n``.

The chunks of an upload may have any length: the server writes the slot in whole
write units (``flash_area_align()``), so the upload also works on a flash with ECC,
whose write unit can be programmed only once after an erase. A confirm request
without a hash, or with the null hash that ``mcumgr image confirm`` sends, confirms
the running image.

``CONFIG_MCUBOOT_COMMAND_SMP_BUFSIZE`` is the largest request and the ``buf_size``
of the MCUmgr parameters. A client that sends larger frames without asking for the
parameters gets no answer, as with Zephyr. For example, with the ``mcumgr`` client
of the Zephyr project, after ``mcuboot smp`` was typed and the terminal closed::

  $ mcumgr --conntype serial --connstring dev=/dev/ttyACM0,baud=115200 image upload app.signed.bin
  $ mcumgr --conntype serial --connstring dev=/dev/ttyACM0,baud=115200 image list
  $ mcumgr --conntype serial --connstring dev=/dev/ttyACM0,baud=115200 image test <hash>
  $ mcumgr --conntype serial --connstring dev=/dev/ttyACM0,baud=115200 reset

Using MCUboot on NuttX as a secure boot solution
------------------------------------------------

NuttX port for MCUboot also enables the creation of a secure bootloader application
requiring minimal platform-specific implementation. The logical implementation for
the secure boot is performed at application-level by the MCUboot library. Once MCUboot
validates the application firmware image, it delegates the loading and execution of the
application firmware image to a platform-specific routine, which is accessed via
``boardctl(BOARDIOC_BOOT_IMAGE)`` call. Each platform must then provide an implementation
for the ``board_boot_image()`` for executing the required actions in order to boot a new
application firmware image (e.g. deinitialize peripherals, load the Program Counter register
with the application firmware image entry point address).

The MCUboot bootloader application may be enabled by selecting the ``CONFIG_MCUBOOT_BOOTLOADER``
option.

Assumptions
-----------

IOCTL MTD commands
~~~~~~~~~~~~~~~~~~

The implementation of ``<flash_map_backend/flash_map_backend.h>`` expects that the MTD
driver for a given image partition handles the following ``ioctl`` commands:

- ``MTDIOC_GEOMETRY``, for retrieving information about the geometry of the MTD,
  required for the configuration of the size of each flash area.
- ``BIOC_PARTINFO``, for the size of the partition.
- ``MTDIOC_ERASESTATE``, for retrieving the byte value of an erased cell of the MTD,
  required for the implementation of ``flash_area_erased_val()`` interface.
- ``MTDIOC_ERASESECTORS``, for ``flash_area_erase()``.

``mtd_partition()`` handles ``MTDIOC_GEOMETRY``, ``BIOC_PARTINFO`` and
``MTDIOC_ERASESECTORS``, and passes the other commands to the parent MTD driver.

Write access alignment
~~~~~~~~~~~~~~~~~~~~~~

Through ``flash_area_align()`` interface MCUboot expects that the implementation provides
the shortest data length that may be written via ``flash_area_write()`` interface. The NuttX
implementation passes through the ``BCH`` and ``FTL`` layers, which appropriately handle the
write alignment restrictions of the underlying MTD. So The NuttX implementation of
``flash_area_align()`` is able to return a fixed value of 1 byte, even if the MTD does not
support byte operations.

Limitations
-----------

``<flash_map_backend/flash_map_backend.h>`` functions are not multitasking-safe
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

MCUboot's documentation imposes no restrictions regarding the usage of its public interfaces,
which doesn't mean they are thread-safe.
But, regarding NuttX implementation of the ``<flash_map_backend/flash_map_backend.h>``, it is
safe to state that they are **not** multitasking-safe. NuttX implementation manages the MTD
partitions via character device drivers. As file-descriptors cannot be shared between different
tasks, if one task calls ``flash_area_open`` and another task calls ``flash_area_<read/write/close>``
passing the same ``struct flash_area`` instance, it will result in failure.
