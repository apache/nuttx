==========================
``lsusb`` List USB Devices
==========================

``lsusb`` lists the devices attached to the USB host stack and decodes
their descriptors.  Its options and output follow the Linux ``lsusb``
command so the output is familiar, within the limits listed below.

It reads ``/proc/usb``, so it needs ``CONFIG_USBHOST_PROCFS``; see
:doc:`/os/drivers/special/usbhost`.  Enable it with
``CONFIG_SYSTEM_LSUSB``.

Usage
=====

::

    lsusb [-v] [-t] [-s [[bus]:][devnum]] [-d vendor:[product]]
          [-D file] [-V] [-h]

``-v``
  Decode the device, configuration, interface association, interface
  and endpoint descriptors, the SuperSpeed endpoint companion, and the
  HID and CDC class-specific descriptors.  Any other descriptor is shown
  as a hex dump.

``-s [[bus]:][devnum]``
  Show only the devices with this bus and/or device number, in decimal.
  A number without a colon is a device number.

``-d vendor:[product]``
  Show only the devices with this vendor and/or product ID, in
  hexadecimal.

``-t``
  Show the device tree: bus, then the hubs and the devices on their
  ports, one line per interface.

``-D file``
  Decode a descriptors file, either ``/proc/usb/<bus>-<devpath>/descriptors``
  or a copy of one.  Implies ``-v``.

``-V``, ``-h``
  Show the version or the usage.

The exit status is 1 when ``-s`` or ``-d`` match no device, when an
argument is malformed, and when a descriptors file cannot be decoded.

Examples
========

::

    nsh> lsusb
    Bus 001 Device 001: ID 0409:55aa QEMU QEMU USB Hub
    Bus 001 Device 002: ID 0627:0001 QEMU QEMU USB Keyboard
    Bus 001 Device 003: ID 46f4:0001 QEMU QEMU USB HARDDRIVE
    nsh> lsusb -t
    /:  Bus 001
        |__ Port 5: Dev 1, If 0, Class=Hub, 12M
            |__ Port 1: Dev 3, If 0, Class=Mass Storage, 12M
        |__ Port 6: Dev 2, If 0, Class=Human Interface Device, 480M
    nsh> lsusb -v -d 0627:
    Bus 001 Device 002: ID 0627:0001 QEMU QEMU USB Keyboard
    Device Descriptor:
      bLength                18
      bDescriptorType         1
      bcdUSB               2.00
      ...

Differences from Linux
======================

- Names come from the strings the device reports and from a built-in
  table of USB class names; there is no ``usb.ids`` database.
- Root hubs are not listed as devices.
- Only the active configuration is shown.  NuttX does not read the other
  configurations, the BOS or the device status.
- ``-t`` does not show driver names.
- Root port numbers are the host controller's own.  An xHCI controller
  numbers its USB 2 and USB 3 ports in one range, where Linux shows them
  as two root hubs.
