=====================
USB/IP Device Sharing
=====================

USB/IP carries USB traffic over TCP/IP so that a device physically attached
to one machine can be used by another. NuttX implements both halves of the
protocol, and interoperates with the Linux ``usbip`` tools and the
``vhci-hcd`` and ``usbip-host`` kernel modules.

The protocol is the one described in ``Documentation/usb/usbip_protocol.rst``
in the Linux kernel, and originally in *USB/IP: A Transparent Device Sharing
Technology over IP Network* (Hirofuchi and Kawai). The well-known TCP port is
3240.

Roles
=====

vhci (client)
  ``CONFIG_USBIP_VHCI`` provides a virtual USB host controller. Devices
  imported from a remote server appear on its virtual root hub ports and are
  enumerated by the ordinary NuttX enumeration logic, so class drivers such
  as ``CONFIG_USBHOST_CDCACM`` or ``CONFIG_USBHOST_MSC`` bind to them without
  modification.

stub (server)
  ``CONFIG_USBIP_STUB`` exports locally attached USB devices. A wildcard
  host class driver -- a registry entry with ``nids == 0``, the
  lowest-priority "match anything" fallback -- claims any device that no
  specific class driver wants, caches its descriptors, and serves transfers
  arriving over TCP with the blocking ``DRVR_`` methods through a small
  worker pool. A device that a local class driver matches exactly stays
  local; detaching it from that driver at runtime is not supported.

User space interface
====================

The drivers own the whole protocol, including the TCP connections. User
space only issues ioctls on ``/dev/usbip-vhci`` and ``/dev/usbip-stub``.

``apps/system/usbip`` is the tool that issues them::

  usbip list   -r <host> [-p <port>]        List a remote host's devices
  usbip list   -l                           List local exportable devices
  usbip attach -r <host> -b <busid>         Import a device
  usbip detach -P <port>                    Release an imported device
  usbip port                                Show the virtual ports
  usbip unexport -b <busid>                 Disconnect a device's client
  usbip server [-p <port>]                  Start serving local devices

``<host>`` is an IPv4 or IPv6 address. With both families enabled, the stub
server listens on both.

Interface
=========

The public interface is ``include/nuttx/usb/usbip.h``. The vhci driver
registers ``/dev/usbip-vhci`` and accepts:

============================ ==============================================
Command                      Argument
============================ ==============================================
``USBIPIOC_VHCI_ATTACH``     ``struct usbip_attach_s *`` (in/out)
``USBIPIOC_VHCI_DETACH``     ``struct usbip_detach_s *``
``USBIPIOC_VHCI_NPORTS``     ``int *`` (out)
``USBIPIOC_VHCI_PORTINFO``   ``struct usbip_portinfo_s *`` (in/out)
``USBIPIOC_VHCI_DEVLIST``    ``struct usbip_devlist_s *`` (in/out)
============================ ==============================================

The stub driver registers ``/dev/usbip-stub`` and accepts:

============================ ==============================================
Command                      Argument
============================ ==============================================
``USBIPIOC_STUB_NDEVS``      ``int *`` (out)
``USBIPIOC_STUB_DEVINFO``    ``struct usbip_devinfo_s *`` (in/out)
``USBIPIOC_STUB_START``      TCP port, or zero for the default
``USBIPIOC_STUB_UNEXPORT``   ``struct usbip_busid_s *``
============================ ==============================================

Configuration
=============

``CONFIG_USBIP_VHCI``
  Enable the virtual host controller. Requires ``CONFIG_USBHOST`` and
  ``CONFIG_NET_TCP``.

``CONFIG_USBIP_VHCI_NPORTS``
  Number of virtual root hub ports. Each port hosts one imported device over
  one TCP connection.

``CONFIG_USBIP_VHCI_NXFERS``
  Transfer containers preallocated per port. One is held for the duration of
  every transfer.

``CONFIG_USBIP_VHCI_DESCBUF``
  Size of the buffers returned by ``DRVR_ALLOC``. Enumeration fails with
  ``-E2BIG`` if a device's configuration descriptor does not fit.

``CONFIG_USBIP_VHCI_XFER_TIMEOUT``
  How long a blocking transfer waits for ``USBIP_RET_SUBMIT`` before it is
  cancelled and fails with ``-ETIMEDOUT``, or ``-EAGAIN`` on an interrupt
  endpoint.

``CONFIG_USBIP_VHCI_CANCEL_TIMEOUT``
  How long ``cancel()`` waits for the peer to acknowledge
  ``USBIP_CMD_UNLINK`` before the peer is disconnected.

``CONFIG_USBIP_STUB``
  Enable the device exporter. Requires ``CONFIG_USBHOST`` and
  ``CONFIG_NET_TCP``.

``CONFIG_USBIP_STUB_NDEVS``
  Number of exportable device slots.

``CONFIG_USBIP_STUB_NXFERS``
  Transfer containers per exported device. One is held from the arrival of
  a ``USBIP_CMD_SUBMIT`` until its reply is sent, so this bounds how many
  transfers a client may queue.

``CONFIG_USBIP_STUB_XFERSIZE``
  Largest transfer passed to the host controller in one call. A longer transfer
  from the client is issued in chunks of this size.

``CONFIG_USBIP_STUB_NWORKERS``
  Most worker threads per exported device. One serves the control endpoint
  and one more starts for each other endpoint the client uses. Set it above
  the number of endpoints on which the client keeps a transfer pending.

``CONFIG_USBIP_STUB_BUFSIZE``
  Most bytes the queued transfers of one exported device may hold. A larger
  transfer is refused with ``-EOVERFLOW``.

Network settings
  Set ``CONFIG_NET_TCP_WINDOW_SCALE``, ``CONFIG_NET_TCP_OUT_OF_ORDER`` and
  ``CONFIG_NET_TCP_DELAYED_ACK``. Set ``CONFIG_NET_RECV_BUFSIZE`` to 65536
  and ``CONFIG_NET_TCP_NWRBCHAINS`` to 64 or more.

Implementation notes
====================

SET_ADDRESS is not sent
  ``usbhost_enumerate()`` unconditionally issues ``SET_ADDRESS``, but an
  imported device already owns an address assigned by the host controller it
  is really attached to, and USB/IP addresses it by ``devid`` instead. The
  driver therefore swallows ``SET_ADDRESS`` and reports success. There is no
  address translation table: ``devid`` is a per-port constant, so the
  mapping is the port index.

cancel() blocks
  Class drivers free the memory a completion callback would touch as soon as
  ``cancel()`` returns, and here that callback is a network round trip away.
  ``cancel()`` therefore waits for the transfer to complete. A peer that
  does not answer within ``CONFIG_USBIP_VHCI_CANCEL_TIMEOUT`` is
  disconnected, which completes it.

One transfer per endpoint
  ``struct usbhost_driver_s`` allows one transfer at a time on an endpoint
  other than an isochronous one, and the client returns ``-EBUSY`` for a
  second. Each transfer costs one network round trip, so throughput grows
  with the transfer size a class driver uses.

Isochronous transfers
  An isochronous endpoint takes several transfers at a time through
  ``DRVR_ASYNCH``, each of a whole number of packets. The callback runs once
  per packet with that packet's length, and a lost packet is reported with
  length zero. ``DRVR_TRANSFER`` is not available on such an endpoint.

Stub teardown has one owner
  The stub's receive thread reaps the workers, drains the queues and
  closes the socket as the last thing it does, whether the export ends by
  a peer disconnect, a stream error or an unexport request. The unexport
  path only forces the receive thread out of the socket and waits for it.

Limitations
===========

- ``struct usbhost_driver_s`` cannot ask for a zero-length packet after a
  bulk OUT transfer, so the client never asks the server for one. A class
  driver that needs one submits an empty transfer.
- Only TCP is supported, which is all the protocol defines.
- A hub behind a virtual port is not supported. Each virtual port hosts
  exactly one device.
- The stub reports the requested length as ``actual_length`` for a
  successful control IN transfer: the blocking control methods of
  ``struct usbhost_driver_s`` do not report a transfer count. The unused
  buffer tail is zero filled.
- The stub cannot take a device away from a class driver that matched it
  exactly; only devices left to the wildcard fallback are exportable.

Example
=======

Export a device from a Linux host and import it on a NuttX target::

  # On Linux
  modprobe usbip-host
  usbipd -D
  usbip list -l
  usbip bind -b 1-4

  # On NuttX
  nsh> usbip list -r 192.168.1.10
  nsh> usbip attach -r 192.168.1.10 -b 1-4
  nsh> usbip port
  nsh> usbip detach -P 0

``boards/sim/sim/sim/configs/usbip`` is a ready-made configuration for the
simulator. It needs no USB hardware, because the vhci driver is itself the
host controller.
