``cansend`` SocketCAN cansend tool
==================================

Enable ``CONFIG_CANUTILS_CANSEND``, which depends on
``CONFIG_NET_CAN`` and ``CONFIG_CANUTILS_LIBCANUTILS``. Bring up a
SocketCAN interface before sending. Replace ``can0`` with the actual
interface name:

.. code-block:: console

   nsh> cansend can0 123#DEADBEEF

This sends one Classic CAN data frame with standard identifier
``0x123`` and four data bytes. Use three hexadecimal digits for a
standard identifier and eight for an extended identifier. Classic CAN
data frames take up to eight bytes. Use ``123#R`` for a remote frame
or ``123#R3`` to request a data length of three.

For CAN FD, use ``<id>##<flags><data>``. The flags occupy one hex digit
and the data can contain up to 64 bytes. The tool checks the interface
MTU and enables CAN FD on the socket before sending. A successful write
returns status zero.
