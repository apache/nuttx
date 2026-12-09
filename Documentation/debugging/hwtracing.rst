===========================================
Hwtracing - Hardware Trace Device Framework
===========================================

Overview
--------

The hwtracing framework (``drivers/hwtracing``) connects the drivers of
on-chip trace hardware.  A trace device has one of three types:

- a source generates the trace data, for example a processor trace
  unit;
- a link passes the data of its input ports to its output ports, for
  example a funnel, a replicator or a FIFO;
- a sink stores the data, or sends it off the chip, for example a trace
  buffer or a trace port.

Each driver registers its devices with the framework and tells which
devices their output ports connect to.  To trace, the user names a
source and a sink, and the framework enables every device between them.

The CoreSight drivers (see :doc:`coresight`) are hwtracing devices.

Configuration
-------------

``CONFIG_HWTRACING``
  Enables the framework.

``CONFIG_HWTRACING_MAX_OUTPORT_NUM``
  The largest number of output ports that a device can describe, 2 by
  default.

``CONFIG_HWTRACING_TIMEOUT``
  How many microseconds ``hwtracing_timeout()`` polls a register before
  it gives up, 100 by default.

``CONFIG_DEBUG_HWTRACING_ERROR``, ``CONFIG_DEBUG_HWTRACING_WARN``, ``CONFIG_DEBUG_HWTRACING_INFO``
  Enable ``hterr()``, ``htwarn()`` and ``htinfo()``, the debug output
  of the framework and of its drivers.  They are under
  ``CONFIG_DEBUG_HWTRACING``.

Registering a device
--------------------

.. c:function:: int hwtracing_register(FAR struct hwtracing_dev_s *htdev, FAR const struct hwtracing_desc_s *desc)

.. c:function:: void hwtracing_unregister(FAR struct hwtracing_dev_s *htdev)

A driver embeds ``struct hwtracing_dev_s`` in the structure of its
device, points its ``ops`` to the operations of the device type, and
registers it with a ``struct hwtracing_desc_s`` that describes the
device:

- ``name``: the name of the device, which other devices use to connect
  to it;
- ``addr``: the base address of its registers;
- ``type`` and ``subtype``: source, link or sink, and which kind;
- ``outport_num`` and ``outports``: for each output port, the name of
  the device that it connects to (``remote``) and the input port of
  that device (``port``);
- ``clkname``, with ``CONFIG_CLK``: a clock that the framework enables
  while the device is in use.  With ``CONFIG_PM`` the framework also
  turns it off while the system is in ``PM_SLEEP``.

The connections are resolved by name whenever a device registers, so
the devices can register in any order.  ``hwtracing_find_dev()``
returns the registered device of a given name.

The operations are in ``struct hwtracing_source_ops_s``,
``struct hwtracing_link_ops_s`` or ``struct hwtracing_sink_ops_s``,
depending on the device type: ``enable()``, ``disable()`` and an
optional ``init()``.  The link operations also get the input and the
output port that the path goes through.

Enabling a trace path
---------------------

.. c:function:: int hwtracing_enable(FAR struct hwtracing_dev_s *srcdev, FAR struct hwtracing_dev_s *destdev)

.. c:function:: void hwtracing_disable(FAR struct hwtracing_dev_s *srcdev)

``hwtracing_enable()`` follows the connections from ``srcdev`` to
``destdev`` to build the path, calls ``init()`` for every device on the
path, and enables the source and then the other devices of the path.
The devices count their users, so a device on the paths of several
sources stays enabled until the last of these paths is disabled.
``hwtracing_disable()`` disables the devices on the path of ``srcdev``
and releases the path.

Helpers for drivers
-------------------

``include/nuttx/hwtracing/hwtracing.h`` also has macros to access
memory-mapped registers (``hwtracing_put32()``, ``hwtracing_get32()``,
``hwtracing_modify32()`` and others), and

.. c:function:: int hwtracing_timeout(uint32_t val, uint32_t mask, uintptr_t addr)

which polls the register at ``addr`` until the bits in ``mask`` equal
``val``.  It returns 0, or ``-EAGAIN`` after
``CONFIG_HWTRACING_TIMEOUT`` microseconds.
