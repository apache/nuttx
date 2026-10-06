==============================
FUSE (Filesystem in Userspace)
==============================

NuttX provides a transport-independent FUSE client core under ``fs/fuse``.
The core implements the NuttX ``mountpt_operations`` interface on top of the
standard FUSE wire protocol (kernel ABI 7.45, see ``include/nuttx/fuse.h``)
and dispatches each request through a pluggable transport.

Architecture
============

::

  Application (open/read/write/opendir ...)
        |
        v
      NuttX VFS
        |
        v
  fs/fuse core  (g_fuse_operations + FUSE encode/decode + node walk)
        |  conn->transport->request()
        v
  fuse_transport_ops  --------+------------------------+
        |                     |                        |
        v                     v                        v
  /dev/fuse transport    virtio-fs transport      (other transports)
  (CONFIG_FS_FUSE_DEV)   (CONFIG_FS_VIRTIOFS)

The core owns the filesystem semantics and the request life cycle.  A
transport only moves the FUSE request/reply bytes between the core and a
server.  ``fuse_request()`` computes the request ``unique`` and ``len``,
submits the request through ``conn->transport->request()``. Requests may
use a completion callback; synchronous requests use a semaphore-backed
callback.
The core submits ``FUSE_INIT`` asynchronously during bind, and subsequent
requests wait for its completion before proceeding.
The INIT reply must contain exactly one complete ``fuse_init_out`` with
the expected protocol major version.  The completion callback releases the
INIT request after publishing the negotiated maximum write size.

Concurrency
===========

Each request carries a completion callback and its argument.  Synchronous
callers use a stack ``sem_t`` until completion; asynchronous callers provide
their own callback.  Request IDs use an atomic counter, and the connection's
``initdone`` gates requests while ``initerror`` is ``-EINPROGRESS``.
The completion callback publishes success or the initialization error and
wakes waiting requests.  Unbind does not wait for an unfinished handshake
and does not send ``FUSE_DESTROY`` while initialization is pending.
The local transport uses its device lock to protect request queues.
Multiple VFS calls may therefore be in flight concurrently without holding
a connection lock for the full round trip.

Transports
==========

The mount type selects the transport through the mount data options:

============  ==================  =================================
Mount type    Option              Transport
============  ==================  =================================
``fuse``      ``fd=<n>``          ``/dev/fuse`` (``CONFIG_FS_FUSE_DEV``)
``virtiofs``  ``tag=<name>``      virtio-fs (``CONFIG_FS_VIRTIOFS``)
============  ==================  =================================

The ``fuse`` mount type is registered by the core.  Enabling the core alone
(``CONFIG_FS_FUSE``) provides no transport, so a mount only succeeds once at
least one transport is configured.

Configuration
=============

``CONFIG_FS_FUSE``
  Enable the transport-independent FUSE core and register the ``fuse`` mount
  type.

See also ``CONFIG_FS_FUSE_DEV`` for the local ``/dev/fuse`` transport and
``CONFIG_FS_VIRTIOFS`` for the virtio-fs transport.
