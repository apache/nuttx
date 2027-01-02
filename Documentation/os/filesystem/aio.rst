========================
Asynchronous I/O support
========================

See ``include/aio.h``.  ``CONFIG_FS_AIO`` enables the POSIX asynchronous
I/O interfaces: ``aio_read()``, ``aio_write()``, ``aio_fsync()``,
``aio_cancel()``, ``aio_error()``, ``aio_return()``, ``aio_suspend()`` and
``lio_listio()``.  They work in the FLAT, PROTECTED and KERNEL builds.

The kernel does the I/O on the low priority work queue
(``CONFIG_SCHED_LPWORK``).  ``CONFIG_FS_NAIOC`` sets the number of
requests that can wait at the same time.  When a request is queued, the
kernel copies the request (``aio_fildes``, ``aio_buf``, ``aio_nbytes``,
``aio_offset`` and ``aio_sigevent``) into its own memory.  The kernel
writes only the result back into the ``struct aiocb``.  In the KERNEL
build, the work queue does the I/O in the address environment of the
process.

The completion signal (``SIGEV_SIGNAL``) has the code ``SI_ASYNCIO``.
``SIGEV_THREAD`` needs ``CONFIG_SIG_EVTHREAD``, which is not available in
the KERNEL build.  A request with a bad signal number fails with
``EINVAL``.

A request can fail before it is queued, for example with a bad file
descriptor.  ``aio_read()`` and ``aio_write()`` then return 0, the
request completes with the error (``aio_error()`` gives it) and the
notification of the request is sent.  ``lio_listio()`` submits each
request as ``aio_read()`` or ``aio_write()`` do.  With ``LIO_WAIT`` it
waits for all requests and returns -1 with ``errno`` set to ``EIO`` if
one or more requests failed.  With ``LIO_NOWAIT`` the list notification
comes when all requests are complete.

When a task exits, its queued requests are canceled without a
notification.  A request in progress completes first.
