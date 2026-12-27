=====================
Serial Device Drivers
=====================

-  ``include/nuttx/serial/serial.h``. All structures and APIs
   needed to work with serial drivers are provided in this header
   file.

-  ``struct uart_ops_s``. Each serial device driver must
   implement an instance of ``struct uart_ops_s``. That structure
   defines a call table with the following methods:

-  ``int uart_register(FAR const char *path, FAR uart_dev_t *dev);``.
   A serial driver may register itself by calling
   ``uart_register()``, passing it the ``path`` where it will
   appear in the :ref:`pseudo file system <file_system_overview>` and it's
   initialized instance of ``struct uart_ops_s``. By convention,
   serial device drivers are registered at paths like
   ``/dev/ttyS0``, ``/dev/ttyS1``, etc. See the
   ``uart_register()`` implementation in ``drivers/serial.c``.

-  **TTY_LAUNCH** this depends on ``CONFIG_TTY_LAUNCH``, this feature
   allow user launch a new program with a special char input.

   e.g. use ctrl+R to start a nuttx shell.
   e.g. use ctrl+E to start user entry.

   You can use ``TTY_LAUNCH_CHAR`` to customize which special char.

   You can choose launch method:
   ``TTY_LAUNCH_ENTRY`` or ``TTY_LAUNCH_FILE``,
   If``TTY_LAUNCH_ENTRY`` you can set program entry by ``TTY_LAUNCH_ENTRYPOINT``.
   If``TTY_LAUNCH_FILE`` you can set file path by ``TTY_LAUNCH_FILEPATH``.

   Also, you can customize:
   ``TTY_LAUNCH_ARGS`` ``TTY_LAUNCH_PRIORITY`` ``TTY_LAUNCH_STACKSIZE``

-  **Job control / controlling terminal**. When ``CONFIG_TTY_SIGINT``
   or ``CONFIG_TTY_SIGTSTP`` is enabled, the TTY layer can generate
   ``SIGINT`` (Ctrl-C) and ``SIGTSTP`` (Ctrl-Z) for a foreground task.
   The driver keeps the ID of the foreground process group.  With
   ``CONFIG_SCHED_PROCESS_GROUPS``, each process of that process group
   gets the signal.  An ID that no process group has is a process ID:
   that process gets the signal.  NSH sets the ID with ``TIOCSCTTY``: the
   process group of the command or of the pipeline (``a | b``) that it
   runs in the foreground.
   Without the option, a process group is one process, and the process
   with that ID gets the signal.  The driver discards the character
   that sends the signal, so the task does not read it.

   The following terminal ``ioctl`` commands manage this ID:

   -  ``TIOCSCTTY`` makes the terminal the controlling terminal.  The
      ``arg`` is treated as a flag: a value of ``0`` selects the
      calling task (the POSIX convention used by, e.g., dropbear and
      socat), while a positive value is honored as the target PID (the
      NuttX convention used by NSH to register a foreground command it
      has just spawned).
   -  ``TIOCNOTTY`` gives up the controlling terminal.
   -  ``TIOCGPGRP`` / ``TIOCGSID`` return the foreground process group /
      session leader PID.
   -  ``TIOCSPGRP`` sets the foreground process group PID.  As
      ``tcsetpgrp()`` passes it, ``arg`` points to the PID (``pid_t *``);
      a ``NULL`` pointer or a PID that is not positive gives ``EINVAL``.

   The C library exposes these through ``tcgetpgrp()``, ``tcsetpgrp()``
   and ``tcgetsid()``.  With ``CONFIG_SCHED_PROCESS_GROUPS``, ``setpgid()``,
   ``getpgid()``, ``setsid()`` and ``getsid()`` keep the process groups
   and the sessions of POSIX, and ``kill(-pgrp, signo)`` and ``killpg()``
   send the signal to each process of the process group.  Without it, a
   process group is one process: ``setpgid()`` accepts only the process
   ID as the process group ID, and ``kill(-pgrp, signo)`` and
   ``killpg()`` send the signal to the process ``pgrp``.

-  **Window size**. With ``CONFIG_SERIAL_WINSIZE``, ``TIOCGWINSZ``
   returns the terminal size in a ``struct winsize`` and ``TIOCSWINSZ``
   sets it.  The size is 0 rows and 0 columns until a program sets it
   (for example ``openpty()`` or a remote login server).  A change of
   the size sends ``SIGWINCH`` to the foreground process group, as above,
   when ``CONFIG_TTY_SIGINT`` or ``CONFIG_TTY_SIGTSTP`` is enabled.  A
   pseudo-terminal keeps one size for the master and the slave; the signal
   goes to the foreground process group of the slave.  When
   ``CONFIG_SERIAL_WINSIZE`` is disabled (default on ``DEFAULT_SMALL``),
   these ioctl calls fail with ``ENOTTY`` (returning -1 and setting
   ``errno`` to ``ENOTTY``), saving Flash and per-device
   SRAM.

-  **Serial line break**. When ``CONFIG_SERIAL_BREAK`` is enabled
   (the default except for ``DEFAULT_SMALL``), ``TCSBRK`` and
   ``TCSBRKP`` (used by POSIX ``tcsendbreak()``) request a line
   break via the lower half driver's ``TIOCSBRK`` and ``TIOCCBRK``
   ioctls.  When disabled, the driver returns ``-ENOTTY`` (causing
   ``ioctl()`` and ``tcsendbreak()`` to return -1 with ``errno``
   set to ``ENOTTY``), reducing code size on memory-constrained
   targets.

-  **Poll waiters**. ``CONFIG_SERIAL_NPOLLWAITERS`` sets the maximum
   number of threads that can wait simultaneously for ``POLLIN`` or
   ``POLLOUT`` events on a serial device. The default is 2,
   reducing the ``struct uart_dev_s`` waiter array size and saving
   RAM across all platforms.

-  **User Access**. Serial drivers are, ultimately, normal
   `character drivers <#chardrivers>`__ and are accessed as other
   character drivers.

-  **Examples**: ``arch/arm/src/common/stm32/stm32_serial_m3m4_v1v2v3v4.c``,
   ``arch/arm/src/lpc214x/lpc214x_serial.c``,
   ``arch/z16/src/z16f/z16f_serial.c``, etc.

Serial Error Reporting
----------------------

It is possible to check if there are some frame, parity, overrun, break, or
other error using the ioctl TIOCGICOUNT just like on Linux.

Serial Debug Structure (TIOCSERGSTRUCT)
---------------------------------------

.. note::
   This is a **debug-only** ioctl. The internal structures it exposes are
   driver-specific, may change without notice, and must not be relied upon
   as a stable ABI.

The ``TIOCSERGSTRUCT`` ioctl allows a developer to retrieve a copy of the
serial driver's internal state structure for diagnostic and debugging purposes.
It is defined in ``include/nuttx/serial/tioctl.h``::

   #define TIOCSERGSTRUCT  _TIOC(0x0032)  /* Get device TTY structure */

Enabling ``TIOCSERGSTRUCT``
~~~~~~~~~~~~~~~~~~~~~~~~~~~

Support is controlled by the Kconfig option ``CONFIG_SERIAL_TIOCSERGSTRUCT``.
To enable it:

1. ``CONFIG_DEBUG_FEATURES`` must be enabled (the option depends on it).
2. Either ``CONFIG_MCU_SERIAL`` or ``CONFIG_16550_UART`` must be active (i.e.,
   the board must use an MCU serial driver or the generic 16550 UART driver).
3. The specific low-level serial driver for your hardware must implement the
   ``TIOCSERGSTRUCT`` case in its ``ioctl`` method. Most serial drivers in
   the tree already do (63+ drivers across ARM, ARM64, RISC-V, Xtensa, and
   MIPS architectures).

Via ``menuconfig``, navigate to:

.. code-block:: text

   Device Drivers  --->
     Serial Driver Support  --->
       [*] Support TIOCSERGSTRUCT

If the option is not visible, ensure that ``CONFIG_DEBUG_FEATURES`` is enabled
first.

How It Works
~~~~~~~~~~~~

Because the exact layout depends on the serial driver selected for your board,
there is no single portable structure definition. The caller must consult the
driver source for the struct definition and size the buffer accordingly.

If ``arg`` is ``NULL``, the ioctl returns ``-EINVAL``.

Example Usage
~~~~~~~~~~~~~

The following example shows how an application might use ``TIOCSERGSTRUCT``
with the 16550 UART driver to inspect internal state. Adapt the structure type
and header to match the serial driver used on your board.

.. code-block:: c

   #include <stdio.h>
   #include <fcntl.h>
   #include <unistd.h>
   #include <sys/ioctl.h>
   #include <nuttx/serial/tioctl.h>

   /* Include the driver-specific header for the struct definition.
    * This example uses the 16550 UART; replace with the header that
    * defines your board's serial driver state structure.
    */

   #include <nuttx/serial/uart_16550.h>

   int main(int argc, char *argv[])
   {
     struct u16550_s devstate;
     int fd;
     int ret;

     fd = open("/dev/ttyS0", O_RDONLY);
     if (fd < 0)
       {
         perror("open");
         return 1;
       }

     ret = ioctl(fd, TIOCSERGSTRUCT, (unsigned long)&devstate);
     if (ret < 0)
       {
         perror("ioctl TIOCSERGSTRUCT");
         close(fd);
         return 1;
       }

     /* Inspect driver-internal fields for debugging.  Field names
      * are specific to the driver; consult the driver source for
      * the struct definition.
      */

     printf("UART base address: 0x%08lx\n",
            (unsigned long)devstate.uartbase);

     close(fd);
     return 0;
   }

.. warning::
   The structure layout and field names are internal to each driver
   implementation and **may change between NuttX releases**. Use this ioctl
   for interactive debugging and diagnostics only — never in production
   application logic.

GSM 07.10 Multiplexer (GSMMUX)
------------------------------

``drivers/serial/uart_gsmmux.c`` runs several virtual serial ports over one
physical serial port, with the basic mode framing of GSM 07.10
(3GPP TS 27.010).  Each virtual port is a normal serial device, so it can be
used for a shell, a log or any other byte stream while the other ports keep
working.

NuttX is the responding side of the multiplexer:

-  The peer must open the control channel (DLCI 0) and each data channel with
   SABM.  NuttX answers SABM with UA and DISC with DM; it never sends SABM
   itself.
-  Data is carried in UIH frames.  Received UI frames are accepted as data
   too.
-  On the control channel only MSC is answered (it is sent back as
   received); the other control commands are ignored.
-  Only basic mode (frames delimited by ``0xF9``) is supported.

The physical port is opened, in raw mode, when the first virtual port is
opened, and closed when the last one is closed.

Configuration
~~~~~~~~~~~~~

``CONFIG_UART_GSMMUX`` enables the driver.  It selects
``CONFIG_SERIAL_TXDMA`` and ``CONFIG_SERIAL_RXDMA`` for the virtual ports.

-  ``CONFIG_UART_GSMMUX_DEVNAME``: the physical port, for example
   ``"/dev/ttyS1"``.
-  ``CONFIG_UART_GSMMUX_CONSOLE``, ``CONFIG_UART_GSMMUX_TTYGSM1`` to
   ``CONFIG_UART_GSMMUX_TTYGSM3``: the virtual ports to create.  They get
   DLCI 1, 2, ... in this order, counting only the enabled ones.  With
   ``CONFIG_UART_GSMMUX_CONSOLE`` the first channel is ``/dev/console`` and is
   also registered as ``/dev/ttyGSM0``; the board must then not register a
   console of its own on ``/dev/console``.
-  ``CONFIG_UART_GSMMUX_BUFFER_SIZE``: the largest payload of a frame, used
   for both directions (default 127).  Longer data is split into several
   frames; a received frame with a longer payload is dropped.
-  ``CONFIG_UART_GSMMUX_RXBUF_SIZE`` and ``CONFIG_UART_GSMMUX_TXBUF_SIZE``:
   the receive and transmit buffer of each virtual port.
-  ``CONFIG_UART_GSMMUX_DEBUG``: a bit mask of the messages to log:
   ``0x01`` errors, ``0x02`` warnings, ``0x04`` information, ``0x08`` frames
   and ``0x10`` payloads.

When one of the virtual ports is enabled, ``gsmmux_initialize()`` registers
them from the common driver initialization.  A board that needs another set
of ports can call ``gsmmux_register()`` from ``include/nuttx/serial/gsmmux.h``
with its own device list; the devices get DLCI 1, 2, ... in the order of the
list.

The peer can be any GSM 07.10 basic mode implementation that acts as the
initiator, for example the ``n_gsm`` line discipline of Linux configured as
initiator.

Example on the Simulator
~~~~~~~~~~~~~~~~~~~~~~~~

The simulator can expose a UART as a host pseudoterminal, which gives the
multiplexer a physical port to run on::

   CONFIG_SIM_UART_NUMBER=1
   CONFIG_SIM_UART_PTY=y
   CONFIG_UART_GSMMUX=y
   CONFIG_UART_GSMMUX_DEVNAME="/dev/ttySIM0"
   CONFIG_UART_GSMMUX_TTYGSM1=y

``/dev/ttyGSM1`` is then on DLCI 1.  The host pseudoterminal is created when
``/dev/ttySIM0`` is opened, that is when ``/dev/ttyGSM1`` is first opened, and
its path is printed at that time.
