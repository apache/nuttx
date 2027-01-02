======
SYSLOG
======

Overview
========

.. image:: /os/drivers/special/image/syslog-overview.png

SYSLOG Interfaces
=================

Standard SYSLOG Interfaces
--------------------------

The NuttX SYSLOG is an architecture for getting debug and status
information from the system. The syslogging interfaces are defined
in the header file ``include/syslog.h``. The primary interface to
SYSLOG sub-system is the function ``syslog()`` and, to a lesser
extent, its companion ``vsyslog()``:

.. c::function:: int syslog(int priority, FAR const IPTR char *format, ...);

  Generates a log message. The
  priority argument is formed by ORing the facility and the level
  values (see ``include/syslog.h``). The remaining arguments are a
  format, as in ``printf()`` and any arguments to the format.

  The NuttX implementation does not support any special formatting
  characters beyond those supported by ``printf()``.

.. c::function:: void vsyslog(int priority, FAR const IPTR char *src, va_list ap);

  Performs the same task as :c:func:`syslog`
  with the difference that it takes a set of arguments which have
  been obtained using the ``stdarg`` variable argument list macros.

.. c::function:: int setlogmask(int mask);

  The additional setlogmask() interface can use use to filter SYSLOG output.
  This function sets the logmask and returns the previous mask.
  If the mask argument is zero, the current logmask is not modified.

  The SYSLOG priorities are: ``LOG_EMERG``, ``LOG_ALERT``, ``LOG_CRIT``,
  ``LOG_ERR``, ``LOG_WARNING``, ``LOG_NOTICE``, ``LOG_INFO``, and ``LOG_DEBUG``.
  The bit corresponding to a priority ``p`` is ``LOG_MASK(p)``; ``LOG_UPTO(p)``
  provides the mask of all priorities in the above list up to and including ``p``.

  Per *OpenGroup.org* "If the ``maskpri`` argument is 0,
  the current log mask is not modified." In this implementation,
  the value zero is permitted in order to disable all SYSLOG levels.

  .. note::
    REVISIT: Per POSIX the SYSLOG mask should be a per-process value but
    in NuttX, the scope of the mask is dependent on the nature of the build:

    -  *Flat Build*: There is one, global SYSLOG mask that controls
       all output.

    -  *Protected Build*: There are two SYSLOG masks. One within the
       kernel that controls only kernel output. And one in user-space
       that controls only user SYSLOG output.

    -  *Kernel Build*: The kernel build is compliant with the POSIX
       requirement: There will be one mask for for each user process,
       controlling the SYSLOG output only form that process. There
       will be a separate mask accessible only in the kernel code to
       control kernel SYSLOG output.

The above are all standard interfaces as defined at
`OpenGroup.org <http://pubs.opengroup.org/onlinepubs/009695399/functions/closelog.html>`__.
Those interfaces are available for use by application software.
The remaining interfaces discussed in this section are non-standard, OS-internal interfaces.

Early Syslog Interfaces
-----------------------

Provides a minimal SYSLOG output facility that can be used during the
very early boot phase or when the system is in a down state, before the
full SYSLOG subsystem or scheduler becomes available.

.. c::function:: void early_syslog(FAR const char *fmt, ...);

  See ``include/nuttx/syslog/syslog.h``.
  This function provides basic formatted output similar to printf(),
  and writes the resulting characters directly to the low-level output
  device via up_putc(). It is primarily intended for debugging or
  diagnostic messages in early system contexts, where interrupts may
  be disabled and locking mechanisms are not yet available.

  The function automatically appends a newline character ('\n') if
  the formatted message does not already end with one, ensuring proper
  alignment of log output in serial consoles or early boot traces.

Debug Interfaces
----------------

In NuttX, syslog output is really synonymous to debug output and,
therefore, the debugging interface macros defined in the header
file ``include/nuttx/debug.h`` are also syslogging interfaces. Those
macros are simply wrappers around ``syslog()``. The debugging
interfaces differ from the syslog interfaces in that:

  - They do not take a priority parameter; the priority is inherent
    in the debug macro name.

  - They decorate the output stream with information such as the
    file name

  - They can each be disabled via configuration options.

Each debug macro has a base name that represents the priority and
a prefix that represents the sub-system. Each macro is
individually initialized by both priority and sub-system. For
example, ``uerr()`` is the macro used for error level messages
from the USB subsystem and is enabled with
``CONFIG_DEBUG_USB_ERROR``.

The base debug macro names, their priority, and configuration
variable are summarized below:

-  ``info()``. The ``info()`` macro is the lowest priority
   (``LOG_INFO``) and is intended to provide general information
   about the flow of program execution so that you can get an
   overview of the behavior of the program. ``info()`` is often
   very chatty and voluminous and usually more information than
   you may want to see. The ``info()`` macro is controlled via
   CONFIG_DEBUG_subsystem_INFO

-  ``warn()``. The ``warn()`` macro has medium priority
   (``LOG_WARN``) and is controlled by
   ``CONFIG_DEBUG_subsystem_WARN``. The ``warn()`` is intended to
   note exceptional or unexpected conditions that might be
   potential errors or, perhaps, minor errors that easily
   recovered.

-  ``err()``. This is a high priority debug macro (``LOG_ERROR``)
   and controlled by ``CONFIG_DEBUG_subsystem_ERROR``. The
   ``err()`` is reserved to indicate important error conditions.

-  ``alert()``. The highest priority debug macro (``LOG_EMERG``)
   and is controlled by ``CONFIG_DEBUG_ALERT``. The ``alert()``
   macro is reserved for use solely by assertion and crash
   handling logic. It also differs from the other macros in that
   it cannot be enabled or disabled per subsystem.

SYSLOG Channels
===============

SYSLOG Channel Interfaces
-------------------------

In the NuttX SYSLOG implementation, the underlying device logic
the supports the SYSLOG output is referred to as a SYSLOG
*channel*. Each SYSLOG channel is represented by an interface
defined in ``include/nuttx/syslog/syslog.h``:

.. code-block:: c

  /* This structure provides the interface to a SYSLOG device */

  typedef CODE int (*syslog_putc_t)(int ch);
  typedef CODE int (*syslog_flush_t)(void);

  struct syslog_channel_s
  {
    /* I/O redirection methods */

    syslog_putc_t sc_putc;    /* Normal buffered output */
    syslog_putc_t sc_force;   /* Low-level output for interrupt handlers */
    syslog_flush_t sc_flush;  /* Flush buffered output (on crash) */

    /* Implementation specific logic may follow */
  };

The channel interface is instantiated by calling
:c:func:`syslog_channel_register()`.

.. c:function:: int syslog_channel_register(FAR syslog_channel_t *channel);

  Configure the SYSLOG function to use the provided
  channel to generate SYSLOG output.

  ``syslog_channel_register()`` is a non-standard, internal OS interface and
  is not available to applications. It may be called numerous times
  as necessary to change channel interfaces. By default, all system
  log output goes to console (``/dev/console``).

  :param channel: Describes the interface to the channel to be used.

  :return:
    Zero (OK)is returned on success. A negated errno value is
    returned on any failure.

SYSLOG Channel Initialization
-----------------------------

The initial, default SYSLOG channel is established with statically
initialized global variables so that some level of SYSLOG output
may be available immediately upon reset. This initialized data is
in the file ``drivers/syslog/syslog_channel.c``. The initial
SYSLOG capability is determined by the selected SYSLOG channel:

-  *In-Memory Buffer (RAMLOG)*. Full SYSLOG capability as
   available at reset.

-  *Serial Console*. If the serial implementation provides the
   low-level character output function ``up_putc()``, then that
   low level serial output is available as soon as the serial
   device has been configured.

-  For all other SYSLOG channels, all SYSLOG output goes to the
   bit- bucket until the SYSLOG channel device has been
   initialized.

The syslog channel device is initialized when the bring-up logic
calls :c:func:`syslog_initialize()`.

.. c:function:: int syslog_initialize(void)

  .. code-block:: c

    #include <nuttx/syslog/syslog.h>
    #ifndef CONFIG_ARCH_SYSLOG
    int syslog_initialize(void);
    #else
    #  define syslog_initialize()
    #endif

  One power up, the SYSLOG facility is non-existent
  or limited to very low-level output. This function is called later
  in the initialization sequence after full driver support has been
  initialized. It installs the configured SYSLOG drivers and enables
  full SYSLOG capability.

  This function performs these basic operations:

  -  Initialize the SYSLOG device

  -  Call :c:func:`syslog_channel` to begin using that device.

  -  If ``CONFIG_ARCH_SYSLOG`` is selected, then the
     architecture-specific logic will provide its own SYSLOG device
     initialize which must include as a minimum a call to
     :c:func:`syslog_channel` to use the device.

  :return:
    Zero (``OK``) is returned on success; a
    negated ``errno`` value is returned on any failure.

Different types of SYSLOG devices have different OS initialization
requirements. Some are available immediately at reset, some are
available after some basic OS initialization, and some only after
OS is fully initialized.

There are other types of SYSLOG channel devices that may require
even further initialization. For example, the file SYSLOG channel
(described below) cannot be initialized until the necessary file
systems have been mounted.

SYSLOG Channel Filtering
-----------------------------
If you enable the CONFIG_SYSLOG_IOCTL configuration, you can enable
syslog to open or close the specified channel at runtime.

You can control SYSLOG channels by using the ioctl command in NuttX
with either the SYSLOGIOC_GETCHANNELS or SYSLOGIOC_SETFILTER.

-  ``SYSLOGIOC_GETCHANNELS``. This command can get a list of all channels
-  ``SYSLOGIOC_SETFILTER``. This command enables/disables the specified channel.

In nsh, you can view/set the syslog channel status through the setlogmask command.

-  ``setlogmask list``. Print all channel status
-  ``setlogmask <enable/disable> <channel>``. Enable or disable the
   specified channel.

SYSLOG Channel Priorities
-------------------------

With ``CONFIG_SYSLOG_DROPMASK``, each channel can drop the messages of
some priorities. The field ``sc_dropmask`` of ``struct syslog_channel_s``
is an OR of ``LOG_MASK()`` values: the channel does not write the
messages of these priorities. Zero (the value of a channel that does not
set the field) means that the channel writes the messages of all
priorities.

``setlogmask()`` selects the messages for all channels. ``sc_dropmask``
selects them for one channel. For example, the console can show only
the urgent messages while the RAMLOG keeps all of them.

``CONFIG_SYSLOG_CONSOLE_LEVEL`` sets ``sc_dropmask`` of the console
channels (``CONFIG_SYSLOG_DEFAULT`` and ``CONFIG_SYSLOG_CONSOLE``).
These channels write only the messages of this priority and of the more
urgent priorities: 0 is ``LOG_EMERG``, 3 is ``LOG_ERR``, 7 is
``LOG_DEBUG``. With 7 (the default), the console writes all messages.
The assertion and crash reports use ``LOG_ALERT`` and ``LOG_EMERG``, so
a value of 1 or more keeps them on the console.

Output that does not come from ``syslog()`` has no priority, and all
channels write it. This output is:

-  ``syslog_write()`` (for example a write to ``/dev/log`` with
   ``CONFIG_SYSLOG_CHARDEV``, or the console output with
   ``CONFIG_CONSOLE_SYSLOG``).

-  The output that the interrupt buffer (``CONFIG_SYSLOG_INTBUFFER``)
   saved. With the interrupt buffer, the messages from interrupt
   handlers lose their priority.

Kernel code that writes the text of a message with ``syslog_write()``
can call ``syslog_write_priority()`` instead, to give its priority.

Per-Tag Filtering
-----------------

Besides the single system-wide mask, SYSLOG can filter each subsystem
independently.  A subsystem tag (``NXTAG_*`` from ``<nuttx/tag.h>``) is
packed into the upper byte of the ``priority`` argument, so the existing
``syslog()``/``vsyslog()`` signatures carry it without new interfaces:

-  ``LOG_TAGPRI(tag, pri)`` packs a tag and a priority into one value.
-  ``LOG_GETTAG(value)`` and ``LOG_GETPRI(value)`` extract them back.

The subsystem debug macros bind their tag automatically, so existing
callers do not change: ``merr()`` logs under ``NXTAG_MM``, ``nerr()``
under ``NXTAG_NET``, and so on.  A message is printed only when both the
global mask slot (``NXTAG_GLOBAL``) and the message's per-tag slot allow
its level.  The global mask is therefore a ceiling: lowering it
suppresses every subsystem, while a per-tag mask can only further
restrict its own subsystem.  Messages whose tag is out of range fall
back to the global slot.

The masks live in ``g_syslog_mask[]``, one ``uint8_t`` slot per tag,
each an OR of ``LOG_MASK()`` values.  Every slot starts at
``CONFIG_SYSLOG_DEFAULT_MASK``.

Interrupt Level SYSLOG Output
-----------------------------

As a general statement, SYSLOG output only supports *normal*
output from NuttX tasks. However, for debugging purposes, it is
also useful to get SYSLOG output from interrupt level logic. In an
embedded system, that is often where the most critical operations
are performed.

There are three conditions under which SYSLOG output generated
from interrupt level processing can a included the SYSLOG output
stream:

  #. **Low-Level Serial Output**. If you are using the "default" SYSLOG
     channel (``CONFIG_SYSLOG_DEFAULT``) and if the underlying
     architecture supports the low-level ``up_putc()``
     interface(\ ``CONFIG_ARCH_LOWPUTC``), then the SYSLOG logic
     will direct the output to ``up_putc()`` which is capable of
     generating the serial output within the context of an interrupt
     handler.

     There are a few issues in doing this however:

     -  ``up_putc()`` is able to generate debug output in any
        context because it disables serial interrupts and polls the
        hardware directly. These polls may take many milliseconds
        and during that time, all interrupts are disable within the
        interrupt handler. This, of course, interferes with the
        real-time behavior of the RTOS.

     -  The output generated by ``up_putc()`` is immediate and in
        real-time. The normal SYSLOG output, on the other hand, is
        buffered in the serial driver and may be delayed with
        respect to the immediate output by many lines. Therefore,
        the interrupt level SYSLOG output provided through
        ``up_putc()`` is grossly out of synchronization with other
        debug output

  #. **In-Memory Buffering**. If the RAMLOG SYSLOG channel is
     supported, then all SYSLOG output is buffered in memory.
     Interrupt level SYSLOG output is no different than normal
     SYSLOG output in this case.

  #. **Serialization Buffer**. A final option is the use of an
     *interrupt buffer* to buffer the interrupt level SYSLOG output.
     In this case:

     -  SYSLOG output generated from interrupt level process in not
        sent to the SYSLOG channel immediately. Rather, it is
        buffered in the interrupt serialization buffer.

     -  Later, when the next normal syslog output is generated, it
        will first empty the content of the interrupt buffer to the
        SYSLOG device in the proper context. It will then be
        followed by the normal syslog output. In this case, the
        interrupt level SYSLOG output will interrupt the normal
        output stream and the interrupt level SYSLOG output will be
        inserted into the correct position in the SYSLOG output when
        the next normal SYSLOG output is generated.

The SYSLOG interrupt buffer is enabled with
``CONFIG_SYSLOG_INTBUFFER``. When the interrupt buffer is
enabled, you must also provide the size of the interrupt buffer
with ``CONFIG_SYSLOG_INTBUFSIZE``.

SYSLOG Channel Options
======================

SYSLOG Console Device
---------------------

The typical SYSLOG device is the system console. If you are using
a serial console, for example, then the SYSLOG output will appear
on that serial port.

This SYSLOG channel is automatically selected by
``syslog_initialize()`` in the LATE initialization phase based on
configuration options. The configuration options that affect this
channel selection include:

  -  ``CONFIG_DEV_CONSOLE``. This setting indicates that the system
     supports a console device, i.e., that the character device
     ``/dev/console`` exists.

  -  ``CONFIG_SERIAL_CONSOLE``. This configuration option is
     automatically selected when a UART or USART is configured as
     the system console. There is no user selection.

  -  ``CONFIG_SYSLOG_CONSOLE``. This configuration option is
     manually selected from the SYSLOG menu. This is the option that
     actually enables the SYSLOG console device. It depends on
     ``CONFIG_DEV_CONSOLE``.

  -  ``CONFIG_ARCH_LOWPUTC``. This is an indication from the
     architecture configuration that the platform supports the
     ``up_putc()`` interface. ``up_putc()`` is a very low level UART
     interface that can even be used from interrupt handling.

Interrupt level SYSLOG output will be lost unless: (1) the
interrupt buffer is enabled to support serialization, or (2) a
serial console is used and ``up_putc()`` is supported.

.. note::
  The console channel uses the fixed character device at
  ``/dev/console``. The console channel is not synonymous with
  ``stdout`` (or file descriptor 1). ``stdout`` is the current
  output from a task when, say, ``printf()`` if used. Initially,
  ``stdout`` does, indeed, use the ``/dev/console`` device. However,
  ``stdout`` may subsequently be redirected to some other device or
  file. This is always the case, for example, when a transient
  device is used for a console -- such as a USB console or a Telnet
  console. The SYSLOG channel is not redirected as ``stdout`` is;
  the SYSLOG channel will stayed fixed (unless it is explicitly
  changed via ``syslog_channel_register()``).

References: ``drivers/syslog/syslog_consolechannel.c`` and
``drivers/syslog/syslog_device.c``

SYSLOG Character Device
-----------------------

The system console device, ``/dev/console``, is a character driver
with some special properties. However, any character driver may be
used as the SYSLOG output channel. For example, suppose you have a
serial console on ``/dev/ttyS0`` and you want SYSLOG output on
``/dev/ttyS1``. Or suppose you support only a Telnet console but
want to capture debug output ``/dev/ttyS0``.

This SYSLOG device channel is selected with ``CONFIG_SYSLOG_CHAR``
and has no other dependencies. Differences from the SYSLOG console
channel include:

  -  ``CONFIG_SYSLOG_CHAR_DEVPATH``. This configuration option string
     must be set provide the full path to the character device to be
     used.

  -  The forced SYSLOG output always goes to the bit-bucket. This
     means that interrupt level SYSLOG output will be lost unless
     the interrupt buffer is enabled to support serialization.

References: ``drivers/syslog/syslog_devchannel.c`` and
``drivers/syslog/syslog_device.c``

SYSLOG File Device
------------------

Files can also be used as the sink for SYSLOG output. There is,
however, a very fundamental difference in using a file as opposed
the system console, a RAM buffer, or character device: You must
first mount the file system that supports the SYSLOG file. That
difference means that the file SYSLOG channel cannot be supported
during the boot-up phase but can be instantiated later when board
level logic configures the application environment, including
mounting of the file systems.

The interface ``syslog_file_channel()`` is used to configure the
SYSLOG file channel:

.. c:function:: FAR syslog_channel_t * \
                    syslog_file_channel(FAR const char *devpath);

  Configure to use a file in a mounted file system
  at ``devpath`` as the SYSLOG channel.

  This tiny function is simply a wrapper around
  ``syslog_dev_initialize()`` and ``syslog_channel_register()``. It calls
  ``syslog_dev_initialize()`` to configure the character file at
  ``devpath`` then calls ``syslog_channel_register()`` to use that device as
  the SYSLOG output channel.

  File SYSLOG channels differ from other SYSLOG channels in that
  they cannot be established until after fully booting and mounting
  the target file system. This function would need to be called from
  board-specific bring-up logic AFTER mounting the file system
  containing ``devpath``.

  SYSLOG data generated prior to calling ``syslog_file_channel()``
  will, of course, not be included in the file.

  NOTE interrupt level SYSLOG output will be lost in this case
  unless the interrupt buffer is used.

  :param devpath:
    The full path to the file to be used for SYSLOG
    output. This may be an existing file or not. If the file
    exists, ``syslog_file_channel()`` will append new SYSLOG data
    to the end of the file. If it does not, then
    ``syslog_file_channel()`` will create the file.

  :return:
    A pointer to the new syslog channel; ``NULL`` is returned
    on any failure.

  References: ``drivers/syslog/syslog_filechannel.c``,
  ``drivers/syslog/syslog_device.c``, and
  ``include/nuttx/syslog/syslog.h``.

SYSLOG ITM Device
-----------------

With ``CONFIG_SYSLOG_ITM``, SYSLOG output can go to a stimulus port of
the CoreSight Instrumentation Trace Macrocell (ITM).  It needs the
CoreSight ITM driver (``CONFIG_CORESIGHT_ITM``).

.. c:function:: int syslog_itm_init(void)

  Take a stimulus port of the registered ITM device and register it as
  a SYSLOG channel.  Board-specific bring-up logic calls it after the
  ITM device has been registered with ``itm_register()``.

  :return:
    Zero on success; ``-ENODEV`` if no ITM device is registered or no
    port can be allocated, or the negated errno value returned by
    ``syslog_channel_register()``.

  References: ``drivers/syslog/syslog_itmchannel.c`` and
  ``include/nuttx/syslog/syslog_itm.h``.

SYSLOG Network Device
---------------------

With ``CONFIG_SYSLOG_NETDEV``, SYSLOG output is sent to a remote host as
UDP datagrams through netpoll, see :doc:`/os/networking/syslog`.  The
network device named by ``CONFIG_SYSLOG_NETDEV_INTF`` (``eth0`` by
default) must be based on the :ref:`Netdev Lowerhalf <netdriver>`
interface, and ``CONFIG_NET_NETPOLL`` must be enabled.  The channel is
bound to the device when the interface is brought up and drops the
output written before that.  It counts against
``CONFIG_SYSLOG_MAX_CHANNELS``, which is 2 by default with this channel,
so the default channel can stay enabled.  The IOB debug output
(``CONFIG_DEBUG_IOB``) does not go through the SYSLOG channels when this
channel is enabled: it is written with ``lowsyslog()``, which needs
``up_lowputc()``.

- ``CONFIG_SYSLOG_NETDEV_IPADDR`` and ``CONFIG_SYSLOG_NETDEV_MAC``: the
  destination IP and MAC addresses, broadcast by default.
- ``CONFIG_SYSLOG_NETDEV_PORT``: the source and destination UDP port,
  6666 by default.
- ``CONFIG_SYSLOG_NETDEV_WORK_DELAY``: the longest time in milliseconds
  that the output waits in the high priority work queue before it is
  sent, 100 by default.  A SYSLOG flush, or a full packet, starts the
  work at once.  The work sends the packets with ``netdev_lock()``
  held, so a write never calls the driver and can come from any
  context.  Up to 2 full packets wait for the work; output that comes
  when they are full is dropped.

References: ``drivers/syslog/syslog_netdev.c`` and
``include/nuttx/syslog/syslog_netdev.h``.

SYSLOG RAMLOG Device
--------------------

The RAMLOG is a standalone feature that can be used to buffer any
character data in memory. There are, however, special
configurations that can be used to configure the RAMLOG as a
SYSLOG channel. The RAMLOG functionality is described in a more
general way in the following paragraphs.

RAM Logging Device
==================

The RAM logging driver is a driver that was intended to support
debugging output (SYSLOG) when the normal serial output is not
available. For example, if you are using a Telnet or USB serial
console, the debug output will get lost -- or worse. For example,
what if you want to debug the network over Telnet?
The RAM logging driver can also accept debug output data from
interrupt handler with no special serialization buffering. As an
added benefit, the RAM logging driver is much less invasive. Since
no actual I/O is performed with the debug output is generated, the
RAM logger tends to be much faster and will interfere much less
when used with time critical drivers.

The RAM logging driver is similar to a pipe in that it saves the
debugging output in a circular buffer in RAM. It differs from a
pipe in numerous details as needed to support logging.

This driver is built when ``CONFIG_RAMLOG`` is defined in the
NuttX configuration.

``dmesg`` command
-----------------

When the RAMLOG (with SYSLOG) is enabled, a new NuttShell (NSH)
command will appear: ``dmesg``. The ``dmesg`` command will dump
the contents of the circular buffer to the console. ``dmesg -c`` also
clears the buffer after the dump.

Clearing the RAMLOG
-------------------

The ``SYSLOGIOC_CLEAR`` ioctl command (``include/nuttx/syslog/syslog.h``)
empties the circular buffer for all readers; ``dmesg -c`` and ``dmesg -C``
use it.  ``fsync()`` does not clear the buffer, so neither does the
``sync()`` that runs before a restart or a power-off.  With
``CONFIG_RAMLOG_BUFFER_SECTION`` naming a section that is not initialized on
boot, the messages logged before a warm reset can still be read after it.

.. code-block:: c

   int fd = open(CONFIG_RAMLOG_DEVPATH, O_RDONLY);

   ioctl(fd, SYSLOGIOC_CLEAR, 0);
   close(fd);

Keeping old messages
--------------------

By default a full RAMLOG overwrites its oldest messages.
``CONFIG_RAMLOG_PRESERVE_SIZE`` selects the initial mode, and the
``SYSLOGIOC_SETPRESERVE`` ioctl command, whose argument takes the same
values, changes it at run time:

-  ``-1`` (default): new messages overwrite the oldest ones.
-  ``0``: a message that does not fit in the free space is dropped.
-  ``N`` greater than 0: up to ``N`` bytes of the messages already in the
   buffer are protected, and a message that would overwrite them is
   dropped.

In the last two modes a read frees the space it has consumed: the oldest
valid position of the buffer follows the reader, and the other readers
continue from there.

Dumping the RAMLOG on a panic
-----------------------------

With ``CONFIG_RAMLOG_DUMP_ON_PANIC`` the syslog RAMLOG is written to the
serial console with ``up_nputs()`` at the ``PANIC_KERNEL_FINAL`` stage of a
panic, between ``RAMLOG DUMP BEGIN`` and ``RAMLOG DUMP END`` markers.
``CONFIG_RAMLOG_DUMP_ON_PANIC_SIZE`` limits the dump to that many of the
newest bytes (0 dumps everything).  With ``CONFIG_BMP``,
``CONFIG_RAMLOG_DUMP_ON_PANIC_CPUID`` selects the CPU that dumps it (-1, the
default, lets every CPU dump it).

RAMLOG Configuration options
----------------------------

-  ``CONFIG_RAMLOG``: Enables the RAM logging feature

-  ``CONFIG_RAMLOG_SYSLOG``: Use the RAM logging device for the
   SYSLOG interface. If this feature is enabled, then all debug
   output will be re-directed to the circular buffer in RAM. This
   RAM log can be viewed from NSH using the ``dmesg`` command.
   NOTE: Unlike the limited, generic character driver SYSLOG
   device, the RAMLOG *can* be used to capture debug output from
   interrupt level handlers.

-  ``CONFIG_RAMLOG_BUFSIZE``: The size of the circular buffer to
   use. Default: 1024 bytes.

-  ``CONFIG_RAMLOG_DEVPATH``: The path of the RAMLOG SYSLOG device.
   Default: ``/dev/kmsg``.

-  ``CONFIG_RAMLOG_POLLTHRESHOLD``: ``poll()`` reports ``POLLIN`` when
   the buffer has more than this number of unread bytes. Default: 1.

-  ``CONFIG_RAMLOG_POLLTIMEOUT_MS``: If not 0, also notify the waiters
   of ``poll()`` after this time without new data. Default: 0.

The RAMLOG stores the text as it is written.  ``CONFIG_SYSLOG_CRLF``
converts linefeeds for all the SYSLOG channels.

RAMLOG Rate Limiting
--------------------

The RAMLOG SYSLOG channel supports rate limiting to prevent log flooding.
You can set or get the rate limit using the following IOCTLs:

- ``SYSLOGIOC_SETRATELIMIT``: Set the rate limit.
- ``SYSLOGIOC_GETRATELIMIT``: Get the current rate limit.

The argument is a pointer to:

.. code-block:: c

   struct syslog_ratelimit_s
   {
     unsigned int interval; /* The interval in seconds */
     unsigned int burst;    /* The max allowed log entries during interval */
   };

**Example (C code):**

.. code-block:: c

   struct syslog_ratelimit_s limit = { .interval = 1, .burst = 100 };
   ioctl(fd, SYSLOGIOC_SETRATELIMIT, (unsigned long)&limit);

**NSH Tool Example: setlograte**

You can implement a simple NSH command to control the RAMLOG rate limit at runtime, similar to setlogmask:

.. code-block:: c

   int cmd_setlograte(int argc, char **argv)
   {
     int fd;
     struct syslog_ratelimit_s limit;

     if (argc != 3)
       {
         printf("Usage: setlograte <interval_sec> <burst>\n");
         return -1;
       }

     limit.interval = atoi(argv[1]);
     limit.burst = atoi(argv[2]);

     fd = open("/dev/ramlog", O_RDWR);
     if (fd < 0)
       {
         printf("Failed to open /dev/ramlog\n");
         return -1;
       }

     if (ioctl(fd, SYSLOGIOC_SETRATELIMIT, (unsigned long)&limit) < 0)
       {
         printf("Failed to set rate limit\n");
         close(fd);
         return -1;
       }

     printf("Set RAMLOG rate limit: interval=%u sec, burst=%u\n", limit.interval, limit.burst);
     close(fd);
     return 0;
   }

This command allows you to set the maximum number of log entries (burst) allowed in a given interval (seconds) for the RAMLOG device at runtime.

Syslog Configuration Options
============================

Syslog functionality is fully controlled by Kconfig options, which are grouped
below by their functional role (matching the syslog system architecture). All
options are prefixed with ``CONFIG_SYSLOG_`` and follow NuttX's RTOS configuration
conventions.

Basic Debug Log Level Configuration
-----------------------------------
These options control the base debug assertion and log level filtering,
defining which severity levels of messages are captured by the syslog system.

- ``CONFIG_DEBUG_ASSERTIONS``: Enable the ``DEBUGASSERT()`` checks.
- ``CONFIG_DEBUG_ERROR``: Enable logging of error-level (``LOG_ERR``) messages.
- ``CONFIG_DEBUG_WARN``: Enable logging of warning-level (``LOG_WARNING``) messages.
- ``CONFIG_DEBUG_INFO``: Enable logging of info-level (``LOG_INFO``) messages.

Additionally, runtime log level filtering is supported via:
- ``CONFIG_SYSTEM_SETLOGMASK``: Enable the ``setlogmask(int mask)`` API, allowing dynamic adjustment of log levels at runtime.

Message Formatting Configuration
--------------------------------
These options define the metadata and visual formatting of syslog messages,
including timestamps, identifiers, and color coding.

Timestamp Configuration
-----------------------
- ``CONFIG_SYSLOG_TIMESTAMP``: Enable timestamp addition to all syslog messages.
- ``CONFIG_SYSLOG_TIMESTAMP_MS``:  Use millisecond (ms) precision in timestamps, replacing the default microsecond (µs) precision. (requires ``CONFIG_SYSLOG_TIMESTAMP``).
- ``CONFIG_SYSLOG_TIMESTAMP_REALTIME``: Use real-time clock (RTC) time for timestamps (requires ``CONFIG_SYSLOG_TIMESTAMP``).
- ``CONFIG_SYSLOG_TIMESTAMP_FORMATTED``: Enable custom formatted timestamps (requires ``CONFIG_SYSLOG_TIMESTAMP``).
- ``CONFIG_SYSLOG_TIMESTAMP_FORMAT``: Define custom timestamp format string (default: ``"%d/%m/%y %H:%M:%S"``, requires ``CONFIG_SYSLOG_TIMESTAMP_FORMATTED``).
- ``CONFIG_SYSLOG_TIMESTAMP_LOCALTIME``: Use local time (instead of UTC) for timestamps (requires ``CONFIG_SYSLOG_TIMESTAMP_REALTIME``).

Message Metadata & Prefix
-------------------------
- ``CONFIG_SYSLOG_PRIORITY``: Include message priority level in the syslog prefix.
- ``CONFIG_SYSLOG_PROCESS_NAME``: Include the process name in the syslog prefix.
- ``CONFIG_SYSLOG_PROCESSID``: Include the process ID (PID) in the syslog prefix.
- ``CONFIG_SYSLOG_PREFIX``: Enable custom prefix support for syslog messages.
- ``CONFIG_SYSLOG_PREFIX_STRING``: Define a static custom string to prepend to all syslog messages (requires ``CONFIG_SYSLOG_PREFIX``).

Visual Formatting
-----------------
- ``CONFIG_SYSLOG_COLOR_OUTPUT``: Enable ANSI color coding for syslog messages (differentiates log levels visually).

Core System & Buffer Configuration
----------------------------------
These options control the core syslog system infrastructure, including buffering
and low-level formatting dependencies.

- ``CONFIG_SYSLOG_BUFFER``: Enable a dedicated buffer for syslog messages to prevent loss.
- ``CONFIG_SYSLOG_INTBUFFER``: Enable an interrupt-safe buffer for syslog messages (critical for interrupt context logging).
- ``CONFIG_SYSLOG_CRLF``: Automatically convert line feeds (``\n``) to carriage return + line feed (``\r\n``) in output.
- ``lib_vsprintf``: (Implicit dependency) The syslog system relies on NuttX's ``lib_vsprintf`` for message formatting.

Output Channel Configuration
----------------------------
Syslog supports multiple output channels, with configuration options to enable
channels and their respective destinations. The maximum number of channels is
fixed at compile time.

Core Channel Settings
---------------------
- ``CONFIG_SYSLOG_MAX_CHANNELS``: Set the maximum number of syslog channels (default: 1 in the architecture, configurable per platform).
- ``CONFIG_SYSLOG_DEFAULT``: Enable the **default channel** (maps to UART output).
- ``CONFIG_SYSLOG_CRLF``: (Shared) Applies line ending conversion to all channel output.
- ``CONFIG_SYSLOG_DROPMASK``: Each channel can drop messages by priority (default: n). See `SYSLOG Channel Priorities`_.
- ``CONFIG_SYSLOG_CONSOLE_LEVEL``: The lowest message priority that the console channels write (default: 7, all messages). See `SYSLOG Channel Priorities`_.

Individual Channel & Destination Options
----------------------------------------
- ``CONFIG_RAMLOG_SYSLOG``: Enable the **ramlog channel** (outputs syslog messages to RAM for later retrieval).
- ``CONFIG_SYSLOG_RPMSG``: Enable the **rpmsg channel** (routes syslog messages over IPC via rpmsg).
- ``CONFIG_SYSLOG_FILE``: Enable the **dev channel** (supports output to character devices or regular files via a character driver).

Stdout Stream Integration
-------------------------
- ``stdout stream``: (Implicit) Syslog messages are forwarded to the standard ``stdout`` stream, which maps to ``/dev/console`` by default.

Driver Implementation
=====================

The syslog driver is implemented as a special character driver. It uses the
NuttX logging infrastructure to collect messages and route them to the
configured output channels. The driver supports:

- **Multiple Outputs**: Simultaneous logging to UART, RAM, IPC, files, and ``/dev/console``.
- **Interrupt Safety**: Via ``CONFIG_SYSLOG_INTBUFFER``, safe for logging from interrupt handlers.
- **Format Flexibility**: Configurable timestamps, prefixes, and color coding for readability.
- **POSIX Compatibility**: Aligns with POSIX syslog semantics while optimizing for embedded RTOS constraints.

API Reference
=============

The syslog driver provides an API compatible with the POSIX ``syslog()``
function, as well as NuttX-specific extensions for runtime configuration:

- ``void syslog(int priority, const char *format, ...)``: Log a message with a specified priority.
- ``int setlogmask(int mask)``: Set the log level mask (enabled if ``CONFIG_SYSTEM_SETLOGMASK`` is defined).
- ``void vsyslog(int priority, const char *format, va_list ap)``: Variadic version of ``syslog()`` for use in custom wrappers.

Usage Notes
===========

1. **Interrupt Context Logging**: Always enable ``CONFIG_SYSLOG_INTBUFFER`` if logging from interrupt handlers to avoid race conditions.
2. **RAM Log Usage**: The RAM log (``CONFIG_RAMLOG_SYSLOG``) is useful for systems without persistent storage; retrieve logs via the ramlog driver.
3. **rpmsg Logging**: When using ``CONFIG_SYSLOG_RPMSG``, ensure the rpmsg subsystem is properly configured for inter-processor communication.
4. **Timestamps**: For accurate real-time timestamps, enable an RTC driver and ``CONFIG_SYSLOG_TIMESTAMP_REALTIME``.
5. **Color Output**: Disable ``CONFIG_SYSLOG_COLOR_OUTPUT`` if logging to non-ANSI terminals (e.g., raw UART terminals without color support).

SYSLOG Protocol (RFC 5424)
==========================

`RFC 5424 <https://www.rfc-editor.org/rfc/rfc5424>`_ is a protocol defined for
syslog messages which makes provisions to have logs created by "originators" to
be saved on "collectors" (log servers).

NuttX is capable of generating RFC 5424 compatible ``syslog`` entries with the
option ``CONFIG_SYSLOG_RFC5424``. Not all features of RFC 5424 are currently
implemented, such as the ``HOSTNAME`` field or ``MSGID`` fields. However, the
majority of the RFC 5424 functionality is in place and allows for a NuttX device
to become a RFC 5424 originator.

Syslog over the network
-----------------------

Using RFC 5424, network capable NuttX devices can become originators and
transmit ``syslog`` entries to a collector (log server). This is currently
possible using the basic UDP implementation with
:doc:`/applications/system/syslogd/index`.

If using ``syslogd``, it is recommended to use the ``RAMLOG`` device as the
syslog sink. This allows very fast recording of logs, which unlocks the
ability to record logs from interrupt contexts or time-sensitive code. The
``syslogd`` daemon can then transmit these later from user space. As stated
in :doc:`the syslogd documentation </applications/system/syslogd/index>`, it is
recommended to configure ``RAMLOG`` in blocking mode.

Once messages are set up for transmission with ``syslogd``, you can consume them
on another network capable host device using one of the RFC 5424 compatible log
servers. You're even able to use `WireShark <https://www.wireshark.org/>`_ to
view and parse ``syslog`` entries in your packet captures.
