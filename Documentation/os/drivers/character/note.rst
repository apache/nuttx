=====================
Note Driver Interface
=====================

Note driver is the interface to access the instrumentation data.
Each note driver registers its own device node at ``/dev/note/<driver_name>``.
For example:

- ``/dev/note/ram`` - RAM note driver
- ``/dev/note/log`` - Log note driver
- ``/dev/note/rpmsg`` - RPMSG note driver

Each device node supports ioctl commands to control its own instrumentation filter.

.. _noteram:

Note Device (``/dev/note/<driver_name>``)
=========================================

  ``/dev/note/<driver_name>`` is the device to access instrumentation data and control filters.
  Each note driver registers its own device node with its driver name.

Common Header Files
-------------------

  The header file ``include/nuttx/note/note_driver.h`` provides the common interface definitions.

Common Data Structures
----------------------

.. c:struct:: note_filter_mode_s

  .. code-block:: c

    struct note_filter_mode_s
    {
      uint64_t type_mask;         /* Filter mode type mask */
    #ifdef CONFIG_SMP
      cpu_set_t cpuset;           /* The set of monitored CPUs */
    #endif
    };

  - ``type_mask`` : Filter mode type mask, one bit for each note type of ``enum note_type_e``.
    If a bit is set, the notes of the corresponding type are not recorded.
    The following helper macros are available:

    .. c:macro:: NOTE_FILTER_TYPEMASK_SET(type, s)

      Set note type `type` as masked. `s` specifies the variable of `struct note_filter_mode_s`

    .. c:macro:: NOTE_FILTER_TYPEMASK_CLR(type, s)

      Set note type `type` as unmasked.

    .. c:macro:: NOTE_FILTER_TYPEMASK_ISSET(type, s)

      Check whether note type `type` is masked or not. True if masked.

    .. c:macro:: NOTE_FILTER_TYPEMASK_ZERO(s)

      Clear all masks.

  - ``cpuset`` : (SMP only) Monitor only CPUs in the bitset. Bit 0=CPU0, Bit1=CPU1, etc.

.. c:struct:: note_filter_syscall_s

  .. code-block:: c

    struct note_filter_syscall_s
    {
      uint8_t syscall_mask[];
    };

  - ``syscall_mask`` : A bitmap array of the syscall filter. If a bit is set, the corresponding syscall is not recorded.
    The following helper macros are available:

    .. c:macro:: NOTE_FILTER_SYSCALLMASK_SET(nr, s)

      Set syscall number `nr` as masked. `s` specifies the variable of `struct note_filter_syscall_s`

    .. c:macro:: NOTE_FILTER_SYSCALLMASK_CLR(nr, s)

      Set syscall number `nr` as unmasked.

    .. c:macro:: NOTE_FILTER_SYSCALLMASK_ISSET(nr, s)

      Check whether syscall number `nr` is masked or not. True if masked.

    .. c:macro:: NOTE_FILTER_SYSCALLMASK_ZERO(s)

      Clear all masks.

.. c:struct:: note_filter_irq_s

  .. code-block:: c

    struct note_filter_irq_s
    {
      uint8_t irq_mask[];
    };

  - ``irq_mask`` : A bitmap array of the IRQ filter. If a bit is set, the corresponding IRQ is not recorded.
    The following helper macros are available:

    .. c:macro:: NOTE_FILTER_IRQMASK_SET(nr, s)

      Set IRQ number `nr` as masked. `s` specifies the variable of `struct note_filter_irq_s`

    .. c:macro:: NOTE_FILTER_IRQMASK_CLR(nr, s)

      Set IRQ number `nr` as unmasked.

    .. c:macro:: NOTE_FILTER_IRQMASK_ISSET(nr, s)

      Check whether IRQ number `nr` is masked or not. True if masked.

    .. c:macro:: NOTE_FILTER_IRQMASK_ZERO(s)

      Clear all masks.

.. c:struct:: note_filter_tag_s

  .. code-block:: c

    struct note_filter_tag_s
    {
      uint8_t tag_mask[];
    };

  - ``tag_mask`` : A bitmap array of the tag filter. If a bit is set, the corresponding tag is not recorded.
    The following helper macros are available:

    .. c:macro:: NOTE_FILTER_TAGMASK_SET(nr, s)

      Set tag number `nr` as masked.

    .. c:macro:: NOTE_FILTER_TAGMASK_CLR(nr, s)

      Set tag number `nr` as unmasked.

    .. c:macro:: NOTE_FILTER_TAGMASK_ISSET(nr, s)

      Check whether tag number `nr` is masked or not. True if masked.

    .. c:macro:: NOTE_FILTER_TAGMASK_ZERO(s)

      Clear all masks.

.. c:struct:: note_filter_level_s

  .. code-block:: c

    struct note_filter_level_s
    {
      uint8_t level;
    };

  - ``level`` : The highest syslog priority (``LOG_EMERG`` 0 to ``LOG_DEBUG`` 7) of the dump notes
    that the driver records. With ``CONFIG_SCHED_INSTRUMENTATION_FILTER``, dump notes with a higher
    value are not recorded. The default is ``CONFIG_DRIVERS_NOTE_DEFAULT_LEVEL``.

Common Ioctls
-------------

  The following ioctl commands are supported by all note driver device nodes
  when ``CONFIG_SCHED_INSTRUMENTATION_FILTER`` is enabled. Without it the nodes
  exist too, but only provide the operations of their driver.

.. c:macro:: NOTE_GETFILTER

  Get note filter mode for this driver

  :argument: A writable pointer to :c:struct:`note_filter_mode_s`

  :return: If success, 0 (``OK``) is returned and current note filter mode is stored into the given pointer.
    If failed, a negated ``errno`` is returned.

.. c:macro:: NOTE_SETFILTER

  Set note filter mode for this driver

  :argument: A read-only pointer to :c:struct:`note_filter_mode_s`

  :return: If success, 0 (``OK``) is returned and the given filter mode is set as the current settings.
    If failed, a negated ``errno`` is returned.

.. c:macro:: NOTE_GETSYSCALLFILTER

  Get syscall filter setting for this driver

  :argument: A writable pointer to :c:struct:`note_filter_syscall_s`

  :return: If success, 0 (``OK``) is returned and current syscall filter mode is stored into the given pointer.
    If failed, a negated ``errno`` is returned.

.. c:macro:: NOTE_SETSYSCALLFILTER

  Set syscall filter setting for this driver

  :argument: A read-only pointer to :c:struct:`note_filter_syscall_s`

  :return: If success, 0 (``OK``) is returned and the given syscall filter mode is set as the current settings.
    If failed, a negated ``errno`` is returned.

.. c:macro:: NOTE_GETIRQFILTER

  Get IRQ filter setting for this driver

  :argument: A writable pointer to :c:struct:`note_filter_irq_s`

  :return: If success, 0 (``OK``) is returned and current IRQ filter mode is stored into the given pointer.
    If failed, a negated ``errno`` is returned.

.. c:macro:: NOTE_SETIRQFILTER

  Set IRQ filter setting for this driver

  :argument: A read-only pointer to :c:struct:`note_filter_irq_s`

  :return: If success, 0 (``OK``) is returned and the given IRQ filter mode is set as the current settings.
    If failed, a negated ``errno`` is returned.

.. c:macro:: NOTE_GETTAGFILTER

  Get tag filter setting for this driver

  :argument: A writable pointer to :c:struct:`note_filter_tag_s`

  :return: If success, 0 (``OK``) is returned and current tag filter mode is stored into the given pointer.
    If failed, a negated ``errno`` is returned.

.. c:macro:: NOTE_SETTAGFILTER

  Set tag filter setting for this driver

  :argument: A read-only pointer to :c:struct:`note_filter_tag_s`

  :return: If success, 0 (``OK``) is returned and the given tag filter mode is set as the current settings.
    If failed, a negated ``errno`` is returned.

.. c:macro:: NOTE_GETLEVEL

  Get the level of the dump notes that this driver records
  (``CONFIG_SCHED_INSTRUMENTATION_DUMP`` only)

  :argument: A writable pointer to :c:struct:`note_filter_level_s`

  :return: If success, 0 (``OK``) is returned and the current level is stored into the given pointer.
    If failed, a negated ``errno`` is returned.

.. c:macro:: NOTE_SETLEVEL

  Set the level of the dump notes that this driver records
  (``CONFIG_SCHED_INSTRUMENTATION_DUMP`` only)

  :argument: A read-only pointer to :c:struct:`note_filter_level_s`

  :return: If success, 0 (``OK``) is returned and the given level is set as the current setting.
    If failed, a negated ``errno`` is returned.

Noteram Device (``/dev/note/ram``)
==================================

  ``/dev/note/ram`` is the RAM-based note driver device.
  In addition to common ioctls, it provides read function to get the trace data
  and additional ioctls to control the buffer mode.

  Each open file of the device reads from its own position in the buffer, so
  every reader gets all the notes. ``FIONREAD`` and ``PIPEIOC_POLLINTHRD`` apply
  to the file they are called on, and ``NOTE_CLEAR`` empties the buffer for all
  of them.

``/dev/note/ram`` Header Files
------------------------------

  The header file ``include/nuttx/note/noteram_driver.h`` provides the interface definitions of the device.

``/dev/note/ram`` Additional Ioctls
-----------------------------------

.. c:macro:: NOTE_CLEAR

  Clear all contents of the circular buffer

  :argument: Ignored

  :return: Always returns 0.

.. c:macro:: NOTE_GETMODE

  Get overwrite mode

  :argument: A writable pointer to ``unsigned int``.
    The overwrite mode takes one of the following values.

    .. c:macro:: NOTE_MODE_OVERWRITE_DISABLE

      Overwrite mode is disabled. When the buffer is full, accepting the data will be stopped.

    .. c:macro:: NOTE_MODE_OVERWRITE_ENABLE

      Overwrite mode is enabled.

    .. c:macro:: NOTE_MODE_OVERWRITE_OVERFLOW

      Overwrite mode is disabled and the buffer is already full.

  :return: If success, 0 (``OK``) is returned and current overwrite mode is stored into the given pointer.
           If failed, a negated ``errno`` is returned.

.. c:macro:: NOTE_SETMODE

  Set overwrite mode

  :argument: A read-only pointer to ``unsigned int``.

  :return: If success, 0 (``OK``) is returned and the given overwriter mode is set as the current settings.
    If failed, a negated ``errno`` is returned.

.. c:macro:: NOTE_GETREADMODE

  Get read mode (binary or text)

  :argument: A writable pointer to ``unsigned int``.

  :return: If success, 0 (``OK``) is returned and current read mode is stored into the given pointer.
           If failed, a negated ``errno`` is returned.

.. c:macro:: NOTE_SETREADMODE

  Set read mode (binary or text)

  :argument: The read mode itself as an ``unsigned int`` value, ``NOTE_MODE_READ_ASCII``
    or ``NOTE_MODE_READ_BINARY``, not a pointer to it.

  :return: If success, 0 (``OK``) is returned and the given read mode is set as the current settings.
    If failed, a negated ``errno`` is returned.

.. c:macro:: FIONREAD

  Get the number of bytes in the buffer that this file has not read yet

  :argument: A writable pointer to ``unsigned int`` to receive the number of unread bytes.

  :return: If success, 0 (``OK``) is returned and the number of unread bytes is stored into the given pointer.
    If failed, a negated ``errno`` is returned.

.. c:macro:: PIPEIOC_POLLINTHRD

  Set the poll threshold of this file for the POLLIN event

  :argument: An unsigned int value specifying the threshold in bytes. When the data that this file has not read yet is greater than or equal to this value, POLLIN will be notified.

  :return: If success, 0 (``OK``) is returned and the threshold is set. If failed, a negated ``errno`` is returned.

.. c:macro:: NOTE_GETRATELIMIT

  Get the rate limit of the buffer

  :argument: A writable pointer to ``struct note_ratelimit_s``: ``interval`` in seconds and ``burst``, the
    number of notes accepted within one interval. An ``interval`` of 0 means no limit.

  :return: If success, 0 (``OK``) is returned and the current rate limit is stored into the given pointer.
    If the argument is NULL, ``-EINVAL`` is returned.

.. c:macro:: NOTE_SETRATELIMIT

  Set the rate limit of the buffer. Notes beyond ``burst`` within one ``interval`` are dropped.

  :argument: A read-only pointer to ``struct note_ratelimit_s``.

  :return: If success, 0 (``OK``) is returned and the given rate limit is set.
    If the argument is NULL, ``-EINVAL`` is returned.

.. c:macro:: NOTE_GETFREQ

  Get the frequency of the counter that the note timestamps come from

  :argument: A writable pointer to ``unsigned long`` to receive the frequency in Hz.

  :return: Always returns 0 (``OK``).

.. c:macro:: PIPEIOC_GETSIZE

  Get the size of the buffer

  :argument: A writable pointer to ``unsigned int`` to receive the size of the buffer in bytes.

  :return: If success, 0 (``OK``) is returned and the size is stored into the given pointer.
    If the argument is NULL, ``-EINVAL`` is returned.

.. c:macro:: NOTE_CREATE

  Create another RAM note device, whose buffer is allocated from the kernel heap

  :argument: A read-only pointer to ``struct noteram_config_s``: ``devname``, the name of the
    device, which is registered as ``/dev/note/<devname>``; ``bufsize``, the size of its buffer
    in bytes; and ``overwrite``, whether the oldest notes are overwritten when the buffer is full.

  :return: If success, 0 (``OK``) is returned. If the argument or ``devname`` is NULL or
    ``bufsize`` is 0, ``-EINVAL`` is returned, and if the device cannot be created, ``-ENOMEM``.

.. c:macro:: NOTE_DESTROY

  Remove a RAM note device. Its memory is freed when its last open file is closed.

  :argument: A read-only pointer to the name of the device, as given to ``NOTE_CREATE``.

  :return: If success, 0 (``OK``) is returned. If the argument is NULL, the name contains a
    ``/`` or the device is not a RAM note device, ``-EINVAL`` is returned, and if the device
    cannot be opened, the negated ``errno`` of the open.
