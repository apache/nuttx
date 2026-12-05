===========
I2S Drivers
===========

I2S is a serial bus used to move digital audio between a chip and an audio
device such as a codec, microphone or amplifier. NuttX splits an I2S driver
into two halves: an *upper half* that applications use, and a *lower half*
that talks to the hardware. This page describes the interface between them.

Everything is defined in ``include/nuttx/audio/i2s.h``, which is available
when ``CONFIG_I2S`` is enabled. It contains:

#. The lower-half structures ``struct i2s_dev_s`` and ``struct i2s_ops_s``,
   used to write a hardware-specific I2S driver.
#. The ``I2S_*`` macros, used to set receive (RX) and transmit (TX)
   parameters, control the master clock, and start transfers.
#. The ``ioctl`` commands and ``i2schar_register()``, used for
   character-level access and testing.

Application Programming Interface
=================================

Include this header:

.. code-block:: c

  #include <nuttx/audio/i2s.h>

Interface Structures
--------------------

The interface uses two structures:

* ``struct i2s_ops_s`` is a table of function pointers (the "operations"):
  configure and receive, configure and send, master clock control, and
  ``i2s_ioctl``.
* ``struct i2s_dev_s`` represents one I2S device. Its only visible field is
  ``FAR const struct i2s_ops_s *ops``. A lower-half driver normally places
  ``struct i2s_dev_s`` as the **first member** of its own private structure.
  That allows casting between the two, and lets the driver keep its own
  hardware fields after it.

.. code-block:: c

  struct my_i2s_priv_s
  {
    struct i2s_dev_s dev;      /* Must be first: exposes the ops pointer */
    uint32_t sample_rate;
    uint8_t data_width;
    /* Additional hardware/DMA state */
  };

  static const struct i2s_ops_s g_my_i2s_ops =
  {
    .i2s_rxchannels       = my_i2s_rxchannels,
    .i2s_rxsamplerate     = my_i2s_rxsamplerate,
    .i2s_rxdatawidth      = my_i2s_rxdatawidth,
    .i2s_receive          = my_i2s_receive,
    .i2s_txchannels       = my_i2s_txchannels,
    .i2s_txsamplerate     = my_i2s_txsamplerate,
    .i2s_txdatawidth      = my_i2s_txdatawidth,
    .i2s_send             = my_i2s_send,
    .i2s_getmclkfrequency = my_i2s_getmclkfrequency,
    .i2s_setmclkfrequency = my_i2s_setmclkfrequency,
    .i2s_ioctl            = my_i2s_ioctl,
  };

The ``I2S_*`` Macros
--------------------

Callers pass a ``FAR struct i2s_dev_s *`` as the first argument (``d`` in
the table). Each macro looks up the matching function in ``dev->ops``. If
the driver left that function ``NULL``, the macro returns ``-ENOTTY``
("not supported").

.. list-table::
   :header-rows: 1
   :widths: 34 40 26

   * - Macro
     - Parameters
     - Returns
   * - ``I2S_RXCHANNELS(d, c)``
     - dev, channels (``uint8_t``)
     - channel count or ``-errno``
   * - ``I2S_RXSAMPLERATE(d, r)``
     - dev, rate in samples per second (``uint32_t``)
     - bitrate or ``-errno``
   * - ``I2S_RXDATAWIDTH(d, b)``
     - dev, width in bits (``int``)
     - bitrate or ``-errno``
   * - ``I2S_RECEIVE(d, b, c, a, t)``
     - dev, audio buffer, callback, callback argument, timeout in ticks
     - ``OK`` (queued) or ``-errno``
   * - ``I2S_TXCHANNELS(d, c)``
     - dev, channels (``uint8_t``)
     - channel count or ``-errno``
   * - ``I2S_TXSAMPLERATE(d, r)``
     - dev, rate in samples per second (``uint32_t``)
     - bitrate or ``-errno``
   * - ``I2S_TXDATAWIDTH(d, b)``
     - dev, width in bits (``int``)
     - bitrate or ``-errno``
   * - ``I2S_SEND(d, b, c, a, t)``
     - dev, audio buffer, callback, callback argument, timeout in ticks
     - ``OK`` (queued) or ``-errno``
   * - ``I2S_GETMCLKFREQUENCY(d)``
     - dev
     - master clock frequency or ``-ENOTTY``
   * - ``I2S_SETMCLKFREQUENCY(d, f)``
     - dev, frequency (``uint32_t``)
     - resulting master clock or ``-errno``
   * - ``I2S_IOCTL(d, c, a)``
     - dev, command (``int``), argument (``unsigned long``)
     - ``OK`` or ``-errno``

.. code-block:: c

  /* Each macro goes through dev->ops and returns -ENOTTY if it is NULL */
  int ret = I2S_TXCHANNELS(dev, 2);
  int32_t bitrate = I2S_TXSAMPLERATE(dev, 44100);

Asynchronous Transfers
----------------------

``I2S_SEND`` and ``I2S_RECEIVE`` take an audio buffer
(``FAR struct ap_buffer_s *apb``), a completion callback
(``i2s_callback_t``), an opaque ``arg`` passed back to the callback, and a
``timeout`` in system clock ticks (``0`` means no timeout).

* Both calls only **queue** the transfer and return immediately. A
  non-negative return means it was queued, not that it has finished.
* When the transfer finishes, the callback runs in a worker thread and
  receives the transfer ``result``.
* If the timeout expires before the DMA transfer completes, the transfer is
  canceled and ``-ETIMEDOUT`` is reported.

.. code-block:: c

  static void i2s_tx_done(FAR struct i2s_dev_s *dev,
                          FAR struct ap_buffer_s *apb,
                          FAR void *arg, int result)
  {
    /* Runs in a worker thread: check result, then free or reuse apb */
  }

  int ret = I2S_SEND(dev, apb, i2s_tx_done, arg, 0);

Master Clock Control
--------------------

``I2S_GETMCLKFREQUENCY`` and ``I2S_SETMCLKFREQUENCY`` read or set the
master clock (MCLK). Audio codecs often need the MCLK to be a fixed
multiple of the sample rate. A driver that does not implement these may set
the MCLK internally, not support it, or return ``-ENOTTY``.

``ioctl`` Commands
------------------

When ``CONFIG_I2S`` is enabled, these ``ioctl`` commands are available.

* For the **get** commands (``I2SIOC_G*``), ``arg`` is a pointer. The value
  is stored through that pointer, and ``ioctl()`` itself returns ``OK`` or a
  negated ``errno``.
* For the **set** commands (``I2SIOC_S*``), ``arg`` is the new value itself,
  not a pointer.

Common error codes:

* ``-ENOTTY``: the driver does not support this command.
* ``-EINVAL``: the value is invalid (for example, a bad channel count).
* ``-ENOSYS``: the value is valid but this hardware cannot do it.

.. c:macro:: I2SIOC_GRXDATAWIDTH

   Get the current RX data width in bits (typically ``8``, ``16`` or
   ``32``). ``arg`` is a pointer to ``uint32_t``.

   .. code-block:: c

      uint32_t width;
      int ret = ioctl(fd, I2SIOC_GRXDATAWIDTH,
                      (unsigned long)(uintptr_t)&width);

.. c:macro:: I2SIOC_GTXDATAWIDTH

   Get the current TX data width in bits. ``arg`` is a pointer to
   ``uint32_t``.

   .. code-block:: c

      uint32_t width;
      int ret = ioctl(fd, I2SIOC_GTXDATAWIDTH,
                      (unsigned long)(uintptr_t)&width);

.. c:macro:: I2SIOC_GRXCHANNELS

   Get the current RX channel count (typically ``1`` or ``2``). ``arg`` is a
   pointer to ``int``.

   .. code-block:: c

      int channels;
      int ret = ioctl(fd, I2SIOC_GRXCHANNELS,
                      (unsigned long)(uintptr_t)&channels);

.. c:macro:: I2SIOC_GTXCHANNELS

   Get the current TX channel count (typically ``1`` or ``2``). ``arg`` is a
   pointer to ``int``.

   .. code-block:: c

      int channels;
      int ret = ioctl(fd, I2SIOC_GTXCHANNELS,
                      (unsigned long)(uintptr_t)&channels);

.. c:macro:: I2SIOC_GRXSAMPLERATE

   Get the current RX sample rate in samples per second (for example
   ``44100``). ``arg`` is a pointer to ``uint32_t``.

   .. code-block:: c

      uint32_t rate;
      int ret = ioctl(fd, I2SIOC_GRXSAMPLERATE,
                      (unsigned long)(uintptr_t)&rate);

.. c:macro:: I2SIOC_GTXSAMPLERATE

   Get the current TX sample rate in samples per second. ``arg`` is a
   pointer to ``uint32_t``.

   .. code-block:: c

      uint32_t rate;
      int ret = ioctl(fd, I2SIOC_GTXSAMPLERATE,
                      (unsigned long)(uintptr_t)&rate);

.. c:macro:: I2SIOC_SRXDATAWIDTH

   Set the RX data width in bits (typically ``8``, ``16`` or ``32``).
   ``arg`` is the width. On success the driver returns the resulting bitrate
   (``sample_rate * data_width``) or ``0``, depending on the driver. On
   failure it returns ``-EINVAL``, ``-ENOSYS`` or ``-ENOTTY``.

   .. code-block:: c

      int ret = ioctl(fd, I2SIOC_SRXDATAWIDTH, (unsigned long)16);

.. c:macro:: I2SIOC_STXDATAWIDTH

   Set the TX data width in bits. Argument and return value are the same as
   for ``I2SIOC_SRXDATAWIDTH``.

   .. code-block:: c

      int ret = ioctl(fd, I2SIOC_STXDATAWIDTH, (unsigned long)16);

.. c:macro:: I2SIOC_SRXCHANNELS

   Set the RX channel count. ``arg`` must be ``1`` or ``2``. Returns the
   channel count that was set, or a negated ``errno`` (``-EINVAL`` for any
   other value, ``-ENOTTY`` if unsupported).

   .. code-block:: c

      int ret = ioctl(fd, I2SIOC_SRXCHANNELS, (unsigned long)2);

.. c:macro:: I2SIOC_STXCHANNELS

   Set the TX channel count. Argument and return value are the same as for
   ``I2SIOC_SRXCHANNELS``.

   .. code-block:: c

      int ret = ioctl(fd, I2SIOC_STXCHANNELS, (unsigned long)2);

.. c:macro:: I2SIOC_SRXSAMPLERATE

   Set the RX sample rate in Hz (typically at least ``8000``). Returns the
   resulting bitrate or ``0`` on success (depending on the driver), or a
   negated ``errno`` (``-EINVAL`` for a rate that is too low, ``-ENOTTY`` if
   unsupported).

   .. code-block:: c

      int ret = ioctl(fd, I2SIOC_SRXSAMPLERATE, (unsigned long)44100);

.. c:macro:: I2SIOC_STXSAMPLERATE

   Set the TX sample rate in Hz. Argument and return value are the same as
   for ``I2SIOC_SRXSAMPLERATE``.

   .. code-block:: c

      int ret = ioctl(fd, I2SIOC_STXSAMPLERATE, (unsigned long)44100);

Character Test Driver
=====================

``i2schar_register()`` registers a character driver at ``/dev/i2scharN``
(``N`` is the ``minor`` number) on top of a ``struct i2s_dev_s``:

.. code-block:: c

  int ret = i2schar_register(&priv->dev, 0);

It supports I2S transfers through ``read()`` and ``write()``. It exists to
test I2S hardware. It is not a full audio driver and is not suitable for
production use in its current form.

Hardware and Driver Caveats
===========================

* **Bitrate formula:** bitrate = ``sample_rate * data_width``.
* **RX/TX coupling:** some drivers tie RX and TX settings together, so
  changing one direction may change the other.
* **Frame-clock-driven rates:** setting the sample rate has no effect if the
  driver has no receiver/transmitter, or if the rate is set by the I2S frame
  clock.
* **Typical limits:** sample rates are usually at least ``8000`` Hz, and data
  widths are usually ``8``, ``16`` or ``32`` bits, depending on the hardware.

Configuration
=============

Enable ``CONFIG_I2S`` in ``Kconfig`` to build the I2S interface and the
definitions in ``include/nuttx/audio/i2s.h``.
