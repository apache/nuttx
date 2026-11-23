===================
Pulsecount Drivers
===================

The pulsecount driver generates a finite pulse train and reports completion
after the requested number of pulses has been produced.  It is intended for
hardware that can generate pulse output with a fixed repetition count, often
using PWM/timer peripherals internally.

This interface is separate from the PWM driver.  PWM describes a continuous
periodic output using frequency and duty cycle.  Pulsecount describes a finite
waveform using explicit high time, low time, and pulse count.

Driver Model
============

The NuttX pulsecount driver is split into two parts:

#. An upper-half character driver that provides the common application
   interface.
#. A lower-half platform driver that programs the hardware timer/PWM
   peripheral and calls ``pulsecount_expired()`` when the finite pulse train
   completes.

Files supporting pulsecount can be found in the following locations:

- ``include/nuttx/timers/pulsecount.h`` - public interface and lower-half
  callbacks.
- ``drivers/timers/pulsecount.c`` - generic upper-half driver.
- ``arch/<architecture>/src/<chip>/*pulsecount*.c`` - platform lower-half
  drivers.

Application Interface
=====================

Applications use the pulsecount driver through a character device such as
``/dev/pulsecount0``.  Include the pulsecount header:

.. code-block:: c

   #include <nuttx/timers/pulsecount.h>

The driver is controlled through ``ioctl`` commands:

- ``PULSECOUNTIOC_SETCHARACTERISTICS``
- ``PULSECOUNTIOC_GETCHARACTERISTICS``
- ``PULSECOUNTIOC_START``
- ``PULSECOUNTIOC_STOP``
- ``PULSECOUNTIOC_GETSTATUS``

Pulse Characteristics
=====================

``PULSECOUNTIOC_SETCHARACTERISTICS`` takes a pointer to
``struct pulsecount_info_s``:

.. code-block:: c

   struct pulsecount_info_s
   {
     uint32_t high_ns;  /* Pulse high time in nanoseconds */
     uint32_t low_ns;   /* Pulse low time in nanoseconds */
     uint32_t count;    /* Number of pulses to generate */
   };

``high_ns`` and ``low_ns`` must both be non-zero.  Their sum is the pulse
period.  ``count`` is the number of complete high/low pulses to generate.

This API previously followed the PWM-style ``frequency`` plus ``duty``
model.  It now uses explicit high/low nanosecond timing because that is more
user-friendly for finite pulse trains: applications can describe the waveform
directly and do not need to convert timing requirements into fixed-point duty
cycle values.

The lower-half driver may quantize the requested timings to the nearest values
that the hardware timer can represent.  Very long periods or very short
pulses can be rejected if they are outside the timer's clock and counter
range.

Starting And Stopping
=====================

After setting the pulse characteristics, start the pulse train with
``PULSECOUNTIOC_START``.  By default, this call blocks until the requested
pulse count completes.  Open the device with ``O_NONBLOCK`` to start the
pulse train and return immediately.

``PULSECOUNTIOC_STOP`` stops pulse generation before the count completes.
A queued pulse train is dropped.
TODO: support cancelling a blocking ``PULSECOUNTIOC_START``.

Queueing Pulse Trains
=====================

A pulse train with a rate that changes, the ramp of a stepper motor for
example, is a sequence of trains with different timings that must follow
each other without a missing or an extra pulse.  A lower half that provides
the ``queue`` method supports this.  With such a lower half and the device
opened with ``O_NONBLOCK``:

- ``PULSECOUNTIOC_SETCHARACTERISTICS`` only stores the characteristics, it
  has no effect on a running pulse train.
- ``PULSECOUNTIOC_START`` while a pulse train is running queues the stored
  train.  It begins when the last pulse of the running train has completed.
- One train can be queued.  ``PULSECOUNTIOC_START`` fails with ``EAGAIN``
  while a train is queued, until that train has begun.
- ``poll()`` reports ``POLLOUT`` when ``PULSECOUNTIOC_START`` is accepted:
  no train is running, or one is running and none is queued.

.. code-block:: c

   fd = open("/dev/pulsecount0", O_RDONLY | O_NONBLOCK);

   for (i = 0; i < ntrains; i++)
     {
       ioctl(fd, PULSECOUNTIOC_SETCHARACTERISTICS,
             (unsigned long)((uintptr_t)&info[i]));

       while (ioctl(fd, PULSECOUNTIOC_START, 0) < 0 && errno == EAGAIN)
         {
           struct pollfd pfd;

           pfd.fd     = fd;
           pfd.events = POLLOUT;
           poll(&pfd, 1, -1);
         }
     }

The number of pulses is exact in every case.  Whether the pulse period is
unbroken where one train ends and the next begins depends on the lower half
and on when the train is queued: see the documentation of the lower half.
A train that is queued after the running one has completed is started as a
new train.

With a lower half that has no ``queue`` method,
``PULSECOUNTIOC_SETCHARACTERISTICS`` on a running pulse train applies the
new characteristics as that lower half implements it, and
``PULSECOUNTIOC_START`` does nothing while a train is running.

``PULSECOUNTIOC_GETSTATUS`` takes a pointer to
``struct pulsecount_status_s`` and tells whether pulse output is active and
whether a pulse train is queued:

.. code-block:: c

   struct pulsecount_status_s
   {
     bool started;  /* True: pulse output is active */
     bool queued;   /* True: a pulse train waits for the active one */
   };

STM32
-----

The STM32 lower half (advanced timers) generates a pulse as the low time
followed by the high time and leaves the output at its inactive level when
no pulse train runs.  The timer stops by hardware after the last pulse.

A queued train is handed over by the update event that ends the last pulse
of the running train: prescaler, period, compare value and repetition
counter are preloaded, the timer does not stop and the period is unbroken.
This needs an update interrupt before the end of the running train to
prepare it, with ``CONFIG_STM32_PULSECOUNT_GUARD_USEC`` to spare:

- the running train must be at least twice the guard time long, and the
  next one must be queued more than the guard time before its end;
- the queued train must be at least the guard time long.

Otherwise the timer stops after the running train and the queued one is
started by the interrupt handler: the low time of its first pulse is longer
by the interrupt latency.

Example
=======

The ``apps/examples/pulsecount`` example starts a finite pulse train from
NSH.  It can be built with ``CONFIG_EXAMPLES_PULSECOUNT`` and configured with
``CONFIG_EXAMPLES_PULSECOUNT_HIGH_NS``,
``CONFIG_EXAMPLES_PULSECOUNT_LOW_NS``, and
``CONFIG_EXAMPLES_PULSECOUNT_COUNT``.
