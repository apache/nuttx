=========
MMC5983MA
=========

Overview
========

The MEMSIC MMC5983MA is a 3-axis AMR magnetic sensor. It has:

* ±8 G full scale, 18-bit output, 0.4 mG total RMS noise;
* Heading accuracy of ±0.5 degree;
* Maximum output data rate of 1000 Hz;
* Low power consumption: 1 µA in power down;
* I2C slave, FAST mode (400 kHz);
* SPI interface option;
* Single supply of 2.8 V to 3.6 V;
* On-chip sensitivity compensation;
* On-chip temperature sensor.

The driver reads the sensor over 4-wire SPI. It is meant for fast, evenly
timed sampling, such as following the rotating stray field of a motor. The
sensor has no FIFO, so a kernel thread reads every sample as it completes:

* With an interrupt line, the sensor runs in continuous measurement mode, at
  up to 1000 Hz. Each measurement raises INT. The interrupt handler records
  the time and wakes the thread, which reads the sample.
* Without an interrupt line, the thread starts single measurements itself,
  one every two system ticks at most.

This driver uses the :doc:`uorb </os/drivers/special/sensors/sensors_uorb>`
interface. All page numbers below refer to the MEMSIC MMC5983MA datasheet,
Rev A.

uORB topic and units
====================

Registering the driver creates ``/dev/uorb/sensor_mag<n>``
(``struct sensor_mag``), where ``n`` is ``devno``:

* ``x``, ``y`` and ``z`` are in µT (1 G = 100 µT). The range is ±800 µT and
  1 LSB is 100 / 16384 µT, about 0.0061 µT (page 2).
* ``temperature`` is in degrees Celsius, in steps of 0.8 °C (page 13). The
  sensor cannot measure it together with the field, so the driver measures
  it once, each time sampling starts. If that measurement fails the first
  time, it is NAN, or ``b16MIN`` in ``CONFIG_SENSORS_USE_B16`` builds.
* ``timestamp`` is in microseconds. See `Timestamps and lost samples`_.
* ``status`` is always 0.

The sensor is idle while no one reads the topic. Sampling starts when the
first reader opens the topic and stops when the last one closes it. Each
start takes at least 10 ms: the driver waits for a measurement that may
still be in progress, sends a SET pulse and measures the temperature. SET
magnetizes the sensing elements again, which restores the sensor if a field
above 10 G disturbed it (page 2).

Sampling rate
=============

``SNIOC_SET_INTERVAL`` sets the sample period, in microseconds. The interval
is rounded as described below, and the upper half sends samples to a slower
reader at that reader's own interval. Changing the interval while sampling
restarts the sensor, as described above.

Until a reader sets an interval, the driver uses
``CONFIG_SENSORS_MMC5983MA_INTERVAL``, rounded the same way.

Interrupt mode
--------------

The driver selects the slowest rate of the continuous mode (page 15) whose
period is not longer than the requested interval, and the narrowest filter
that this rate allows, for the lowest noise (page 14):

================== ======= ========== ====== =========== ================
Requested interval Rate    Interval   Filter Measurement Measured on one
                           returned   (BW)   time        part
================== ======= ========== ====== =========== ================
below 5000 µs      1000 Hz 1000 µs    11     0.5 ms      1237 Hz
from 5000 µs       200 Hz  5000 µs    01     4 ms        216.5 Hz
from 10000 µs      100 Hz  10000 µs   00     8 ms        108.3 Hz
from 20000 µs      50 Hz   20000 µs   00     8 ms
from 50000 µs      20 Hz   50000 µs   00     8 ms
from 100000 µs     10 Hz   100000 µs  00     8 ms        10.8 Hz
from 1000000 µs    1 Hz    1000000 µs 00     8 ms
================== ======= ========== ====== =========== ================

.. warning::

   The rates of the continuous mode come from the oscillator of the sensor,
   which is not trimmed. The last column shows what one part gave. The
   interval returned is the nominal one: use the timestamps to know the real
   rate.

Polling mode
------------

The thread wakes once per period. On each wake-up it publishes the
measurement that it started on the previous one, and starts the next. The
requested interval is rounded up to whole system ticks, and is at least two
ticks: 20 ms (50 Hz) with the default tick of 10 ms. A shorter
``CONFIG_USEC_PER_TICK`` gives faster polling.

The driver uses the narrowest filter whose measurement fits in the period:
BW = 00 (8 ms) from 8 ms, 01 (4 ms) from 4 ms, 10 (2 ms) from 2 ms, and 11
below that. A measurement that is not complete when the thread wakes up is
dropped.

Interrupts
==========

The board gives an ``attach`` function to select the interrupt mode. The INT
pin is active high: the handler must run on its rising edge. The pin is high
impedance until the driver starts sampling, so the board must pull it down.

The handler only records the time and wakes the thread. The thread clears
the interrupt and reads the seven output bytes. If another measurement
completes during the read, the thread reads again, so that a sample always
goes with the time of its own interrupt.

The thread has about one sample period to read a sample: 1 ms at the
1000 Hz setting, and less if the sensor runs fast. A sample that is not read
in time is lost. Keep ``CONFIG_SENSORS_MMC5983MA_PRIORITY`` above the
readers of the topic and above other busy threads.

A timeout of two sample periods also wakes the thread, in case an edge is
missed.

Timestamps and lost samples
===========================

In interrupt mode the timestamp is the time of the interrupt, taken in the
handler. With ``CONFIG_ARCH_PERF_EVENTS``, and if the architecture provides
a performance counter, the driver takes it from that counter: the timestamps
start from the system time when sampling starts and then follow the counter.
Otherwise they come from ``sensor_get_timestamp()``, which usually has the
resolution of the system tick.

With the performance counter the driver also counts the lost samples, from
the gaps between timestamps. It compares each gap with the period that it
measures, not with the nominal one. The count restarts each time sampling
starts. It is only logged, at most once per second, and needs
``CONFIG_DEBUG_SENSORS_WARN``::

    WARNING: 3 samples lost

An application can find the lost samples the same way, from the timestamps.

In polling mode the timestamp is the system time at which the measurement
started. Lost samples are not counted.

SPI
===

The SPI mode is 3, with 8-bit words. The chip select is
``SPIDEV_MAGNETOMETER(devno)``, so the board's ``<chip>_spiNselect()``
function must handle that device ID.

Each sample takes 10 bytes on the bus, in two transfers: 80 kbit/s at
1000 Hz. The default clock is 4 MHz.

Configuration
=============

``CONFIG_SENSORS_MMC5983MA`` (default ``n``)
  Enable the driver. Selects ``CONFIG_SPI``.

``CONFIG_SENSORS_MMC5983MA_SPI_FREQUENCY`` (default ``4000000``)
  SPI clock in Hz, from 100 kHz to 10 MHz.

``CONFIG_SENSORS_MMC5983MA_INTERVAL`` (default ``10000``)
  Interval in microseconds used until a reader sets one, from 1000 to
  1000000. 10000 is 100 Hz.

``CONFIG_SENSORS_MMC5983MA_ORB_BUFSIZE`` (default ``256``)
  Samples in the uORB buffer, 32 bytes each with float data. It must cover
  the longest time that a reader takes to come back to the topic: 256
  samples is about a quarter of a second at 1000 Hz.

``CONFIG_SENSORS_MMC5983MA_PRIORITY`` (default ``200``)
  Priority of the thread. See `Interrupts`_.

``CONFIG_SENSORS_MMC5983MA_STACKSIZE`` (default ``2048``)
  Stack size of the thread.

``CONFIG_SENSORS_USE_B16`` makes the driver use fixed-point math, for MCUs
without an FPU.

Board integration
=================

.. code-block:: c

   #include <nuttx/sensors/mmc5983ma.h>

   typedef CODE int (*mmc5983ma_attach_t)(xcpt_t handler, FAR void *arg);

   struct mmc5983ma_config_s
   {
     mmc5983ma_attach_t attach;      /* Attach INT handler, NULL to poll */
   };

   int mmc5983ma_register(int devno, FAR struct spi_dev_s *spi,
                          FAR const struct mmc5983ma_config_s *config);

The driver does not keep ``config``, so the structure does not need to
outlive the call. Pass ``NULL``, or a ``NULL`` ``attach``, for polling.

At registration the driver resets the sensor and checks its product ID
(0x30). It returns ``-ENODEV`` if the ID is wrong and ``-EIO`` if the sensor
did not read its OTP memory. The ``attach`` function is called last, once
the driver is ready for interrupts.

On STM32, with the INT pin of the sensor on a GPIO defined as
``GPIO_MMC5983MA_INT``, an input with a pull-down:

.. code-block:: c

   static int board_mmc5983ma_attach(xcpt_t handler, FAR void *arg)
   {
     return stm32_gpiosetevent(GPIO_MMC5983MA_INT, true, false, false,
                               handler, arg);
   }

   static const struct mmc5983ma_config_s g_mmc5983ma_config =
   {
     .attach = board_mmc5983ma_attach,
   };

   ret = mmc5983ma_register(0, stm32_spibus_initialize(1),
                            &g_mmc5983ma_config);

Run-time control
================

The driver handles ``SNIOC_SET_INTERVAL`` as described above, and
``SNIOC_GET_INFO``, which returns:

* the name ``MMC5983MA`` and the vendor ``MEMSIC``;
* a range of 800 µT and a resolution of about 0.0061 µT;
* a supply current of 6.4 mA, the worst case, at 100 Hz with BW = 00;
* the shortest interval, 1000 µs or two system ticks when polling, and the
  longest, 1000000 µs.

.. code-block:: c

   #include <fcntl.h>
   #include <poll.h>
   #include <sys/ioctl.h>
   #include <nuttx/sensors/ioctl.h>
   #include <nuttx/uorb.h>

   static struct sensor_mag g_samples[32];

   int fd = open("/dev/uorb/sensor_mag0", O_RDONLY | O_NONBLOCK);

   ioctl(fd, SNIOC_SET_INTERVAL, 1000);  /* 1000 Hz setting */

   for (; ; )
     {
       struct pollfd pfd =
       {
         .fd     = fd,
         .events = POLLIN,
       };

       if (poll(&pfd, 1, -1) > 0)
         {
           ssize_t n = read(fd, g_samples, sizeof(g_samples));

           /* n / sizeof(struct sensor_mag) samples */
         }
     }

Testing
=======

``system/sensortest`` in nuttx-apps (``CONFIG_SYSTEM_SENSORTEST``) prints
the samples of the topic. For example, 10 samples at 100 Hz::

    nsh> sensortest -n 10 -i 10000 mag0

``-i`` sets the interval in microseconds. Printing is slower than the sensor
at its highest rates, so a long run loses samples: use it to check the
driver, not to record data.

Sensor behaviour not in the datasheet
=====================================

These were found in tests with one part, and the driver works around them:

* In SPI mode 3, the only one that the datasheet describes, the last byte
  written to a control register is also written to the register after it.
  The driver always writes Internal Control 0 to 3 in one transfer, so that
  the repeated byte is the 0x00 of Internal Control 3 and lands on an unused
  address.
* INT is only raised again once the host has both cleared ``Meas_M_Done``
  and read the output registers.
* Writing the control registers during a single measurement makes the first
  measurement after the next start wrong. The driver waits 8 ms before it
  writes them at each start.
* The measurement with BW = 11 took 570 µs, not 500 µs (page 14). The driver
  allows 600 µs.

Limitations
===========

* 4-wire SPI only. I2C is not supported.
* The driver sends one SET pulse at each start. The automatic and periodic
  SET of the sensor, and RESET, are not used: the offset of the sensor is
  not removed from the output.
* The temperature is only measured when sampling starts.
* No batching, self-test or calibration (``batch``, ``selftest``,
  ``calibrate`` and ``set_calibvalue`` are not implemented).
* The number of lost samples is only logged, and only with the performance
  counter.
