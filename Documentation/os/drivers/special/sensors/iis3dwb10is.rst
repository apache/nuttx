===========
IIS3DWB10IS
===========

Overview
========

The STMicroelectronics IIS3DWB10IS (IIS3DWB10ISTR on tape and reel) is a
3-axis digital vibration sensor for condition monitoring. It has:

* a ±50, ±100 or ±200 g range, with 20-bit output;
* output data rates (ODR) from 2.5 to 80 kHz;
* a typical bandwidth of 14.5 kHz on X and Y and 11.8 kHz on Z (Table 2);
* a noise density down to 35 µg/√Hz;
* a 2048-sample FIFO.

The driver reads the sensor over 4-wire SPI. It only reads the FIFO: a
kernel thread wakes on the FIFO watermark interrupt, or on a timer if the
board has no interrupt line. It then reads the FIFO in long SPI bursts and
publishes the samples in arrays. This keeps up with 80 kHz.

This driver uses the :doc:`uorb </os/drivers/special/sensors/sensors_uorb>`
interface. All table numbers below refer to the IIS3DWB10IS datasheet,
DS14585 Rev 1.

uORB topic and units
====================

Registering the driver creates ``/dev/uorb/sensor_accel<n>``
(``struct sensor_accel``), where ``n`` is ``devno``:

* ``x``, ``y`` and ``z`` are in m/s², converted with g = 9.80665 m/s².
* ``temperature`` is in degrees Celsius. The driver reads it from the output
  register about every 20 ms, so it does not use FIFO space. Until the first
  reading it is NAN, or ``INT32_MIN`` in ``CONFIG_SENSORS_USE_B16`` builds.
* ``timestamp`` is per sample. See `Timestamps`_.

The sensor is powered down while no one reads the topic. It starts when the
first reader opens the topic and stops when the last one closes it.

Output data rate and bandwidth
==============================

``SNIOC_SET_INTERVAL`` selects the slowest ODR that is at least as fast as
the requested interval. Intervals of 400 µs or more give 2.5 kHz, and
intervals below 12.5 µs give 80 kHz. The upper half sends samples to a
slower reader at that reader's own interval.

The interval returned for 80 kHz is 13 µs, because 12.5 µs is rounded up to
a whole µs. The sampling period is still 12.5 µs.

======= ======== ======== =============== ===========================
ODR     Period   Interval LPF1, automatic -3 dB X/Y, Z (Table 10)
======= ======== ======== =============== ===========================
80 kHz  12.5 µs  13 µs    20.0 kHz        17.48 kHz, 13.63 kHz
40 kHz  25 µs    25 µs    20.0 kHz        14.83 kHz, 12.59 kHz
20 kHz  50 µs    50 µs    17.2 kHz        8.65 kHz, 8.60 kHz
10 kHz  100 µs   100 µs   9.32 kHz        4.30 kHz, 4.32 kHz
5 kHz   200 µs   200 µs   4.55 kHz        2.14 kHz, 2.14 kHz
2.5 kHz 400 µs   400 µs   2.56 kHz        1.11 kHz, 1.11 kHz
======= ======== ======== =============== ===========================

The default ODR comes from Kconfig and is 40 kHz.

By default, the low-pass filter LPF1 follows the ODR (autoswitch,
Table 63). The board can choose a narrower LPF1 bandwidth. If a bandwidth
is wider than the current ODR supports, the driver uses the ODR's own
setting. Table 10 gives the resulting -3 dB cutoff of every combination.

The internal oscillator is trimmed to ±0.65 %. At registration the driver
reads the trim of the device, INTERNAL_FREQ_FINE, and uses the corrected
period for the timestamps.

FIFO, batching and interrupts
=============================

The FIFO runs in continuous mode and holds accelerometer samples only. The
watermark sets how many samples the driver reads on each wake-up:

* Without batching, the watermark is
  ``CONFIG_SENSORS_IIS3DWB10IS_FIFO_WATERMARK``.
* ``SNIOC_BATCH`` sets it to latency / period. It is never below the Kconfig
  value, and never above 1024 or half of
  ``CONFIG_SENSORS_IIS3DWB10IS_ORB_BUFSIZE``. The latency returned is the
  watermark times the period.

The driver has two modes:

Interrupt
  The board gives an ``attach`` function. The driver routes the FIFO
  watermark to INT1 or INT2. The pin is push-pull and stays active while
  the FIFO holds a watermark. The handler must run on the active edge,
  which is the rising edge unless ``int_active_low`` is set. After each
  edge the thread reads the FIFO until it is below the watermark, so that
  the next watermark raises a new edge. A timeout also wakes the thread,
  in case an edge is lost.

Polling
  ``attach`` is ``NULL``. The thread wakes every watermark period, rounded
  to system ticks, and at most once per tick. The FIFO holds 25.6 ms at
  80 kHz and 51.2 ms at 40 kHz, so the system tick must be well below
  that. Use interrupt mode at 40 and 80 kHz when you can.

If the FIFO overruns, the driver logs a warning at most once per second and
restarts the timestamps.

The thread pushes the samples into the uORB buffer, which holds
``CONFIG_SENSORS_IIS3DWB10IS_ORB_BUFSIZE`` samples: 2048 by default, as
many as the FIFO, or 51.2 ms at 40 kHz. Size it for two things:

* All the samples of one wake-up must fit. The readers have a lower
  priority than the thread, so the upper half overwrites the oldest samples
  before anyone reads them, and the driver logs a warning. In interrupt
  mode a wake-up reads about one watermark. In polling mode it can read two
  system ticks of samples: 1600 at 80 kHz with a 10 ms tick.
* The readers must keep up. Wait with ``poll()`` and read many samples in
  each ``read()``.

``SNIOC_FLUSH`` reads the FIFO and then reports
``SENSOR_EVENT_FLUSH_COMPLETE``.

Timestamps
==========

The driver does not store the sensor timestamp in the FIFO. It spaces the
timestamps of consecutive samples by the calibrated period. At each FIFO
read it compares them with ``sensor_get_timestamp()`` and the FIFO level,
and slowly steers them toward the system clock. So the spacing follows the
sample clock, and the drift against the system clock stays bounded. After
an overrun, a restart or a large error, the timestamps restart from the
clock.

Without ``CONFIG_ALARM_ARCH``, ``CONFIG_TIMER_ARCH`` or
``CONFIG_SCHED_TICKLESS``, ``sensor_get_timestamp()`` has the resolution
of the system tick. The spacing of the timestamps is still right, but
their absolute value is only as good as one tick.

SPI bandwidth
=============

Each FIFO sample is 10 bytes: a tag and three 24-bit words. The data alone
needs 3.2 Mbit/s at 40 kHz and 6.4 Mbit/s at 80 kHz. The default SPI clock
is 10 MHz. Use 20 MHz or more for 80 kHz. The sensor accepts up to 25 MHz.

The driver reads up to ``CONFIG_SENSORS_IIS3DWB10IS_BURST_SAMPLES``
samples (1280 bytes by default) in one ``SPI_RECVBLOCK()`` transfer. Enable
SPI DMA in the MCU driver (for example ``CONFIG_STM32_SPI1_DMA``), so that
the CPU does not spin during the transfer. Keep the bus free of slow
devices, or give the sensor its own bus.

Configuration
=============

``CONFIG_SENSORS_IIS3DWB10IS`` (default ``n``)
  Enable the driver. Selects ``CONFIG_SPI``.

``CONFIG_SENSORS_IIS3DWB10IS_SPI_FREQUENCY`` (default ``10000000``)
  SPI clock in Hz, from 1 to 25 MHz.

``CONFIG_SENSORS_IIS3DWB10IS_ODR_*`` (default ``40KHZ``)
  ODR used until an application sets an interval.

``CONFIG_SENSORS_IIS3DWB10IS_FIFO_WATERMARK`` (default ``64``)
  Samples per wake-up without batching, and the minimum with batching.
  64 samples is 1250 wake-ups per second at 80 kHz.

``CONFIG_SENSORS_IIS3DWB10IS_BURST_SAMPLES`` (default ``128``)
  Samples per SPI transfer. The driver uses 42 bytes of RAM per sample
  with float data.

``CONFIG_SENSORS_IIS3DWB10IS_ORB_BUFSIZE`` (default ``2048``)
  Samples in the uORB buffer, 36 bytes each with float data. See
  `FIFO, batching and interrupts`_ for its size.

``CONFIG_SENSORS_IIS3DWB10IS_PRIORITY`` (default ``200``)
  Priority of the thread. Keep it above the readers.

``CONFIG_SENSORS_IIS3DWB10IS_STACKSIZE`` (default ``2048``)
  Stack size of the thread.

``CONFIG_SENSORS_USE_B16`` makes the driver use fixed-point math, for MCUs
without an FPU.

Board integration
=================

.. code-block:: c

   #include <nuttx/sensors/iis3dwb10is.h>

   enum iis3dwb10is_int_e
   {
     IIS3DWB10IS_INT1 = 0,           /* INT1 pin (default) */
     IIS3DWB10IS_INT2 = 1            /* INT2 pin */
   };

   enum iis3dwb10is_fs_e
   {
     IIS3DWB10IS_FS_50G  = 0,        /* +/-50 g (default) */
     IIS3DWB10IS_FS_100G = 1,        /* +/-100 g */
     IIS3DWB10IS_FS_200G = 2         /* +/-200 g */
   };

   /* IIS3DWB10IS_LPF1_AUTO (default), or IIS3DWB10IS_LPF1_20000HZ down to
    * IIS3DWB10IS_LPF1_2560HZ (Table 63).
    */

   typedef CODE int (*iis3dwb10is_attach_t)(xcpt_t handler, FAR void *arg);

   struct iis3dwb10is_config_s
   {
     iis3dwb10is_attach_t attach;    /* Attach the INT handler, NULL to poll */
     uint8_t int_pin;                /* enum iis3dwb10is_int_e */
     bool    int_active_low;         /* INT pin active low */
     uint8_t fs;                     /* enum iis3dwb10is_fs_e */
     uint8_t lpf1;                   /* enum iis3dwb10is_lpf1_e */
   };

   int iis3dwb10is_register(int devno, FAR struct spi_dev_s *spi,
                            FAR const struct iis3dwb10is_config_s *config);

The driver copies ``*config``, so the structure does not need to outlive
the call. Pass ``NULL`` for polling, ±50 g and LPF1 following the ODR. An
invalid value returns ``-EINVAL`` and registers nothing.

At registration the driver checks WHO_AM_I (0x50) and resets the device. It
then disables I3C, configures the device and leaves it powered down. The
``attach`` function is called last, once the driver is ready for
interrupts.

The chip select is ``SPIDEV_ACCELEROMETER(devno)``, so the board's
``<chip>_spiNselect()`` function must handle that device ID. The SPI mode
is 3.

On STM32, with the INT1 pin of the sensor on a GPIO defined as
``GPIO_IIS3DWB10IS_INT1``:

.. code-block:: c

   static int board_iis3dwb10is_attach(xcpt_t handler, FAR void *arg)
   {
     return stm32_gpiosetevent(GPIO_IIS3DWB10IS_INT1, true, false, false,
                               handler, arg);
   }

   static const struct iis3dwb10is_config_s g_iis3dwb10is_config =
   {
     .attach  = board_iis3dwb10is_attach,
     .int_pin = IIS3DWB10IS_INT1,
     .fs      = IIS3DWB10IS_FS_100G,
     .lpf1    = IIS3DWB10IS_LPF1_AUTO,
   };

   ret = iis3dwb10is_register(0, stm32_spibus_initialize(1),
                              &g_iis3dwb10is_config);

The ``weact-stm32h743:iis3dwb10is`` configuration is a ready-to-use
example, with the wiring in its board documentation.

Run-time control
================

The upper half handles ``SNIOC_SET_INTERVAL``, ``SNIOC_BATCH``,
``SNIOC_FLUSH``, ``SNIOC_SELFTEST`` and ``SNIOC_GET_INFO`` as described
above. The driver also handles:

====================== ==================== ===========================
Command                Argument             Behaviour
====================== ==================== ===========================
``SNIOC_SETFULLSCALE`` Full scale in g, by  Set ±50, ±100 or ±200 g.
                       value: 50, 100 or    The FIFO restarts if the
                       200                  sensor is running.
                                            ``-EINVAL`` for other
                                            values
``SNIOC_WHO_AM_I``     ``uint8_t *``        Returns WHO_AM_I (0x50)
====================== ==================== ===========================

``SNIOC_GET_INFO`` returns the range and resolution of the current full
scale, 1 LSB being full scale / 2^19 (0.095 mg at ±50 g, Table 2). It also
returns 13 µs and 400 µs as the shortest and longest intervals, and 2048
as the FIFO size.

.. code-block:: c

   #include <fcntl.h>
   #include <poll.h>
   #include <sys/ioctl.h>
   #include <nuttx/sensors/ioctl.h>
   #include <nuttx/uorb.h>

   static struct sensor_accel g_samples[256];

   int fd = open("/dev/uorb/sensor_accel0", O_RDONLY | O_NONBLOCK);

   ioctl(fd, SNIOC_SETFULLSCALE, 100);  /* +/-100 g */
   ioctl(fd, SNIOC_SET_INTERVAL, 13);   /* 80 kHz */
   ioctl(fd, SNIOC_BATCH, 5000);        /* Wake up every 5 ms */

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

           /* n / sizeof(struct sensor_accel) samples */
         }
     }

Self-test
=========

``SNIOC_SELFTEST`` runs the self-test of the sensor with both signs, as in
ST's example code:

* ±50 g at 2.5 kHz, with LPF1 following the ODR;
* for each sign, it averages 8 samples, after one sample is discarded, and
  compares them with an average taken without self-test;
* the change must be 4 to 9 g on X and Y, and 1 to 7 g on Z (Table 2).

The result is 0, ``-EIO`` if a change is out of range, or ``-ETIMEDOUT`` if
no data comes. Keep the sensor still. If the sensor is running, sampling
stops for about 100 ms and the FIFO and the timestamps restart.

Testing
=======

``system/sensortest`` in nuttx-apps (``CONFIG_SYSTEM_SENSORTEST``) prints
the samples of the topic. For example, 10 samples at 40 kHz::

    nsh> sensortest -n 10 -i 25 accel0

``-i`` sets the interval in microseconds and ``-b`` the batch latency.
Printing is much slower than the sensor, so a long run loses samples: use
it to check the driver, not to record data.

Limitations
===========

* 4-wire SPI only. I3C and 3-wire SPI are not supported. The driver
  disables I3C at registration.
* The ISPU, the 16-bit output format, and timestamp and temperature
  batching in the FIFO are not used.
* No stored calibration (``calibrate`` and ``set_calibvalue`` are not
  implemented).
