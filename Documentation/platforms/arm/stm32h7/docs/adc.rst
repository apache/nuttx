====================
STM32H7 ADC Driver
====================

.. tags:: chip:stm32h7, arch:arm, vendor:st

The STM32H7 ADC is a successive-approximation analog-to-digital converter
with programmable resolution (up to 16 bit) embedded in the STM32H7 MCU.
The driver supports two operating modes:

  *Basic (read) mode* — the application reads individual samples via the
  standard POSIX ``read()`` call (``adc_msg_s`` messages).

  *DMA circular capture mode* — conversions are triggered by a timer TRGO
  event and samples are streamed by DMA into an internal buffer using the
  hardware circular DMA mode (``CFGR.DMNGT = ADC_CFGR_DMNGT_DMA_CIR``,
  RM0433 DMNGT=11). The buffer is exposed to the application through a
  zero-copy API. Capture itself has two sub-modes: circular (whole buffer
  replayed endlessly, no events) and stream (half-transfer events for
  real-time consumption).

Hardware Features
=================

- Programmable conversion resolution (8/10/12/14/16 bit) and sample time
  (SMPR codes 0-7): startup values from Kconfig, runtime changes via
  ``ANIOC_STM32_ADC_SET_CONFIG``
- External trigger from a timer event (EXTSEL/EXTEN), e.g. TIM6 TRGO
- Hardware circular DMA mode: one DMA request per conversion
  (``ADC_CFGR_DMNGT_DMA_CIR``, RM0433 DMNGT=11)
- Circular DMA stream (peripheral-to-memory, ``DMA_SCR_CIRC``) from
  ``ADC_DR`` into a static buffer
- Configurable DMA buffer size per ADC (``CONFIG_STM32_ADCx_DMA_BUFFER_SIZE``,
  default 4096 samples)
- Stream sub-mode with half-transfer events and a lost-event counter
- Trigger frequency from ``CONFIG_STM32_ADC1_SAMPLE_FREQUENCY``

Driver Interface
================

The STM32H7 ADC driver follows the NuttX upper-half/lower-half ADC
architecture. Board-level initialization calls ``stm32_adc_setup()``, which
gets an ADC instance with ``stm32_adc_initialize()`` and registers the device
with ``adc_register()``. The DevEBox STM32H7XX-M board glue
(``boards/arm/stm32h7/devebox-stm32h743/src/stm32_adc.c``, LQFP100 package)
registers three devices:

.. code-block:: c

   /* ADC1 IN16 on PA0, ADC2 IN15 on PA3, ADC3 IN10 on PC0 */

   static const uint8_t g_adc1_chanlist[1] = { 16 };
   static const uint32_t g_adc1_pinlist[1] =
     { GPIO_ANALOG | GPIO_PORTA | GPIO_PIN0 };

   /* ... g_adc2_chanlist = { 15 } on PA3, g_adc3_chanlist = { 10 } on PC0 */

   int stm32_adc_setup(void)
   {
     struct adc_dev_s *adc;

     /* Configure the channel pins as analog inputs ... */

     adc = stm32_adc_initialize(1, g_adc1_chanlist, 1);
     if (adc == NULL)
       return -ENODEV;

     ret = adc_register("/dev/adc0", adc);

     /* ... the same for ADC2 -> "/dev/adc1" and ADC3 -> "/dev/adc2" */
   }

Note: plain PA0 is ADC1_INP16 on this package — the fast-channel pad PA0_C
carrying ADC12_INP0 is not bonded out on LQFP100.

The ADCs are accessed through character devices in ``/dev`` (``/dev/adc0``,
``/dev/adc1``, ``/dev/adc2``). Standard file operations and driver-specific
``ioctl`` commands are used for control and data transfer.

Operating Modes
===============

Basic Mode (read)
-----------------

In basic mode the application calls ``read()`` with an ``adc_msg_s``
structure for each sample. This path works when DMA is not configured for
the ADC block.

.. note::

   When circular DMA capture is configured for the block
   (``CONFIG_STM32_ADC1_DMA=y``), conversions are not started at open and
   per-conversion RX interrupts are disabled: samples are delivered only
   through the DMA capture API below. The classic ``read()`` path does not
   produce data in this configuration.

DMA Capture Mode
----------------

In DMA capture mode a timer TRGO event triggers one conversion per event.
The ADC generates a DMA request for every conversion (hardware circular
mode, ``CFGR.DMNGT = ADC_CFGR_DMNGT_DMA_CIR``) and the circular DMA stream
stores the samples into a static buffer (``ADC_DR`` → buffer,
peripheral-to-memory, 16-bit).

A capture session is started with ``ANIOC_STM32_ADC_DMA_START`` and stopped with
``ANIOC_STM32_ADC_DMA_STOP``. On start the driver performs the following steps:

#. Configure the DMA stream (``stm32_dmasetup()``): source ``ADC_DR``,
   destination buffer, length ``dma_buffer_size``, circular mode.
#. Start the stream (``stm32_dmastart()``) with the half-event callback.
#. Arm the regular group (ADSTART). RM0433 requires ADSTART to be set
   before external trigger events arrive (§25.4.14); in hardware trigger
   mode ADSTART is not cleared by hardware after a conversion sequence
   (§25.6.3), so one arming covers the whole session.
#. Start the trigger timer (``adc_timstart()``).

On stop the timer is stopped first (no new conversions are started), then
the DMA stream is stopped and the regular group is disarmed (ADSTP) so that
ADSTART clears: RM0433 allows writing SMPR and CFGR RES only when
ADSTART = 0 and JADSTART = 0 (§25.6.4, §25.6.6), so the configuration
window opens again after the stop.

Circular sub-mode (``halfint = 0``)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The DMA engine cycles through the entire buffer endlessly. Only
transfer-complete interrupts are enabled; no half events are queued and
``ANIOC_STM32_ADC_DMA_GET_EVENT`` blocks forever in this sub-mode (no events are
posted). The application may inspect the whole buffer through the
``dma_buffer`` pointer returned by ``ANIOC_STM32_ADC_INFO`` — for diagnostics
only: there is no synchronization between the DMA writes and the reader.

Stream sub-mode (``halfint = 1``)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Both half-transfer (HTIF) and transfer-complete (TCIF) interrupts are
enabled. Each completed half is queued (index 0 = first half, 1 = second
half) into a 16-entry event queue protected by a counting semaphore.
``ANIOC_STM32_ADC_DMA_GET_EVENT`` blocks until an event is available, pops the
half index, invalidates the D-cache for that half of the buffer
(``up_invalidate_dcache()``, ``CONFIG_ARMV7M_DCACHE``) and returns a
zero-copy pointer to the ready half. The application processes the half
while the DMA fills the other one — enabling continuous real-time capture.

Queue overflow (the application is too slow) drops the event and increments
the ``lost_halves`` counter; a transfer error (TEIF) is also counted as
lost. The counter is reset on every ``ANIOC_STM32_ADC_DMA_START``.

**Example:** stream capture with half-buffer processing:

.. code-block:: c

   /* STM32H7-specific device ioctls; the structures and ioctl numbers are
    * defined in the chip header arch/arm/include/stm32h7/stm32h7_adc.h
    * (AN_STM32 block), included as <arch/chip/stm32h7_adc.h> —
    * see "DMA ioctl Commands" below.
    */

   #include <nuttx/analog/adc.h>
   #include <arch/chip/stm32h7_adc.h>
   #include <sys/ioctl.h>

   int fd = open("/dev/adc0", O_RDONLY);
   if (fd < 0)
     return ERROR;

   /* Start stream capture (half events enabled) */

   struct adc_stm32_dma_start_s start;
   start.halfint = 1;
   ioctl(fd, ANIOC_STM32_ADC_DMA_START, (unsigned long)&start);

   /* Consume completed halves (zero-copy pointers) */

   while (!stop)
     {
       struct adc_stm32_dma_event_s ev;
       int ret = ioctl(fd, ANIOC_STM32_ADC_DMA_GET_EVENT, (unsigned long)&ev);
       if (ret < 0)
         break;               /* e.g. -EINTR from signal */

       /* Process ev.buffer[0 .. dma_buffer_size/2 - 1] */
       process_half(ev.buffer, ev.half);
     }

   /* Diagnostics: lost half events */

   struct adc_stm32_info_s info;
   ioctl(fd, ANIOC_STM32_ADC_INFO, (unsigned long)&info);

   ioctl(fd, ANIOC_STM32_ADC_DMA_STOP, 0);
   close(fd);

DMA Structures
==============

These STM32H7-specific structures are defined in the chip header
``arch/arm/include/stm32h7/stm32h7_adc.h``, which applications include as
``<arch/chip/stm32h7_adc.h>``; they are not part of the common NuttX ADC
API (see nuttx/nuttx issue #16916).

.. c:struct:: adc_stm32_dma_start_s

Describes the DMA capture start configuration:

.. code-block:: c

   struct adc_stm32_dma_start_s
   {
     uint8_t halfint; /* 0 = circular over the whole buffer,
                       * 1 = stream with half-buffer events */
   };

.. c:struct:: adc_stm32_dma_event_s

Carries a pointer to the ready half of the DMA buffer (zero-copy):

.. code-block:: c

   struct adc_stm32_dma_event_s
   {
     FAR uint16_t *buffer; /* Ready half of the DMA buffer (zero-copy) */
     int half;             /* 0 = first half, 1 = second half */
   };

.. c:struct:: adc_stm32_info_s

Contains ADC capabilities and runtime state:

.. code-block:: c

   struct adc_stm32_info_s
   {
     uint8_t  sample_bits;          /* ADC resolution in bits (actual) */
     uint8_t  dma_enabled;          /* 1 if circular DMA capture is running */
     uint8_t  halfint_enabled;      /* Current half-interrupt state */
     uint32_t dma_buffer_size;      /* DMA buffer length in samples */
     uint32_t dma_timer_frequency;  /* Trigger timer frequency in Hz */
     uint32_t lost_halves;          /* Lost/overflowed half events counter */
     FAR uint16_t *dma_buffer;      /* Pointer to the full DMA buffer */
     uint8_t  smpr;                 /* Sample time code (hardware encoding,
                                     * STM32H7: 0-7 = 1.5-810.5 ADC clock
                                     * cycles; see the table below) */
   };

DMA ioctl Commands
==================

These commands are STM32H7-specific device ioctls.  They are defined in
``arch/arm/include/stm32h7/stm32h7_adc.h`` and use the AN_STM32 command
block of ``include/nuttx/analog/ioctl.h`` (numbers ``AN_STM32_FIRST + 2..6``;
``ANIOC_STM32_TRIGGER_REG/INJ`` occupy ``+0/+1``, see
``arch/arm/src/stm32l4/stm32l4_adc.h``).  The common NuttX ADC API is
intentionally not extended by these commands (see nuttx/nuttx issue #16916).

The following commands are available when circular DMA capture is configured
(``CONFIG_STM32_ADC1_DMA``). For the standard ADC ioctl commands see
:doc:`/os/drivers/character/analog/adc/index`.

.. c:macro:: ANIOC_STM32_ADC_DMA_START

Start the circular DMA capture session. The argument is a
``struct adc_stm32_dma_start_s *``; ``halfint`` selects the sub-mode (0 =
circular over the whole buffer, 1 = stream with half events). Resets the
half-event queue and the ``lost_halves`` counter. Returns 0 on success,
``-EINVAL`` if DMA is not configured for the block, ``-EBUSY`` if a capture
is already running.

   *IN*: ``struct adc_stm32_dma_start_s *``
   *OUT*: None

.. c:macro:: ANIOC_STM32_ADC_DMA_STOP

Stop the DMA capture session and the trigger timer (timer first, then the
DMA stream).

   *IN*: None
   *OUT*: None

.. c:macro:: ANIOC_STM32_ADC_DMA_GET_EVENT

Wait (blocking) for a half-transfer DMA event (stream sub-mode only).
Returns a zero-copy pointer to the ready half in ``adc_stm32_dma_event_s``; the
D-cache of that half is invalidated before the pointer is handed over.
Returns ``-EINTR`` if interrupted by a signal.

   *IN*: None
   *OUT*: ``struct adc_stm32_dma_event_s *`` — ``buffer`` and ``half`` set to the
   completed half

.. c:macro:: ANIOC_STM32_ADC_INFO

Query ADC capabilities and current runtime state in a
``struct adc_stm32_info_s *`` (resolution, sample time code, DMA state, buffer
size, trigger frequency, lost-event counter, pointer to the full DMA
buffer).  ``sample_bits`` and ``smpr`` report the values actually
programmed into the ADC (startup Kconfig values or the last applied
``ANIOC_STM32_ADC_SET_CONFIG``).

   *IN*: None
   *OUT*: ``struct adc_stm32_info_s *``

Sample Time and Resolution Configuration
========================================

The sample time (per channel, SMPR1/SMPR2) and the conversion resolution
(ADC_CFGR RES) are programmed at startup from Kconfig and can be changed
at runtime with ``ANIOC_STM32_ADC_SET_CONFIG``.

.. c:macro:: ANIOC_STM32_ADC_SET_CONFIG

Apply a new sample time code and resolution. The argument is a
``struct adc_stm32_config_s *``. Returns 0 on success, ``-EINVAL`` for an
invalid combination and ``-EBUSY`` while a capture is running or a
conversion is armed: RM0433 allows writing SMPR and CFGR RES only when
ADSTART = 0 and JADSTART = 0 (§25.6.4, §25.6.6).

   *IN*: ``struct adc_stm32_config_s *``
   *OUT*: None

.. c:struct:: adc_stm32_config_s

Describes the configuration applied by ``ANIOC_STM32_ADC_SET_CONFIG``:

.. code-block:: c

   struct adc_stm32_config_s
   {
     uint8_t smpr;       /* Sample time selection code (hardware
                         * encoding, driver-specific; STM32H7:
                         * 0-7 = 1.5-810.5 ADC clock cycles) */
     uint8_t resolution; /* Conversion resolution in bits:
                         * 8/10/12/14/16 */
   };

The ``smpr`` code is the hardware encoding of SMPR1/SMPR2 (RM0433):

.. list-table:: Sample Time Codes
   :widths: auto

   * - Code
     - Sampling time
   * - 0
     - 1.5 ADC clock cycles
   * - 1
     - 2.5 ADC clock cycles
   * - 2
     - 8.5 ADC clock cycles
   * - 3
     - 16.5 ADC clock cycles
   * - 4
     - 32.5 ADC clock cycles
   * - 5
     - 64.5 ADC clock cycles
   * - 6
     - 387.5 ADC clock cycles
   * - 7
     - 810.5 ADC clock cycles

The total conversion time is ``tCONV = tSMP + tSAR``, where tSAR depends on
the resolution (RM0433, Table 195): 8.5 ADC clock cycles at 16 bit, 7.5 at
14 bit, 6.5 at 12 bit, 5.5 at 10 bit and 4.5 at 8 bit.

.. note::

   Below 16 bit the conversion data in ``ADC_DR`` stays left aligned to the
   half-word (RM0433): an N-bit result occupies DR[15:16-N] and the low
   16-N bits read as zero. The application must shift the value right by
   16-N bits to obtain the raw conversion result.

Startup values come from ``CONFIG_STM32_ADCx_SMPR`` (default 7 = 810.5
cycles) and ``CONFIG_STM32_ADCx_RESOLUTION`` (resolution code, default
0); see the Configuration table below.  The STM32H7 resolution codes:

.. list-table:: Resolution Codes (STM32H7)
   :widths: auto

   * - Code
     - Resolution
   * - 0
     - 16 bit
   * - 1
     - 14 bit
   * - 2
     - 12 bit
   * - 3
     - 10 bit
   * - 4
     - 8 bit

Trigger and Timer
=================

Conversions are triggered by a timer event. The trigger event source from
the configured timer is selected with ``CONFIG_STM32_ADCx_TIMTRIG``
(0: CC1, 1: CC2, 2: CC3, 3: CC4, 4: TRGO, 5: TRGO2); the timer itself is
routed to the ADC by the ``CONFIG_STM32_TIM<n>_ADCx`` options. The driver
programs EXTSEL/EXTEN accordingly (rising edge). Without a trigger timer
the regular group is armed in software by ``ANIOC_STM32_ADC_DMA_START`` (ADSTART).

On the DevEBox STM32H743 board configuration ADC1 is triggered by TIM6 TRGO
at 500 kHz:

.. code-block::

   CONFIG_STM32_TIM6=y
   CONFIG_STM32_TIM6_ADC=y
   CONFIG_STM32_TIM6_ADC1=y
   CONFIG_STM32_ADC1_TIMTRIG=4          /* TRGO */
   CONFIG_STM32_ADC1_SAMPLE_FREQUENCY=500000

The trigger timer is programmed at ``CONFIG_STM32_ADC1_SAMPLE_FREQUENCY``
(the reload is computed from the sample frequency and the timer kernel
clock). With circular DMA capture configured, the timer counter is started
only by ``ANIOC_STM32_ADC_DMA_START``, so no conversion runs before the DMA stream
is ready. ``ANIOC_STM32_ADC_INFO`` reports the trigger frequency in
``dma_timer_frequency``.

Configuration
=============

.. list-table:: STM32H7 ADC DMA Capture Configuration Options
   :widths: auto

   * - Name
     - Description
   * - ``CONFIG_ADC``
     - Enable the ADC driver framework
   * - ``CONFIG_STM32_ADC1``
     - Enable ADC block 1
   * - ``CONFIG_STM32_ADC1_DMA``
     - Enable circular DMA capture for ADC1 (zero-copy API)
   * - ``CONFIG_STM32_ADC1_DMA_BUFFER_SIZE``
     - Circular DMA buffer size in samples (default 4096; half-buffer
       2048). Static .bss allocation (DMA-safe RAM)
   * - ``CONFIG_STM32_ADC1_SMPR`` / ``CONFIG_STM32_ADC2_SMPR`` /
       ``CONFIG_STM32_ADC3_SMPR``
     - Startup sample time code for every channel of ADC1/ADC2/ADC3
       (0-7, default 7 = 810.5 ADC clock cycles)
   * - ``CONFIG_STM32_ADC1_RESOLUTION`` / ``CONFIG_STM32_ADC2_RESOLUTION`` /
       ``CONFIG_STM32_ADC3_RESOLUTION``
     - Startup conversion resolution code (STM32H7: 0 = 16 bit, 1 = 14 bit,
       2 = 12 bit, 3 = 10 bit, 4 = 8 bit; default 0)
   * - ``CONFIG_STM32_ADC2_DMA_BUFFER_SIZE`` /
       ``CONFIG_STM32_ADC3_DMA_BUFFER_SIZE``
     - Circular DMA buffer size in samples for ADC2 / ADC3 (default 4096;
       static .bss allocation)
   * - ``CONFIG_STM32_ADC1_SAMPLE_FREQUENCY``
     - Trigger timer frequency in Hz (DevEBox: 500000)
   * - ``CONFIG_STM32_ADC1_TIMTRIG``
     - Trigger source selection (4 = TRGO on DevEBox)
   * - ``CONFIG_STM32_TIM6`` / ``CONFIG_STM32_TIM6_ADC`` /
       ``CONFIG_STM32_TIM6_ADC1``
     - Enable TIM6 and route its TRGO to ADC1
   * - ``CONFIG_STM32_ADC_MAX_SAMPLES`` / ``CONFIG_STM32_ADC1_DMA_BATCH``
     - Legacy options sizing the non-circular DMA path buffers

Known Limitations
=================

- ``ANIOC_STM32_ADC_DMA_GET_EVENT`` in circular sub-mode (``halfint = 0``) blocks
  on the semaphore forever: no half events are posted. Use the
  ``dma_buffer`` pointer from ``ANIOC_STM32_ADC_INFO`` instead (diagnostics).
- ``ANIOC_STM32_ADC_DMA_STOP`` issued while a thread is blocked in
  ``ANIOC_STM32_ADC_DMA_GET_EVENT`` leaves the waiter pending until the next
  capture start (parity with the DAC driver).
- The ``lost_halves`` counter is reset on every ``ANIOC_STM32_ADC_DMA_START``.
- Reading the whole RX buffer through ``dma_buffer`` in circular sub-mode is
  diagnostic only: there is no synchronization between DMA writes and the
  reader (torn samples are possible).