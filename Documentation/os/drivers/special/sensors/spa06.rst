=========
SPA06-003
=========

The SPA06-003 is a barometer with a temperature sensor by Goermicro.  This
driver reads it over I2C through the
:doc:`uorb </os/drivers/special/sensors/sensors_uorb>` interface, at the
address 0x77 it has with SDO pulled high.

The chip measures in its background mode and signals every result on its
SDO pin, which is the interrupt line of the chip, active low.  The board
has to wire it up: every measurement is taken from the interrupt.

Application Programming Interface
=================================

.. code-block:: c

   #include <nuttx/sensors/spa06.h>

   int spa06_register(FAR struct i2c_master_s *i2c, uint8_t devno,
                      FAR const struct spa06_config_s *config);

The function resets the chip, reads its calibration coefficients and
registers ``/dev/uorb/sensor_baro<n>``, ``n`` being ``devno``.
``config->attach()`` connects the interrupt line to the driver.  The bus
runs at ``SPA06_I2C_FREQUENCY``, up to 400 kHz.

``pressure`` is in hPa, compensated with the calibration coefficients of
the chip.  ``temperature`` is the one of its internal sensor, in degrees
Celsius.  Only floating point sensor data is supported.

The topic starts at 50 Hz and runs at the slowest of 16 rates from 1 to
200 Hz that is at least the requested one, with the highest pressure
oversampling that rate leaves time for: 128 times at the slow rates, 8
times at 50 Hz and none at 200 Hz.  The temperature is always measured
once.  A new rate stops and starts the measurements, and the first result,
which still belongs to the old oversampling, is dropped.
