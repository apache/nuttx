==============
Sensor Drivers
==============

Currently in NuttX we have 3 different approaches to sensor interfaces:

.. toctree::
    :maxdepth: 1

    sensors/sensors_uorb.rst
    sensors/sensors_legacy.rst
    sensors/sensors_cluster.rst
    sensors/sensor_monitor.rst

The preferred way for implementing new sensors is
the :ref:`New sensor framework <new_sensor_framework>`, which provides the most
general interface.

The :doc:`Sensor Monitor <sensors/sensor_monitor>` provides a dynamic debugging
tool for monitoring sensor activity at runtime.

.. attach files to avoid warnings, but don't show them here !

.. toctree::
    :hidden:

    sensors/adt7320.rst
    sensors/adxl345.rst
    sensors/adxl362.rst
    sensors/adxl367.rst
    sensors/adxl372.rst
    sensors/aht10.rst
    sensors/ak09912.rst
    sensors/iis3dwb10is.rst
    sensors/lsm330.rst
    sensors/max31865.rst
    sensors/mcp9600.rst
    sensors/mmc5983ma.rst
    sensors/mpl115a.rst
    sensors/mpu6050.rst
    sensors/nau7802.rst
    sensors/qmc6309.rst
    sensors/qmi8658.rst
    sensors/qmi8658b.rst
    sensors/sc7u22.rst
    sensors/scl3300.rst
    sensors/sht4x.rst
    sensors/shtc3.rst
    sensors/spa06.rst
    sensors/tc74.rst
    sensors/tmp112.rst
    sensors/lsm6dso32.rst
    sensors/lsm6ds3trc.rst
    sensors/lis2mdl.rst
    sensors/lsm303agr.rst
    sensors/l86xxx.rst
    sensors/gnss_lowerhalf.rst
    sensors/bh1745nuc.rst
    sensors/lps22hb.rst
    sensors/hts221.rst
