# Sensor B16 Conversions and Legacy Driver Cleanup (Issue #23865)

## Issue Overview
Tracking what is left after #23845 and #23846. Follow-up to #17365.

This issue tracks the remaining sensor drivers that need conversion to `sensor_data_t` format and legacy driver cleanup.

## Conversion Tasks

### (a) Framework drivers to convert to sensor_data_t (30)
- `arch/arm/src/stm32h5/stm32_dts.c`
- `arch/risc-v/src/common/espressif/esp_temperature_sensor.c`
- `arch/xtensa/src/common/espressif/esp_temperature_sensor.c`
- `bme680_uorb`
- `bme688_uorb`
- `bmi088_uorb`
- `bmi160_uorb`
- `bmp180_uorb`
- `ccs811_uorb`
- `ds18b20_uorb`
- `fakesensor_uorb`
- `fs3000_uorb`
- `gnss_uorb`
- `goldfish_gnss_uorb`
- `goldfish_sensor_uorb`
- `l3gd20_uorb`
- `l86xxx_uorb`
- `ina226` -> `ina226_uorb`
- `lis3dsh` -> `lis3dsh_uorb`
- `lsm303agr` -> `lsm303agr_uorb`
- `lsm9ds1` -> `lsm9ds1_uorb`
- `max31865` -> `max31865_uorb`
- `mpu60x0` -> `mpu6050_uorb` (defconfigs)
- `tmp112` -> `tmp112_uorb` (defconfigs)
- `ina226` -> `ina226_uorb`
- `lis3dsh` -> `lis3dsh_uorb`
- `lsm330` -> `lsm330_uorb`
- `lsm6dsl` -> `lsm6dsl_uorb`
- `ltc4151` -> `ltc4151_uorb`
- `max31855` -> `max31855_uorb`
- `max44009` -> `max44009_uorb`
- `max6675` -> `max6675_uorb`
- `mb7040` -> `mb7040_uorb`
- `mcp9844` -> `mcp9844_uorb`
- `mlx90393` -> `mlx90393_uorb`
- `mlx90614` -> `mlx90614_uorb`
- `mpl115a` -> `mpl115a_uorb`
- `ms58xx` -> `ms58xx_uorb`
- `msa301` -> `msa301_uorb`
- `scd30` -> `scd30_uorb`
- `scd41` -> `scd41_uorb`
- `sgp30` -> `sgp30_uorb`
- `sht21` -> `sht21_uorb`
- `sht3x` -> `sht3x_uorb`
- `sps30` -> `sps30_uorb`
- `t67xx` -> `t67xx_uorb`
- `veml6070` -> `veml6070_uorb`
- `vl53l1x` -> `vl53l1x_uorb`
- `xen1210` -> `xen1210_uorb`

### (b) B16 conversions (16)
- `ad7793`
- `ad7887`
- `adc128d818`
- `ad7266`
- `ad7746`
- `ad7887`
- `ad7192`
- `ad7176`
- `ad7264`
- `ad7790`
- `ad7885`
- `ad7760`
- `ad7761`
- `ad7795`
- `ad7886`

### (c) Legacy drivers with no framework driver yet (49)
- `adt7320`
- `adxl345`
- `aht10`
- `ak09912`
- `amg88xx`
- `apds9922`
- `apds9960`
- `as726x`
- `bh1750fvi`
- `bmg160`
- `cxd5602pwbimu`
- `dhtxx`
- `fxos8700cq`
- `hc_sr04`
- `hdc1008`
- `ina219`
- `ina3221`
- `isl29023`
- `kxtj9`
- `lis2dh`
- `lis331dl`
- `lis3dh`
- `lm75`
- `lm92`
- `lps25h`
- `lsm330`
- `lsm6dsl`
- `ltc4151`
- `max31855`
- `max44009`
- `max6675`
- `mb7040`
- `mcp9844`
- `mlx90393`
- `mlx90614`
- `mpl115a`
- `ms58xx`
- `msa301`
- `scd30`
- `scd41`
- `sgp30`
- `sht21`
- `sht3x`
- `sps30`
- `t67xx`
- `veml6070`
- `vl53l1x`
- `xen1210`
