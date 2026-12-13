# ##############################################################################
# boards/arm/common/stm32/src/CMakeLists.txt
#
# SPDX-License-Identifier: Apache-2.0
#
# Licensed to the Apache Software Foundation (ASF) under one or more contributor
# license agreements.  See the NOTICE file distributed with this work for
# additional information regarding copyright ownership.  The ASF licenses this
# file to you under the Apache License, Version 2.0 (the "License"); you may not
# use this file except in compliance with the License.  You may obtain a copy of
# the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
# WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
# License for the specific language governing permissions and limitations under
# the License.
#
# ##############################################################################

set(SRCS board_common.c)

if(CONFIG_SENSORS_BMP180)
  list(APPEND SRCS stm32_bmp180.c)
endif()

if(CONFIG_SENSORS_BMP280)
  list(APPEND SRCS stm32_bmp280.c)
endif()

if(CONFIG_BOARD_STM32_IKS01A2)
  list(APPEND SRCS stm32_iks01a2.c)
endif()

if(CONFIG_LEDS_APA102)
  list(APPEND SRCS stm32_apa102.c)
endif()

if(CONFIG_LEDS_LED1642GW AND CONFIG_RGBLED)
  list(APPEND SRCS stm32_led1642gw.c)
endif()

if(CONFIG_WS2812)
  list(APPEND SRCS stm32_ws2812.c)
endif()

if(CONFIG_SENSORS_MAX6675)
  list(APPEND SRCS stm32_max6675.c)
endif()

if(CONFIG_SENSORS_VEML6070)
  list(APPEND SRCS stm32_veml6070.c)
endif()

if(CONFIG_INPUT_NUNCHUCK)
  list(APPEND SRCS stm32_nunchuck.c)
endif()

if(CONFIG_AUDIO_TONE)
  list(APPEND SRCS stm32_tone.c)
endif()

if(CONFIG_LCD_BACKPACK)
  list(APPEND SRCS stm32_lcd_backpack.c)
endif()

if(CONFIG_LCD_SSD1306 AND NOT EXISTS ${NUTTX_BOARD_DIR}/src/stm32_ssd1306.c)
  list(APPEND SRCS stm32_ssd1306.c)
endif()

if(CONFIG_RTC_DS1307)
  list(APPEND SRCS stm32_ds1307.c)
endif()

if(CONFIG_SENSORS_LM75)
  list(APPEND SRCS stm32_lm75.c)
endif()

if(CONFIG_INPUT_GT9XX)
  list(APPEND SRCS stm32_gt9xx.c)
endif()

if(CONFIG_WL_NRF24L01)
  list(APPEND SRCS stm32_nrf24l01.c)
endif()

if(CONFIG_SENSORS_HCSR04)
  list(APPEND SRCS stm32_hcsr04.c)
endif()

if(CONFIG_SENSORS_APDS9960)
  list(APPEND SRCS stm32_apds9960.c)
endif()

if(CONFIG_SENSORS_MT6816)
  list(APPEND SRCS stm32_mt6816.c)
endif()

if(CONFIG_SENSORS_SCL3300)
  list(APPEND SRCS stm32_scl3300.c)
endif()

if(CONFIG_SENSORS_ZEROCROSS)
  list(APPEND SRCS stm32_zerocross.c)
endif()

if(CONFIG_SENSORS_QENCODER)
  if(CONFIG_STM32_QE)
    list(APPEND SRCS board_qencoder.c)
  endif()
endif()

if(CONFIG_SENSORS_HALL3PHASE)
  list(APPEND SRCS board_hall3ph.c)
endif()

if(CONFIG_PWM AND NOT EXISTS ${NUTTX_BOARD_DIR}/src/stm32_pwm.c)
  list(APPEND SRCS board_pwm.c)
endif()

if(CONFIG_TIMER OR CONFIG_ONESHOT)
  list(APPEND SRCS board_timer.c)
endif()

if(CONFIG_SENSORS_INA219)
  list(APPEND SRCS stm32_ina219.c)
endif()

if(CONFIG_SENSORS_L3GD20)
  list(APPEND SRCS stm32_l3gd20.c)
endif()

if(CONFIG_SENSORS_MPL115A)
  list(APPEND SRCS stm32_mpl115a.c)
endif()

if(CONFIG_SENSORS_DHTXX)
  list(APPEND SRCS stm32_dhtxx.c)
endif()

if(CONFIG_SENSORS_XEN1210)
  list(APPEND SRCS stm32_xen1210.c)
endif()

if(CONFIG_SENSORS_BH1750FVI)
  list(APPEND SRCS stm32_bh1750.c)
endif()

if(CONFIG_SENSORS_MLX90614)
  list(APPEND SRCS stm32_mlx90614.c)
endif()

if(CONFIG_BOARD_STM32_EEPRMA1)
  list(APPEND SRCS stm32_eeprma1.c)
endif()

if(CONFIG_SENSORS_MAX31855)
  list(APPEND SRCS stm32_max31855.c)
endif()

if(CONFIG_LCD_MAX7219)
  list(APPEND SRCS stm32_max7219_matrix.c)
endif()

if(CONFIG_CL_MFRC522)
  list(APPEND SRCS stm32_mfrc522.c)
endif()

if(CONFIG_SENSORS_AMG88XX)
  list(APPEND SRCS stm32_amg88xx.c)
endif()

if(CONFIG_LIS3DSH OR CONFIG_SENSORS_LIS3DSH_UORB)
  list(APPEND SRCS stm32_lis3dsh.c)
endif()

if(CONFIG_BOARD_STM32_IHM07M1)
  list(APPEND SRCS stm32_ihm07m1.c)
endif()

if(CONFIG_BOARD_STM32_IHM08M1)
  list(APPEND SRCS stm32_ihm08m1.c)
endif()

if(CONFIG_BOARD_STM32_IHM16M1)
  list(APPEND SRCS stm32_ihm16m1.c)
endif()

if(CONFIG_STEPPER_DRV8825)
  list(APPEND SRCS stm32_drv8825.c)
endif()

if(CONFIG_STEPPER_ULN2003)
  list(APPEND SRCS stm32_uln2003.c)
endif()

if(CONFIG_INPUT_SBUTTON)
  list(APPEND SRCS stm32_sbutton.c)
endif()

if(CONFIG_INPUT_KMATRIX)
  list(APPEND SRCS stm32_kmatrix_gpio.c)
endif()

if(CONFIG_INPUT_KMATRIX_I2C)
  list(APPEND SRCS stm32_kmatrix_i2c.c)
endif()

if(CONFIG_INPUT_MPR121_KEYPAD)
  list(APPEND SRCS stm32_mpr121.c)
endif()

if(CONFIG_SENSORS_BMI270_I2C)
  list(APPEND SRCS stm32_bmi270.c)
endif()

if(CONFIG_AUDIO_CS4344)
  list(APPEND SRCS stm32_cs4344.c)
endif()

if(NOT CONFIG_STM32_HAVE_IP_FDCAN_MCAN_V2)
  if(CONFIG_STM32_CAN_CHARDRIVER OR CONFIG_STM32_FDCAN_CHARDRIVER)
    list(APPEND SRCS stm32_can_setup.c)
  endif()
  if(CONFIG_STM32_CAN_SOCKET OR CONFIG_STM32_FDCAN_SOCKET)
    list(APPEND SRCS stm32_cansock_setup.c)
  endif()
endif()

if(CONFIG_BOARDCTL_RESET)
  list(APPEND SRCS stm32_reset.c)
endif()

if(CONFIG_STM32_ROMFS)
  list(APPEND SRCS stm32_romfs_initialize.c)
endif()

if(CONFIG_STM32_SPI_TEST)
  list(APPEND SRCS stm32_spitest.c)
endif()

target_sources(board PRIVATE ${SRCS})
