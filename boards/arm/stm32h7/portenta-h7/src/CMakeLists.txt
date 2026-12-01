# ##############################################################################
# boards/arm/stm32h7/portenta-h7/src/CMakeLists.txt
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

set(SRCS stm32_boot.c stm32_bringup.c)

if(CONFIG_ARCH_LEDS)
  list(APPEND SRCS stm32_autoleds.c)
endif()

if(CONFIG_STM32_OTGHS_USBDEV)
  list(APPEND SRCS stm32_usb.c)
endif()

if(CONFIG_BOARDCTL_RESET)
  list(APPEND SRCS stm32_reset.c)
endif()

if(CONFIG_STM32_SPI)
  list(APPEND SRCS stm32_spi.c)
endif()

if(CONFIG_STM32_FDCAN_CHARDRIVER)
  list(APPEND SRCS stm32_can.c)
endif()

if(CONFIG_PORTENTAH7_MACHINE_CONTROL)
  if(CONFIG_ADC)
    list(APPEND SRCS stm32_adc.c)
  endif()
  if(CONFIG_PWM)
    list(APPEND SRCS stm32_pwm.c)
  endif()
  if(CONFIG_SENSORS_QENCODER)
    list(APPEND SRCS stm32_qencoder.c)
  endif()
  if(CONFIG_PORTENTAH7_PMC_TEMP_RTD)
    list(APPEND SRCS stm32_temp.c)
  endif()
  if(CONFIG_DEV_GPIO)
    list(APPEND SRCS stm32_gpio.c)
  endif()
  if(CONFIG_IOEXPANDER_TCA64XX)
    list(APPEND SRCS stm32_tca64xx.c)
  endif()
  if(CONFIG_RTC_PCF8563)
    list(APPEND SRCS stm32_pcf8563.c)
  endif()
endif()

if(CONFIG_STM32_I2C1 AND CONFIG_DEV_ATECC608)
  list(APPEND SRCS stm32_atecc608.c)
endif()

if(CONFIG_STM32_I2C1 AND (CONFIG_MAX1726X OR CONFIG_PF1550))
  list(APPEND SRCS stm32_battery.c)
endif()

if(CONFIG_STM32_QSPI AND CONFIG_MTD_MX25RXX)
  list(APPEND SRCS stm32_mx25.c)
endif()

if(CONFIG_IEEE80211_BROADCOM_FULLMAC_SDIO)
  list(APPEND SRCS stm32_wlan.c)

  # CYW4343W firmware and CLM blob provided by the user

  if(EXISTS "${CONFIG_PORTENTAH7_WLAN_FIRMWARE}"
     AND EXISTS "${CONFIG_PORTENTAH7_WLAN_CLM}")
    set_property(
      SOURCE stm32_wlan.c TARGET_DIRECTORY board
      APPEND
      PROPERTY OBJECT_DEPENDS ${CONFIG_PORTENTAH7_WLAN_FIRMWARE}
               ${CONFIG_PORTENTAH7_WLAN_CLM})
    target_compile_definitions(
      board PRIVATE PORTENTA_WLAN_FW_FILE=${CONFIG_PORTENTAH7_WLAN_FIRMWARE}
                    PORTENTA_WLAN_CLM_FILE=${CONFIG_PORTENTAH7_WLAN_CLM})
  endif()
endif()

if(CONFIG_BLUETOOTH_BCM4343X)
  list(APPEND SRCS stm32_bluetooth.c)

  # CYW4343W Bluetooth patch provided by the user

  if(EXISTS "${CONFIG_PORTENTAH7_BT_FIRMWARE}")
    set_property(
      SOURCE stm32_bluetooth.c TARGET_DIRECTORY board
      APPEND
      PROPERTY OBJECT_DEPENDS ${CONFIG_PORTENTAH7_BT_FIRMWARE})
    target_compile_definitions(
      board PRIVATE PORTENTA_BT_FW_FILE=${CONFIG_PORTENTAH7_BT_FIRMWARE})
  endif()
endif()

target_sources(board PRIVATE ${SRCS})

if(CONFIG_ARCH_CHIP_STM32H7_CORTEXM7)
  set_property(GLOBAL PROPERTY LD_SCRIPT "${NUTTX_BOARD_DIR}/scripts/flash.ld")
else()
  set_property(GLOBAL PROPERTY LD_SCRIPT
                               "${NUTTX_BOARD_DIR}/scripts/flash_m4.ld")
endif()
