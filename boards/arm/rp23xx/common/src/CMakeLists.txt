# ##############################################################################
# boards/arm/rp23xx/common/src/CMakeLists.txt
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

if(CONFIG_ARCH_BOARD_COMMON)
  set(RP23XXFLAGS -DPICO_RP2040=0 -DPICO_RP2350=1 -DLIB_PICO_BINARY_INFO=0
                  -DPICO_SECURE=1 -D__ARM_ARCH_6M__=0)

  list(APPEND SRCS rp23xx_common_bringup.c rp23xx_common_initialize.c)

  if(CONFIG_BOARDCTL_RESET)
    list(APPEND SRCS rp23xx_reset.c)
  endif()

  if(CONFIG_BOARDCTL_IOCTL)
    list(APPEND SRCS rp23xx_boardctl.c)
  endif()

  if(CONFIG_SPI)
    list(APPEND SRCS rp23xx_spi.c)
  endif()

  if(CONFIG_RP23XX_I2C_DRIVER)
    list(APPEND SRCS rp23xx_i2cdev.c)
  endif()

  if(CONFIG_RP23XX_PWM)
    list(APPEND SRCS rp23xx_pwmdev.c)
  endif()

  if(CONFIG_RP23XX_SPI_DRIVER)
    list(APPEND SRCS rp23xx_spidev.c)
  endif()

  if(CONFIG_RP23XX_I2S)
    list(APPEND SRCS rp23xx_i2sdev.c)
  endif()

  if(CONFIG_LCD_SSD1306)
    list(APPEND SRCS rp23xx_ssd1306.c)
  endif()

  if(CONFIG_LCD_ST7789)
    list(APPEND SRCS rp23xx_st7789.c)
  endif()

  if(CONFIG_LCD_ST7735)
    list(APPEND SRCS rp23xx_st7735.c)
  endif()

  if(CONFIG_LCD_GC9A01)
    list(APPEND SRCS rp23xx_gc9a01.c)
  endif()

  if(CONFIG_USBMSC)
    list(APPEND SRCS rp23xx_usbmsc.c)
  endif()

  if(CONFIG_USBDEV_COMPOSITE)
    list(APPEND SRCS rp23xx_composite.c)
  endif()

  if(CONFIG_RP23XX_SPISD)
    list(APPEND SRCS rp23xx_spisd.c)
  endif()

  if(CONFIG_SENSORS_BMP180)
    list(APPEND SRCS rp23xx_bmp180.c)
  endif()

  if(CONFIG_SENSORS_BMP280)
    list(APPEND SRCS rp23xx_bmp280.c)
  endif()

  if(CONFIG_SENSORS_INA219)
    list(APPEND SRCS rp23xx_ina219.c)
  endif()

  if(CONFIG_ENC28J60)
    list(APPEND SRCS rp23xx_enc28j60.c)
  endif()

  if(CONFIG_LCD_BACKPACK)
    list(APPEND SRCS rp23xx_lcd_backpack.c)
  endif()

  if(CONFIG_BOARDCTL_UNIQUEID)
    list(APPEND SRCS rp23xx_uniqueid.c)
  endif()

  if(CONFIG_NET_W5500)
    list(APPEND SRCS rp23xx_w5500.c)
  endif()

  if(CONFIG_SENSORS_MAX6675)
    list(APPEND SRCS rp23xx_max6675.c)
  endif()

  if(CONFIG_RP23XX_INFINEON_CYW43439)
    list(APPEND SRCS rp23xx_cyw43439_userleds.c)
  endif()

  if(CONFIG_NET_OA_TC6)
    list(APPEND SRCS rp23xx_oa_tc6.c)
  endif()

  # Firmware blob for the Infineon CYW43439 WiFi chip.  rp23xx_firmware.c
  # .incbin's it, so it has to be staged somewhere on the include path.
  if(CONFIG_IEEE80211_INFINEON_CYW43439)
    list(APPEND SRCS rp23xx_firmware.c)

    string(REPLACE "\"" "" CYW43439_FIRMWARE_SRC
                   "${CONFIG_CYW43439_FIRMWARE_BIN_PATH}")
    string(CONFIGURE "${CYW43439_FIRMWARE_SRC}" CYW43439_FIRMWARE_SRC)

    set(CYW43439_FIRMWARE "${CMAKE_CURRENT_BINARY_DIR}/cyw43439.firmware.image")

    if(EXISTS "${CYW43439_FIRMWARE_SRC}")
      configure_file("${CYW43439_FIRMWARE_SRC}" "${CYW43439_FIRMWARE}" COPYONLY)
    else()
      # NuttX built with this dummy will not talk to the wireless chip.  It only
      # exists so that a tree without a pico-sdk checkout still compiles.
      message(
        WARNING "cyw43439 firmware not found at ${CYW43439_FIRMWARE_SRC}; "
                "the wireless chip will not work.  See the board Kconfig help.")
      file(WRITE "${CYW43439_FIRMWARE}" "dummy\n")
    endif()

    set_property(
      SOURCE rp23xx_firmware.c
      APPEND
      PROPERTY INCLUDE_DIRECTORIES "${CMAKE_CURRENT_BINARY_DIR}")
    set_property(
      SOURCE rp23xx_firmware.c
      APPEND
      PROPERTY OBJECT_DEPENDS "${CYW43439_FIRMWARE}")
  endif()

endif()
target_sources(board PRIVATE ${SRCS})
target_compile_options(board PRIVATE ${RP23XXFLAGS})
