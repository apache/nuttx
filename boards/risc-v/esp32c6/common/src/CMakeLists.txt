# ##############################################################################
# boards/risc-v/esp32c6/common/src/CMakeLists.txt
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

set(SRCS)

if(CONFIG_ARCH_BOARD_COMMON)

  if(CONFIG_ESPRESSIF_ADC)
    list(APPEND SRCS esp_board_adc.c)
  endif()

  if(CONFIG_ESPRESSIF_LEDC)
    list(APPEND SRCS esp_board_ledc.c)
  endif()

  if(CONFIG_ESP_RMT)
    list(APPEND SRCS esp_board_rmt.c)
  endif()

  if(CONFIG_ESPRESSIF_SPI)
    list(APPEND SRCS esp_board_spi.c)
  endif()

  if(CONFIG_SPI)
    list(APPEND SRCS esp_board_spidev.c)
  endif()

  if(CONFIG_SPI_SLAVE)
    list(APPEND SRCS esp_board_spislavedev.c)
  endif()

  if(CONFIG_I2C)
    list(APPEND SRCS esp_board_i2c.c)
  endif()

  if(CONFIG_ESPRESSIF_I2S)
    list(APPEND SRCS esp_board_i2s.c)
  endif()

  if(CONFIG_ESPRESSIF_SPIFLASH)
    list(APPEND SRCS esp_board_spiflash.c)
  endif()

  if(CONFIG_ESPRESSIF_TWAI)
    list(APPEND SRCS esp_board_twai.c)
  endif()

  if(CONFIG_ESPRESSIF_WIFI)
    list(APPEND SRCS esp_board_wlan.c)
  endif()

  if(CONFIG_SENSORS_BMP180)
    list(APPEND SRCS esp_board_bmp180.c)
  endif()

  if(CONFIG_ESP_MCPWM)
    list(APPEND SRCS esp_board_mcpwm.c)
  endif()

  if(CONFIG_CL_MFRC522)
    list(APPEND SRCS esp_board_mfrc522.c)
  endif()

  if(CONFIG_ESP_PCNT)
    list(APPEND SRCS esp_board_pcnt.c)
  endif()

  if(CONFIG_SENSORS_MPU60X0)
    list(APPEND SRCS esp_board_mpu60x0.c)
  endif()

  if(CONFIG_WL_ESP_HOSTED_SPI)
    list(APPEND SRCS esp_board_esp_hosted.c)
  endif()

  if(CONFIG_NET_OA_TC6)
    list(APPEND SRCS esp_board_oa_tc6.c)
  endif()

  if(CONFIG_MMCSD_SPI)
    list(APPEND SRCS esp_board_mmcsd.c)
  endif()

  # Handle ROMFS init scripts
  if(CONFIG_ETC_ROMFS)
    nuttx_add_romfs(
      NAME
      etc
      MOUNTPOINT
      etc
      RCSRCS
      etc/init.d/rcS
      etc/init.d/rc.sysinit
      PATH
      ${CMAKE_CURRENT_BINARY_DIR}/etc)

    target_link_libraries(board PRIVATE romfs_etc)
  endif()

  if(CONFIG_ESPRESSIF_ULP_USE_TEST_BIN)
    include(${NUTTX_DIR}/arch/risc-v/src/common/espressif/ulp.cmake)
  endif()

endif()

target_sources(board PRIVATE ${SRCS})

if(CONFIG_ESPRESSIF_WIFI_BT_COEXIST)
  set(ESP_HAL_DIR ${NUTTX_DIR}/arch/${CONFIG_ARCH}/src/chip/esp-hal-3rdparty)
  target_include_directories(
    board
    PRIVATE ${ESP_HAL_DIR}/components/esp_coex/include
            ${ESP_HAL_DIR}/components/esp_common/include
            ${ESP_HAL_DIR}/components/hal/include
            ${ESP_HAL_DIR}/components/soc/include
            ${ESP_HAL_DIR}/components/soc/esp32c6/include
            ${ESP_HAL_DIR}/components/esp_hal_gpio/include
            ${ESP_HAL_DIR}/components/esp_hal_gpio/esp32c6/include
            ${ESP_HAL_DIR}/nuttx/esp32c6/include)
endif()
