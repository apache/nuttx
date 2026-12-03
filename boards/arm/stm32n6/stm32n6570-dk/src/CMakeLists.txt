# ##############################################################################
# boards/arm/stm32n6/stm32n6570-dk/src/CMakeLists.txt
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
else()
  list(APPEND SRCS stm32_userleds.c)
endif()

if(CONFIG_ARCH_BUTTONS)
  list(APPEND SRCS stm32_buttons.c)
endif()

if(CONFIG_STM32_SPI)
  list(APPEND SRCS stm32_spi.c)
endif()

if(CONFIG_STM32_LTDC)
  list(APPEND SRCS stm32_lcd.c)
endif()

if(CONFIG_STM32_DCMIPP
   OR CONFIG_VIDEO_VL53L5CX
   OR CONFIG_SENSORS_LSM6DS3TRC)
  list(APPEND SRCS stm32_camera.c)
endif()

if(CONFIG_VIDEO_VL53L5CX)
  list(APPEND SRCS stm32_tof.c)
endif()

if(CONFIG_STM32_SDMMC2)
  list(APPEND SRCS stm32_sdmmc.c)
endif()

if(CONFIG_STM32_OTGHS AND CONFIG_USBHOST)
  list(APPEND SRCS stm32_usbhost.c)
endif()

if(CONFIG_STM32N6570_DK_PSRAM)
  list(APPEND SRCS stm32_psram.c)
endif()

if(CONFIG_STM32N6570_DK_NOR)
  list(APPEND SRCS stm32_mx66uw1g45g.c)
endif()

target_sources(board PRIVATE ${SRCS})

if(CONFIG_BUILD_PROTECTED)
  set_property(GLOBAL PROPERTY LD_SCRIPT "${NUTTX_BOARD_DIR}/scripts/memory.ld"
                               "${NUTTX_BOARD_DIR}/scripts/kernel-space.ld")
else()
  set_property(GLOBAL PROPERTY LD_SCRIPT "${NUTTX_BOARD_DIR}/scripts/flash.ld")
endif()
