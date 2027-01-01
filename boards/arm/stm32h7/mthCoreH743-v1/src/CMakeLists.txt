# ##############################################################################
# boards/arm/stm32h7/mthCoreH743-v1/src/CMakeLists.txt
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

set(SRCS stm32_boot.c stm32_bringup.c stm32_ioctl.c)

if(CONFIG_BOARDCTL)
  list(APPEND SRCS stm32_appinitialize.c)
endif()

if(CONFIG_STM32_SDMMC1 AND CONFIG_STM32_SDMMC2)
  list(APPEND SRCS stm32_emmc.c)
endif()

if(CONFIG_STM32_SDMMC1 OR CONFIG_STM32_SDMMC2)
  list(APPEND SRCS stm32_sdmmc.c)
endif()

if(CONFIG_FAT_DMAMEMORY)
  list(APPEND SRCS stm32_dma_alloc.c)
endif()

if(CONFIG_STM32_OTGHS)
  list(APPEND SRCS stm32_usb.c)
endif()

if(CONFIG_STM32_LTDC)
  list(APPEND SRCS stm32_lcd.c)
endif()

if(CONFIG_INPUT_FT5X06)
  list(APPEND SRCS stm32_touchscreen.c)
endif()

if(CONFIG_ETH0_PHY_DP83848C)
  list(APPEND SRCS stm32_phyinit.c)
endif()

if(CONFIG_SENSORS_INA226)
  list(APPEND SRCS stm32_ina226.c)
endif()

if(CONFIG_WS2812)
  list(APPEND SRCS stm32_ws2812.c)
endif()

target_sources(board PRIVATE ${SRCS})
