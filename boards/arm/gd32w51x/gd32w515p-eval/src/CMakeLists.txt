# ##############################################################################
# boards/arm/gd32w51x/gd32w515p-eval/src/CMakeLists.txt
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

set(SRCS gd32_boot.c gd32_bringup.c)

if(CONFIG_BOARDCTL)
  list(APPEND SRCS gd32_appinit.c)
endif()

if(CONFIG_USERLED)
  list(APPEND SRCS gd32_userleds.c)
endif()

if(CONFIG_ARCH_BUTTONS)
  list(APPEND SRCS gd32_buttons.c)
endif()

if(CONFIG_BOARDCTL_RESET)
  list(APPEND SRCS gd32_reset.c)
endif()

if(CONFIG_GD32W51X_SDIO)
  list(APPEND SRCS gd32_sdio.c)
endif()

if(CONFIG_GD32W51X_SPI)
  list(APPEND SRCS gd32_spi.c)
endif()

if(CONFIG_LCD_ILI9341 AND CONFIG_GD32W51X_SPI1)
  list(APPEND SRCS gd32_lcd.c)
endif()

if(CONFIG_GD32W51X_USBFS)
  if(CONFIG_USBDEV)
    list(APPEND SRCS gd32_usbdev.c)
  endif()
  if(CONFIG_USBMSC)
    list(APPEND SRCS gd32_usbmsc.c)
  endif()
  if(CONFIG_USBHOST)
    list(APPEND SRCS gd32_usbhost.c)
  endif()
endif()

target_sources(board PRIVATE ${SRCS})

set_property(GLOBAL PROPERTY LD_SCRIPT "${NUTTX_BOARD_DIR}/scripts/ld.script")
