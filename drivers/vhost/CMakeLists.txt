# ##############################################################################
# drivers/vhost/CMakeLists.txt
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

if(CONFIG_DRIVERS_VHOST)
  list(APPEND SRCS vhost.c)
endif()

if(CONFIG_DRIVERS_VHOST_BLK)
  list(APPEND SRCS vhost-blk.c)
endif()

if(CONFIG_DRIVERS_VHOST_CAN)
  list(APPEND SRCS vhost-can.c)
endif()
if(CONFIG_DRIVERS_VHOST_CRYPTO)
  list(APPEND SRCS vhost-crypto.c)
endif()

if(CONFIG_DRIVERS_VHOST_I2C)
  list(APPEND SRCS vhost-i2c.c)
endif()

if(CONFIG_DRIVERS_VHOST_SPI)
  list(APPEND SRCS vhost-spi.c)
endif()

if(CONFIG_DRIVERS_VHOST_GPIO)
  list(APPEND SRCS vhost-gpio.c)
endif()

if(CONFIG_DRIVERS_VHOST_RPMB)
  list(APPEND SRCS vhost-rpmb.c)
endif()

if(CONFIG_DRIVERS_VHOST_PING)
  list(APPEND SRCS vhost-ping.c)
endif()

if(CONFIG_DRIVERS_VHOST_RNG)
  list(APPEND SRCS vhost-rng.c)
endif()

if(CONFIG_DRIVERS_VHOST_NET)
  list(APPEND SRCS vhost-net.c)
endif()

if(CONFIG_DRIVERS_VHOST_RTC)
  list(APPEND SRCS vhost-rtc.c)
endif()

if(CONFIG_DRIVERS_VHOST_RPMSG)
  list(APPEND SRCS vhost-rpmsg.c)
endif()

if(CONFIG_DRIVERS_VHOST_SERIAL)
  list(APPEND SRCS vhost-serial.c)
endif()

target_sources(drivers PRIVATE ${SRCS})
target_include_directories(drivers PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
