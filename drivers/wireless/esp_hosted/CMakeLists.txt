# ##############################################################################
# drivers/wireless/esp_hosted/CMakeLists.txt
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

if(CONFIG_WL_ESP_HOSTED)

  target_include_directories(
    drivers PRIVATE ${CMAKE_CURRENT_LIST_DIR}
                    ${NUTTX_DIR}/libs/libc/nanopb/nanopb)

  target_sources(
    drivers PRIVATE esp_hosted_core.c esp_hosted_netdev.c esp_hosted_proto.c
                    esp_hosted_rpc.c esp_hosted_rpc.pb.c)

  if(CONFIG_WL_ESP_HOSTED_SPI)
    target_sources(drivers PRIVATE esp_hosted_spi.c)
  endif()

  if(CONFIG_WL_ESP_HOSTED_UART)
    target_sources(drivers PRIVATE esp_hosted_uart.c)
  endif()

  if(CONFIG_WL_ESP_HOSTED_SDIO)
    target_sources(drivers PRIVATE esp_hosted_sdio.c)
  endif()

  if(CONFIG_WL_ESP_HOSTED_BT)
    target_sources(drivers PRIVATE esp_hosted_bt.c)
  endif()

  if(CONFIG_WL_ESP_HOSTED_OTA)
    target_sources(drivers PRIVATE esp_hosted_ota.c)
  endif()

endif()
