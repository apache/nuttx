# ##############################################################################
# drivers/usbip/CMakeLists.txt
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

if(CONFIG_USBIP)

  # Shared USB/IP protocol codec

  set(SRCS usbip_common.c)

  if(CONFIG_USBIP_VHCI)
    list(APPEND SRCS usbip_vhci.c usbip_vhci_rx.c usbip_vhci_dev.c
         usbip_vhci_op.c)
  endif()

  if(CONFIG_USBIP_STUB)
    list(
      APPEND
      SRCS
      usbip_stub.c
      usbip_stub_rx.c
      usbip_stub_tx.c
      usbip_stub_dev.c
      usbip_stub_srv.c)
  endif()

  target_sources(drivers PRIVATE ${SRCS})
  target_include_directories(drivers PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
endif()
