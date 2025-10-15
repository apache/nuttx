# ##############################################################################
# net/netforward/CMakeLists.txt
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

# IP forwarding source files

if(CONFIG_NET_FORWARD)
  set(SRCS netfwd_alloc.c netfwd_forward.c netfwd_poll.c)

  if(CONFIG_NET_CANFORWARD)
    list(APPEND SRCS can_forward.c)

    if(CONFIG_NET_CANFORWARD_IEEE1722ACF)
      list(APPEND SRCS ieee1722acf_send.c)
    endif()
  endif()

  if(CONFIG_NET_IPFORWARD)
    if(CONFIG_NET_IPv4)
      list(APPEND SRCS ipv4_forward.c)
    endif()

    if(CONFIG_NET_IPv6)
      list(APPEND SRCS ipv6_forward.c)
    endif()
  endif()

  if(CONFIG_NET_STATISTICS)
    list(APPEND SRCS netfwd_dropstats.c)
  endif()

  if(CONFIG_NET_IPFORWARD_MULTICAST)
    list(APPEND SRCS netfwd_mcast.c netfwd_mroute.c)
  endif()

  target_sources(net PRIVATE ${SRCS})
endif()
