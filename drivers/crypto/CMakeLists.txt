# ##############################################################################
# drivers/crypto/CMakeLists.txt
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

if(CONFIG_DEV_URANDOM AND NOT CONFIG_DEV_URANDOM_ARCH)
  target_sources(drivers PRIVATE dev_urandom.c)
endif()

if(CONFIG_DEV_ATECC608)
  target_sources(drivers PRIVATE atecc608.c)
endif()

if(CONFIG_DEV_RNG90)
  target_sources(drivers PRIVATE rng90.c)
endif()

if(CONFIG_CRYPTO_RPMSG)
  target_sources(drivers PRIVATE rpmsg_crypto.c)
endif()

if(CONFIG_CRYPTO_RPMSG_SERVER)
  target_sources(drivers PRIVATE rpmsg_crypto_server.c)
endif()
