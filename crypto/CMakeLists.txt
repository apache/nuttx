# ##############################################################################
# crypto/CMakeLists.txt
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
if(CONFIG_CRYPTO)
  nuttx_add_kernel_library(crypto)

  set(SRCS crypto.c testmngr.c)

  # cryptodev support

  if(CONFIG_CRYPTO_BACKENDS)
    list(APPEND SRCS backends.c)
    if(CONFIG_CRYPTO_CRYPTODEV_SOFTWARE_CRYPTO
       OR CONFIG_CRYPTO_CRYPTODEV_SOFTWARE_KEYMGMT)
      list(APPEND SRCS cryptosoft.c)
      list(APPEND SRCS xform.c)
    endif()
  endif()

  if(CONFIG_CRYPTO_CRYPTODEV)
    list(APPEND SRCS cryptodev.c)
  endif()

  # Software crypto algorithm libraries

  if(CONFIG_CRYPTO_SW_AES)
    list(APPEND SRCS aes.c)
  endif()

  if(CONFIG_CRYPTO_SW_AES_XTS)
    list(APPEND SRCS rijndael.c)
  endif()

  if(CONFIG_CRYPTO_SW_AES_GCM)
    list(APPEND SRCS gmac.c)
  endif()

  if(CONFIG_CRYPTO_SW_AES_CMAC)
    list(APPEND SRCS cmac.c)
  endif()

  if(CONFIG_CRYPTO_SW_DES)
    list(APPEND SRCS set_key.c ecb_enc.c ecb3_enc.c)
  endif()

  if(CONFIG_CRYPTO_SW_BLOWFISH)
    list(APPEND SRCS blf.c)
  endif()

  if(CONFIG_CRYPTO_SW_CAST)
    list(APPEND SRCS cast.c)
  endif()

  if(CONFIG_CRYPTO_SW_CHACHAPOLY)
    list(APPEND SRCS chachapoly.c poly1305.c)
  endif()

  if(CONFIG_CRYPTO_SW_MD5)
    list(APPEND SRCS md5.c)
  endif()

  if(CONFIG_CRYPTO_SW_SHA1)
    list(APPEND SRCS sha1.c)
  endif()

  if(CONFIG_CRYPTO_SW_SHA2)
    list(APPEND SRCS sha2.c)
  endif()

  if(CONFIG_CRYPTO_SW_RIPEMD160)
    list(APPEND SRCS rmd160.c)
  endif()

  if(CONFIG_CRYPTO_SW_HMAC)
    list(APPEND SRCS hmac.c)
  endif()

  if(CONFIG_CRYPTO_SW_RSA)
    list(APPEND SRCS rsa.c rsassa.c)
  endif()

  if(CONFIG_CRYPTO_SW_ECC)
    list(APPEND SRCS ecc.c)
  endif()

  if(CONFIG_CRYPTO_SW_CURVE25519)
    list(APPEND SRCS curve25519.c)
  endif()

  if(CONFIG_CRYPTO_CRYPTODEV_SOFTWARE_CRYPTO)
    list(APPEND SRCS hmac_buff.c siphash.c bn.c)
    if(CONFIG_CRYPTO_SW_AES)
      list(APPEND SRCS key_wrap.c)
    endif()
    if(CONFIG_CRYPTO_RANDOM_POOL)
      list(APPEND SRCS idgen.c)
    endif()
  endif()

  # Entropy pool random number generator

  if(CONFIG_CRYPTO_RANDOM_POOL)
    list(APPEND SRCS blake2s.c)
    list(APPEND SRCS random_pool.c)
  endif()

  target_sources(crypto PRIVATE ${SRCS})
endif()
