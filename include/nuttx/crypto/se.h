/****************************************************************************
 * include/nuttx/crypto/se.h
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed to the Apache Software Foundation (ASF) under one or more
 * contributor license agreements.  See the NOTICE file distributed with
 * this work for additional information regarding copyright ownership.  The
 * ASF licenses this file to you under the Apache License, Version 2.0 (the
 * "License"); you may not use this file except in compliance with the
 * License.  You may obtain a copy of the License at
 *
 *   http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
 * License for the specific language governing permissions and limitations
 * under the License.
 *
 ****************************************************************************/

#ifndef __INCLUDE_NUTTX_CRYPTO_SE_H
#define __INCLUDE_NUTTX_CRYPTO_SE_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/fs/ioctl.h>

#include <stddef.h>
#include <stdint.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* IOCTL commands common to the secure element drivers.  Public keys are
 * uncompressed points (0x04, X, Y) and signatures are ASN.1 DER encoded.
 */

#define SEIOC_GET_INFO         _SEIOC(0x0000) /* Arg: device specific */
#define SEIOC_GET_UID          _SEIOC(0x0001) /* Arg: se_uid_s */
#define SEIOC_GENERATE_KEYPAIR _SEIOC(0x0002) /* Arg: se_generate_keypair_s */
#define SEIOC_SET_KEY          _SEIOC(0x0003) /* Arg: se_key_transmission_s */
#define SEIOC_SET_DATA         _SEIOC(0x0004) /* Arg: se_key_transmission_s */
#define SEIOC_GET_KEY          _SEIOC(0x0005) /* Arg: se_key_transmission_s */
#define SEIOC_GET_DATA         _SEIOC(0x0006) /* Arg: se_key_transmission_s */
#define SEIOC_DELETE_KEY       _SEIOC(0x0007) /* Arg: uint32_t key_id */
#define SEIOC_CREATE_SIGNATURE _SEIOC(0x0008) /* Arg: se_signature_s */
#define SEIOC_VERIFY_SIGNATURE _SEIOC(0x0009) /* Arg: se_signature_s */
#define SEIOC_DERIVE_SYMM_KEY  _SEIOC(0x000a) /* Arg: se_derive_key_s */
#define SEIOC_GET_CONFIG       _SEIOC(0x000b) /* Arg: se_buffer_s */
#define SEIOC_SET_CONFIG       _SEIOC(0x000c) /* Arg: se_buffer_s */
#define SEIOC_LOCK             _SEIOC(0x000d) /* Arg: se_lock_s */

#define SE_UID_SIZE            18

/****************************************************************************
 * Public Types
 ****************************************************************************/

enum se_asym_cipher_type_e
{
  SE_ASYM_CIPHER_EC_NIST_P_256 = 0,
};

enum se_algorithm_e
{
  SE_ALGORITHM_NA = 0,
  SE_ALGORITHM_PLAIN,
  SE_ALGORITHM_SHA,
  SE_ALGORITHM_SHA224,
  SE_ALGORITHM_SHA256,
  SE_ALGORITHM_SHA384,
  SE_ALGORITHM_SHA512,
  SE_ALGORITHM_SIZE,
};

enum se_lock_zone_e
{
  SE_LOCK_CONFIG = 0,
  SE_LOCK_DATA,
};

/* Unique ID, padded with zeros if the ID of the device is shorter */

struct se_uid_s
{
  uint8_t uid[SE_UID_SIZE];
};

struct se_generate_keypair_s
{
  uint32_t id;
  enum se_asym_cipher_type_e cipher;
};

struct se_key_store_entry_s
{
  uint32_t id;
  enum se_asym_cipher_type_e cipher;
};

struct se_buffer_s
{
  FAR uint8_t *buffer;
  size_t buffer_size;
  size_t buffer_content_size;
};

struct se_key_transmission_s
{
  struct se_key_store_entry_s entry;
  struct se_buffer_s content;
};

struct se_derive_key_s
{
  uint32_t private_key_id;
  uint32_t public_key_id;
  struct se_buffer_s content;
};

struct se_signature_s
{
  uint32_t key_id;
  enum se_algorithm_e algorithm;
  struct se_buffer_s tbs;
  struct se_buffer_s signature;
};

/* Lock a zone for ever.  The lock of the configuration is refused if the
 * device does not hold the given content.
 */

struct se_lock_s
{
  enum se_lock_zone_e zone;
  struct se_buffer_s content;
};

#endif /* __INCLUDE_NUTTX_CRYPTO_SE_H */
