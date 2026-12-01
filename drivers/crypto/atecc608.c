/****************************************************************************
 * drivers/crypto/atecc608.c
 *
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

/* Character driver for the Microchip ATECC608 secure element, with the
 * IOCTL commands of nuttx/crypto/se.h.  read() returns random bytes.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/param.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <errno.h>
#include <assert.h>

#include <nuttx/arch.h>
#include <nuttx/debug.h>
#include <nuttx/kmalloc.h>
#include <nuttx/mutex.h>
#include <nuttx/sched.h>
#include <nuttx/fs/fs.h>
#include <nuttx/i2c/i2c_master.h>
#include <nuttx/crypto/atecc608.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define ATECC608_I2C_FREQ        400000

/* The wake token is a low pulse on SDA of at least 60 us: a write to the
 * general call address at 100 kHz.
 */

#define ATECC608_WAKE_FREQ       100000
#define ATECC608_WAKE_DELAY_US   1500
#define ATECC608_WAKE_RETRIES    3

/* Word addresses */

#define ATECC608_WA_SLEEP        0x01
#define ATECC608_WA_COMMAND      0x03

/* Commands */

#define ATECC608_OP_READ         0x02
#define ATECC608_OP_WRITE        0x12
#define ATECC608_OP_NONCE        0x16
#define ATECC608_OP_LOCK         0x17
#define ATECC608_OP_RANDOM       0x1b
#define ATECC608_OP_INFO         0x30
#define ATECC608_OP_GENKEY       0x40
#define ATECC608_OP_SIGN         0x41
#define ATECC608_OP_ECDH         0x43
#define ATECC608_OP_VERIFY       0x45

/* Param1 of the commands */

#define ATECC608_ZONE_CONFIG     0x00
#define ATECC608_ZONE_DATA       0x02
#define ATECC608_ZONE_BLOCK      0x80  /* Access a block, else a word */
#define ATECC608_LOCK_CONFIG     0x00  /* Config zone, check the CRC */
#define ATECC608_LOCK_DATA       0x81  /* Data and OTP zones, no CRC */
#define ATECC608_NONCE_PASS      0x03  /* Load the input in TempKey */
#define ATECC608_GENKEY_PUBLIC   0x00
#define ATECC608_GENKEY_PRIVATE  0x04
#define ATECC608_SIGN_EXTERNAL   0x80
#define ATECC608_ECDH_SLOT       0x00  /* Key in a slot, output in clear */
#define ATECC608_VERIFY_EXTERNAL 0x02

#define ATECC608_VERIFY_P256     0x0004  /* Param2 of Verify */

/* Maximum execution times in ms, with the slowest clock divider */

#define ATECC608_TIME_READ       5
#define ATECC608_TIME_WRITE      45
#define ATECC608_TIME_NONCE      20
#define ATECC608_TIME_LOCK       35
#define ATECC608_TIME_RANDOM     23
#define ATECC608_TIME_INFO       5
#define ATECC608_TIME_GENKEY     653
#define ATECC608_TIME_SIGN       665
#define ATECC608_TIME_ECDH       531
#define ATECC608_TIME_VERIFY     1085

/* The device does not acknowledge while it executes a command */

#define ATECC608_POLL_MS         2

#define ATECC608_BLOCK_SIZE      32
#define ATECC608_WORD_SIZE       4
#define ATECC608_KEY_SIZE        32
#define ATECC608_PUBKEY_SIZE     64

/* A public key stored in a slot: 4 pad bytes, X, 4 pad bytes, Y */

#define ATECC608_PUBKEY_SLOT_SIZE 72
#define ATECC608_PUBKEY_X        4
#define ATECC608_PUBKEY_Y        40

#define ATECC608_SIG_SIZE        64
#define ATECC608_DER_SIZE        72    /* Maximum size of a DER signature */
#define ATECC608_DATA_MAX        128   /* Data of a command */
#define ATECC608_NSLOTS          16

/* Count, data and CRC of a response */

#define ATECC608_RSP_SIZE(n)     (1 + (n) + 2)

/* Config zone.  Bytes 0-15 and 84-87 cannot be written. */

#define CONFIG_SN03              0
#define CONFIG_SN48              8
#define CONFIG_WRITE_START       16
#define CONFIG_I2C_ADDRESS       16
#define CONFIG_NOWRITE           84
#define CONFIG_LOCKVALUE         86
#define CONFIG_LOCKCONFIG        87
#define CONFIG_KEYCONFIG         96
#define CONFIG_UNLOCKED          0x55
#define KEYCONFIG_PRIVATE        (1 << 0)

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct atecc608_dev_s
{
  FAR struct i2c_master_s *i2c;    /* I2C interface */
  uint8_t                  addr;   /* I2C address */
  mutex_t                  lock;   /* Exclusive access */

  /* Copy of the config zone */

  uint8_t                  config[ATECC608_CONFIG_SIZE];
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static ssize_t atecc608_read(FAR struct file *filep, FAR char *buffer,
                             size_t buflen);
static int atecc608_ioctl(FAR struct file *filep, int cmd,
                          unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct file_operations g_atecc608_fops =
{
  NULL,            /* open */
  NULL,            /* close */
  atecc608_read,   /* read */
  NULL,            /* write */
  NULL,            /* seek */
  atecc608_ioctl,  /* ioctl */
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: atecc608_i2c_config
 *
 * Description:
 *   Fill an I2C configuration.
 *
 ****************************************************************************/

static void atecc608_i2c_config(FAR struct i2c_config_s *config,
                                uint32_t frequency, uint8_t address)
{
  config->frequency = frequency;
  config->address   = address;
  config->addrlen   = 7;
}

/****************************************************************************
 * Name: atecc608_crc16
 *
 * Description:
 *   CRC-16 of a packet, polynomial 0x8005, data bits LSB first.
 *
 ****************************************************************************/

static uint16_t atecc608_crc16(FAR const uint8_t *data, size_t len)
{
  uint16_t crc = 0;
  size_t i;

  for (i = 0; i < len; i++)
    {
      uint8_t shift;

      for (shift = 0x01; shift != 0; shift <<= 1)
        {
          bool dbit = (data[i] & shift) != 0;
          bool cbit = (crc & 0x8000) != 0;

          crc <<= 1;
          if (dbit != cbit)
            {
              crc ^= 0x8005;
            }
        }
    }

  return crc;
}

/****************************************************************************
 * Name: atecc608_wakeup
 *
 * Description:
 *   Send the wake token and check the wake response.
 *
 ****************************************************************************/

static int atecc608_wakeup(FAR struct atecc608_dev_s *priv)
{
  struct i2c_config_s config;
  uint8_t response[4];
  uint8_t token = 0;
  int retries;
  int ret = -EIO;

  for (retries = 0; retries < ATECC608_WAKE_RETRIES; retries++)
    {
      /* The device does not acknowledge the wake token */

      atecc608_i2c_config(&config, ATECC608_WAKE_FREQ, 0);
      i2c_write(priv->i2c, &config, &token, 1);
      up_udelay(ATECC608_WAKE_DELAY_US);

      atecc608_i2c_config(&config, ATECC608_I2C_FREQ, priv->addr);
      ret = i2c_read(priv->i2c, &config, response, sizeof(response));
      if (ret >= 0 && response[0] == 0x04 && response[1] == 0x11 &&
          response[2] == 0x33 && response[3] == 0x43)
        {
          return OK;
        }
    }

  crypterr("ERROR: wake failed: %d\n", ret);
  return -EIO;
}

/****************************************************************************
 * Name: atecc608_sleep
 *
 * Description:
 *   Put the device to sleep.  TempKey is lost.
 *
 ****************************************************************************/

static void atecc608_sleep(FAR struct atecc608_dev_s *priv)
{
  struct i2c_config_s config;
  uint8_t wa = ATECC608_WA_SLEEP;

  atecc608_i2c_config(&config, ATECC608_I2C_FREQ, priv->addr);
  i2c_write(priv->i2c, &config, &wa, 1);
}

/****************************************************************************
 * Name: atecc608_exec
 *
 * Description:
 *   Send a command to the awake device and read its response.  A response
 *   of 4 bytes is a status.
 *
 ****************************************************************************/

static int atecc608_exec(FAR struct atecc608_dev_s *priv, uint8_t opcode,
                         uint8_t param1, uint16_t param2,
                         FAR const uint8_t *data, size_t datalen,
                         unsigned int exectime, FAR uint8_t *response,
                         size_t resplen)
{
  struct i2c_config_s config;
  uint8_t packet[8 + ATECC608_DATA_MAX];
  unsigned int elapsed;
  uint16_t crc;
  uint8_t len;
  int ret;

  DEBUGASSERT(datalen <= ATECC608_DATA_MAX);

  packet[0] = ATECC608_WA_COMMAND;
  packet[1] = 7 + datalen;          /* Count */
  packet[2] = opcode;
  packet[3] = param1;
  packet[4] = param2 & 0xff;
  packet[5] = param2 >> 8;

  if (datalen > 0)
    {
      memcpy(&packet[6], data, datalen);
    }

  crc                 = atecc608_crc16(&packet[1], 5 + datalen);
  packet[6 + datalen] = crc & 0xff;
  packet[7 + datalen] = crc >> 8;

  atecc608_i2c_config(&config, ATECC608_I2C_FREQ, priv->addr);
  ret = i2c_write(priv->i2c, &config, packet, 8 + datalen);
  if (ret < 0)
    {
      return ret;
    }

  for (elapsed = 0; ; elapsed += ATECC608_POLL_MS)
    {
      nxsched_usleep(ATECC608_POLL_MS * USEC_PER_MSEC);

      ret = i2c_read(priv->i2c, &config, response, resplen);
      if (ret >= 0)
        {
          break;
        }

      if (elapsed >= exectime)
        {
          crypterr("ERROR: no response to 0x%02x: %d\n", opcode, ret);
          return -ETIMEDOUT;
        }
    }

  len = response[0];
  if (len < 4 || len > resplen)
    {
      crypterr("ERROR: bad response to 0x%02x\n", opcode);
      return -EIO;
    }

  crc = atecc608_crc16(response, len - 2);
  if (response[len - 2] != (crc & 0xff) || response[len - 1] != crc >> 8)
    {
      crypterr("ERROR: bad CRC in the response to 0x%02x\n", opcode);
      return -EIO;
    }

  if (len == 4 && response[1] != 0)
    {
      crypterr("ERROR: command 0x%02x failed: 0x%02x\n", opcode,
               response[1]);
      return -EIO;
    }

  return len == resplen ? OK : -EIO;
}

/****************************************************************************
 * Name: atecc608_command
 *
 * Description:
 *   Wake the device, send a command, read its response and put the device
 *   to sleep.
 *
 ****************************************************************************/

static int atecc608_command(FAR struct atecc608_dev_s *priv, uint8_t opcode,
                            uint8_t param1, uint16_t param2,
                            FAR const uint8_t *data, size_t datalen,
                            unsigned int exectime, FAR uint8_t *response,
                            size_t resplen)
{
  int ret;

  ret = atecc608_wakeup(priv);
  if (ret < 0)
    {
      return ret;
    }

  ret = atecc608_exec(priv, opcode, param1, param2, data, datalen, exectime,
                      response, resplen);
  atecc608_sleep(priv);
  return ret;
}

/****************************************************************************
 * Name: atecc608_read_zone
 *
 * Description:
 *   Read a word or a block of a zone.
 *
 ****************************************************************************/

static int atecc608_read_zone(FAR struct atecc608_dev_s *priv, uint8_t zone,
                              uint16_t addr, FAR uint8_t *data, size_t len)
{
  uint8_t response[ATECC608_RSP_SIZE(ATECC608_BLOCK_SIZE)];
  int ret;

  if (len == ATECC608_BLOCK_SIZE)
    {
      zone |= ATECC608_ZONE_BLOCK;
    }

  ret = atecc608_command(priv, ATECC608_OP_READ, zone, addr, NULL, 0,
                         ATECC608_TIME_READ, response,
                         ATECC608_RSP_SIZE(len));
  if (ret >= 0)
    {
      memcpy(data, &response[1], len);
    }

  explicit_bzero(response, sizeof(response));
  return ret;
}

/****************************************************************************
 * Name: atecc608_write_zone
 *
 * Description:
 *   Write a word or a block of a zone.
 *
 ****************************************************************************/

static int atecc608_write_zone(FAR struct atecc608_dev_s *priv, uint8_t zone,
                               uint16_t addr, FAR const uint8_t *data,
                               size_t len)
{
  uint8_t response[4];

  if (len == ATECC608_BLOCK_SIZE)
    {
      zone |= ATECC608_ZONE_BLOCK;
    }

  return atecc608_command(priv, ATECC608_OP_WRITE, zone, addr, data, len,
                          ATECC608_TIME_WRITE, response, sizeof(response));
}

/****************************************************************************
 * Name: atecc608_read_config
 *
 * Description:
 *   Read the config zone.
 *
 ****************************************************************************/

static int atecc608_read_config(FAR struct atecc608_dev_s *priv,
                                FAR uint8_t *config)
{
  int block;
  int ret;

  for (block = 0; block < ATECC608_CONFIG_SIZE / ATECC608_BLOCK_SIZE;
       block++)
    {
      ret = atecc608_read_zone(priv, ATECC608_ZONE_CONFIG, block << 3,
                               config + block * ATECC608_BLOCK_SIZE,
                               ATECC608_BLOCK_SIZE);
      if (ret < 0)
        {
          return ret;
        }
    }

  return OK;
}

/****************************************************************************
 * Name: atecc608_check_config
 *
 * Description:
 *   Update the copy of the config zone and check that it holds the
 *   writable bytes of a config.
 *
 ****************************************************************************/

static int atecc608_check_config(FAR struct atecc608_dev_s *priv,
                                 FAR const uint8_t *config)
{
  int ret;

  ret = atecc608_read_config(priv, priv->config);
  if (ret < 0)
    {
      return ret;
    }

  if (memcmp(priv->config + CONFIG_WRITE_START, config + CONFIG_WRITE_START,
             CONFIG_NOWRITE - CONFIG_WRITE_START) != 0 ||
      memcmp(priv->config + CONFIG_NOWRITE + ATECC608_WORD_SIZE,
             config + CONFIG_NOWRITE + ATECC608_WORD_SIZE,
             ATECC608_CONFIG_SIZE - CONFIG_NOWRITE - ATECC608_WORD_SIZE)
      != 0)
    {
      return -EINVAL;
    }

  return OK;
}

/****************************************************************************
 * Name: atecc608_write_config
 *
 * Description:
 *   Write the writable bytes of the unlocked config zone and read them
 *   back.
 *
 ****************************************************************************/

static int atecc608_write_config(FAR struct atecc608_dev_s *priv,
                                 FAR const uint8_t *config)
{
  int check;
  int ret = OK;
  int i;

  if (priv->config[CONFIG_LOCKCONFIG] != CONFIG_UNLOCKED)
    {
      return -EACCES;
    }

  /* The device would not answer any more at the address of the driver */

  if (config[CONFIG_I2C_ADDRESS] != priv->config[CONFIG_I2C_ADDRESS])
    {
      return -EINVAL;
    }

  for (i = CONFIG_WRITE_START; i < ATECC608_CONFIG_SIZE && ret >= 0;
       i += ATECC608_WORD_SIZE)
    {
      if (i == CONFIG_NOWRITE)
        {
          continue;
        }

      ret = atecc608_write_zone(priv, ATECC608_ZONE_CONFIG,
                                i / ATECC608_WORD_SIZE, &config[i],
                                ATECC608_WORD_SIZE);
    }

  /* Update the copy of the config zone also after an error */

  check = atecc608_check_config(priv, config);
  if (ret < 0)
    {
      return ret;
    }

  return check == -EINVAL ? -EIO : check;
}

#ifdef CONFIG_DEV_ATECC608_LOCK
/****************************************************************************
 * Name: atecc608_lock
 *
 * Description:
 *   Lock the config zone if it holds the expected config (the device
 *   checks the CRC of the zone again), or lock the data and OTP zones.
 *   This cannot be undone.
 *
 ****************************************************************************/

static int atecc608_lock(FAR struct atecc608_dev_s *priv,
                         FAR const struct se_lock_s *args)
{
  uint8_t response[4];
  uint16_t crc = 0;
  uint8_t mode;
  int lockbyte;
  int ret;

  if (args->zone == SE_LOCK_CONFIG)
    {
      if (priv->config[CONFIG_LOCKCONFIG] != CONFIG_UNLOCKED)
        {
          return -EACCES;
        }

      if (args->content.buffer == NULL ||
          args->content.buffer_content_size != ATECC608_CONFIG_SIZE)
        {
          return -EINVAL;
        }

      ret = atecc608_check_config(priv, args->content.buffer);
      if (ret < 0)
        {
          return ret;
        }

      mode     = ATECC608_LOCK_CONFIG;
      lockbyte = CONFIG_LOCKCONFIG;
      crc      = atecc608_crc16(priv->config, ATECC608_CONFIG_SIZE);
    }
  else if (args->zone == SE_LOCK_DATA)
    {
      if (priv->config[CONFIG_LOCKCONFIG] == CONFIG_UNLOCKED ||
          priv->config[CONFIG_LOCKVALUE] != CONFIG_UNLOCKED)
        {
          return -EACCES;
        }

      mode     = ATECC608_LOCK_DATA;
      lockbyte = CONFIG_LOCKVALUE;
    }
  else
    {
      return -EINVAL;
    }

  ret = atecc608_command(priv, ATECC608_OP_LOCK, mode, crc, NULL, 0,
                         ATECC608_TIME_LOCK, response, sizeof(response));
  if (ret < 0)
    {
      return ret;
    }

  priv->config[lockbyte] = 0;
  return OK;
}
#endif

/****************************************************************************
 * Name: atecc608_slot_size
 *
 * Description:
 *   Return the size of a slot in bytes.
 *
 ****************************************************************************/

static size_t atecc608_slot_size(uint32_t slot)
{
  if (slot < 8)
    {
      return 36;
    }

  return slot == 8 ? 416 : 72;
}

/****************************************************************************
 * Name: atecc608_slot_io
 *
 * Description:
 *   Read or write the first bytes of a slot.  Blocks are written at once,
 *   padded with zeros.  A partial block at the end of the slot can only be
 *   read by words.
 *
 ****************************************************************************/

static int atecc608_slot_io(FAR struct atecc608_dev_s *priv, bool write,
                            uint32_t slot, FAR uint8_t *buffer, size_t len)
{
  uint8_t data[ATECC608_BLOCK_SIZE];
  uint16_t addr;
  size_t size;
  size_t pos;
  size_t n;
  int ret = OK;

  if (buffer == NULL || slot >= ATECC608_NSLOTS ||
      len > atecc608_slot_size(slot))
    {
      return -EINVAL;
    }

  size = atecc608_slot_size(slot);

  for (pos = 0; pos < len && ret >= 0; pos += n)
    {
      n = ATECC608_BLOCK_SIZE;
      if (!write && size - pos < ATECC608_BLOCK_SIZE)
        {
          n = ATECC608_WORD_SIZE;
        }

      addr = (slot << 3) | ((pos / ATECC608_BLOCK_SIZE) << 8) |
             ((pos % ATECC608_BLOCK_SIZE) / ATECC608_WORD_SIZE);

      if (write)
        {
          memset(data, 0, n);
          memcpy(data, buffer + pos, MIN(n, len - pos));
          ret = atecc608_write_zone(priv, ATECC608_ZONE_DATA, addr, data, n);
        }
      else
        {
          ret = atecc608_read_zone(priv, ATECC608_ZONE_DATA, addr, data, n);
          if (ret >= 0)
            {
              memcpy(buffer + pos, data, MIN(n, len - pos));
            }
        }
    }

  explicit_bzero(data, sizeof(data));
  return ret;
}

/****************************************************************************
 * Name: atecc608_pubkey
 *
 * Description:
 *   Return the public key (X, Y) of the private key in a slot, or the
 *   public key stored in a slot (4 pad bytes, X, 4 pad bytes, Y).
 *
 ****************************************************************************/

static int atecc608_pubkey(FAR struct atecc608_dev_s *priv, uint32_t slot,
                           FAR uint8_t *pubkey)
{
  uint8_t response[ATECC608_RSP_SIZE(ATECC608_PUBKEY_SIZE)];
  uint8_t stored[ATECC608_PUBKEY_SLOT_SIZE];
  int ret;

  if (slot >= ATECC608_NSLOTS)
    {
      return -EINVAL;
    }

  if ((priv->config[CONFIG_KEYCONFIG + 2 * slot] & KEYCONFIG_PRIVATE) == 0)
    {
      ret = atecc608_slot_io(priv, false, slot, stored, sizeof(stored));
      if (ret < 0)
        {
          return ret;
        }

      memcpy(pubkey, &stored[ATECC608_PUBKEY_X], ATECC608_KEY_SIZE);
      memcpy(pubkey + ATECC608_KEY_SIZE, &stored[ATECC608_PUBKEY_Y],
             ATECC608_KEY_SIZE);
      return OK;
    }

  ret = atecc608_command(priv, ATECC608_OP_GENKEY, ATECC608_GENKEY_PUBLIC,
                         slot, NULL, 0, ATECC608_TIME_GENKEY, response,
                         sizeof(response));
  if (ret < 0)
    {
      return ret;
    }

  memcpy(pubkey, &response[1], ATECC608_PUBKEY_SIZE);
  return OK;
}

/****************************************************************************
 * Name: atecc608_der_put_int
 *
 * Description:
 *   Encode a 32-byte unsigned integer as an ASN.1 DER INTEGER.
 *
 ****************************************************************************/

static size_t atecc608_der_put_int(FAR uint8_t *der, FAR const uint8_t *val)
{
  size_t len = ATECC608_KEY_SIZE;
  size_t n = 0;

  while (len > 1 && *val == 0)
    {
      val++;
      len--;
    }

  der[n++] = 0x02;

  if ((*val & 0x80) != 0)
    {
      der[n++] = len + 1;
      der[n++] = 0;
    }
  else
    {
      der[n++] = len;
    }

  memcpy(&der[n], val, len);
  return n + len;
}

/****************************************************************************
 * Name: atecc608_der_get_int
 *
 * Description:
 *   Decode an ASN.1 DER INTEGER to a 32-byte unsigned integer.
 *
 ****************************************************************************/

static int atecc608_der_get_int(FAR const uint8_t **der, FAR size_t *derlen,
                                FAR uint8_t *val)
{
  FAR const uint8_t *ptr = *der;
  size_t len;

  if (*derlen < 2 || ptr[0] != 0x02 || ptr[1] == 0 || ptr[1] >= 0x80 ||
      ptr[1] > *derlen - 2)
    {
      return -EINVAL;
    }

  len      = ptr[1];
  ptr     += 2;
  *der     = ptr + len;
  *derlen -= 2 + len;

  while (len > ATECC608_KEY_SIZE)
    {
      if (*ptr != 0)
        {
          return -EINVAL;
        }

      ptr++;
      len--;
    }

  memset(val, 0, ATECC608_KEY_SIZE - len);
  memcpy(val + ATECC608_KEY_SIZE - len, ptr, len);
  return OK;
}

/****************************************************************************
 * Name: atecc608_der_to_sig
 *
 * Description:
 *   Decode an ASN.1 DER signature to (R, S).
 *
 ****************************************************************************/

static int atecc608_der_to_sig(FAR const uint8_t *der, size_t derlen,
                               FAR uint8_t *sig)
{
  int ret;

  if (der == NULL || derlen < 2 || der[0] != 0x30 || der[1] != derlen - 2)
    {
      return -EINVAL;
    }

  der    += 2;
  derlen -= 2;

  ret = atecc608_der_get_int(&der, &derlen, sig);
  if (ret < 0)
    {
      return ret;
    }

  ret = atecc608_der_get_int(&der, &derlen, sig + ATECC608_KEY_SIZE);
  if (ret < 0)
    {
      return ret;
    }

  return derlen == 0 ? OK : -EINVAL;
}

/****************************************************************************
 * Name: atecc608_digest_command
 *
 * Description:
 *   Load a digest in TempKey and send the command that uses it.
 *
 ****************************************************************************/

static int atecc608_digest_command(FAR struct atecc608_dev_s *priv,
                                   FAR const struct se_buffer_s *digest,
                                   uint8_t opcode, uint8_t param1,
                                   uint16_t param2, FAR const uint8_t *data,
                                   size_t datalen, unsigned int exectime,
                                   FAR uint8_t *response, size_t resplen)
{
  uint8_t status[4];
  int ret;

  if (digest->buffer == NULL ||
      digest->buffer_content_size != ATECC608_KEY_SIZE)
    {
      return -EINVAL;
    }

  ret = atecc608_wakeup(priv);
  if (ret < 0)
    {
      return ret;
    }

  ret = atecc608_exec(priv, ATECC608_OP_NONCE, ATECC608_NONCE_PASS, 0,
                      digest->buffer, ATECC608_KEY_SIZE, ATECC608_TIME_NONCE,
                      status, sizeof(status));
  if (ret >= 0)
    {
      ret = atecc608_exec(priv, opcode, param1, param2, data, datalen,
                          exectime, response, resplen);
    }

  atecc608_sleep(priv);
  return ret;
}

/****************************************************************************
 * Name: atecc608_generate_keypair
 ****************************************************************************/

static int atecc608_generate_keypair(FAR struct atecc608_dev_s *priv,
                                FAR const struct se_generate_keypair_s *args)
{
  uint8_t response[ATECC608_RSP_SIZE(ATECC608_PUBKEY_SIZE)];

  if (args->id >= ATECC608_NSLOTS ||
      args->cipher != SE_ASYM_CIPHER_EC_NIST_P_256)
    {
      return -EINVAL;
    }

  return atecc608_command(priv, ATECC608_OP_GENKEY, ATECC608_GENKEY_PRIVATE,
                          args->id, NULL, 0, ATECC608_TIME_GENKEY, response,
                          sizeof(response));
}

/****************************************************************************
 * Name: atecc608_get_key
 ****************************************************************************/

static int atecc608_get_key(FAR struct atecc608_dev_s *priv,
                            FAR struct se_key_transmission_s *args)
{
  int ret;

  if (args->content.buffer == NULL ||
      args->content.buffer_size < 1 + ATECC608_PUBKEY_SIZE)
    {
      return -EINVAL;
    }

  ret = atecc608_pubkey(priv, args->entry.id, args->content.buffer + 1);
  if (ret < 0)
    {
      return ret;
    }

  args->content.buffer[0]           = 0x04;
  args->content.buffer_content_size = 1 + ATECC608_PUBKEY_SIZE;
  return OK;
}

/****************************************************************************
 * Name: atecc608_set_key
 ****************************************************************************/

static int atecc608_set_key(FAR struct atecc608_dev_s *priv,
                            FAR const struct se_key_transmission_s *args)
{
  uint8_t stored[ATECC608_PUBKEY_SLOT_SIZE];

  if (args->content.buffer == NULL ||
      args->content.buffer_content_size != 1 + ATECC608_PUBKEY_SIZE ||
      args->content.buffer[0] != 0x04)
    {
      return -EINVAL;
    }

  memset(stored, 0, sizeof(stored));
  memcpy(&stored[ATECC608_PUBKEY_X], args->content.buffer + 1,
         ATECC608_KEY_SIZE);
  memcpy(&stored[ATECC608_PUBKEY_Y],
         args->content.buffer + 1 + ATECC608_KEY_SIZE, ATECC608_KEY_SIZE);

  return atecc608_slot_io(priv, true, args->entry.id, stored,
                          sizeof(stored));
}

/****************************************************************************
 * Name: atecc608_get_data
 ****************************************************************************/

static int atecc608_get_data(FAR struct atecc608_dev_s *priv,
                             FAR struct se_key_transmission_s *args)
{
  size_t len;
  int ret;

  if (args->entry.id >= ATECC608_NSLOTS)
    {
      return -EINVAL;
    }

  len = MIN(args->content.buffer_size, atecc608_slot_size(args->entry.id));
  ret = atecc608_slot_io(priv, false, args->entry.id, args->content.buffer,
                         len);
  if (ret < 0)
    {
      return ret;
    }

  args->content.buffer_content_size = len;
  return OK;
}

/****************************************************************************
 * Name: atecc608_create_signature
 ****************************************************************************/

static int atecc608_create_signature(FAR struct atecc608_dev_s *priv,
                                     FAR struct se_signature_s *args)
{
  uint8_t response[ATECC608_RSP_SIZE(ATECC608_SIG_SIZE)];
  FAR uint8_t *der = args->signature.buffer;
  size_t len;
  int ret;

  if (args->key_id >= ATECC608_NSLOTS || args->signature.buffer == NULL ||
      args->signature.buffer_size < ATECC608_DER_SIZE)
    {
      return -EINVAL;
    }

  ret = atecc608_digest_command(priv, &args->tbs, ATECC608_OP_SIGN,
                                ATECC608_SIGN_EXTERNAL, args->key_id, NULL,
                                0, ATECC608_TIME_SIGN, response,
                                sizeof(response));
  if (ret < 0)
    {
      return ret;
    }

  len  = 2;
  len += atecc608_der_put_int(&der[len], &response[1]);
  len += atecc608_der_put_int(&der[len], &response[1 + ATECC608_KEY_SIZE]);

  der[0] = 0x30;
  der[1] = len - 2;

  args->signature.buffer_content_size = len;
  return OK;
}

/****************************************************************************
 * Name: atecc608_verify_signature
 ****************************************************************************/

static int atecc608_verify_signature(FAR struct atecc608_dev_s *priv,
                                     FAR const struct se_signature_s *args)
{
  uint8_t data[ATECC608_SIG_SIZE + ATECC608_PUBKEY_SIZE];
  uint8_t response[4];
  int ret;

  ret = atecc608_der_to_sig(args->signature.buffer,
                            args->signature.buffer_content_size, data);
  if (ret < 0)
    {
      return ret;
    }

  ret = atecc608_pubkey(priv, args->key_id, &data[ATECC608_SIG_SIZE]);
  if (ret < 0)
    {
      return ret;
    }

  return atecc608_digest_command(priv, &args->tbs, ATECC608_OP_VERIFY,
                                 ATECC608_VERIFY_EXTERNAL,
                                 ATECC608_VERIFY_P256, data, sizeof(data),
                                 ATECC608_TIME_VERIFY, response,
                                 sizeof(response));
}

/****************************************************************************
 * Name: atecc608_derive_key
 ****************************************************************************/

static int atecc608_derive_key(FAR struct atecc608_dev_s *priv,
                               FAR struct se_derive_key_s *args)
{
  uint8_t response[ATECC608_RSP_SIZE(ATECC608_KEY_SIZE)];
  uint8_t pubkey[ATECC608_PUBKEY_SIZE];
  int ret;

  if (args->private_key_id >= ATECC608_NSLOTS ||
      args->content.buffer == NULL ||
      args->content.buffer_size < ATECC608_KEY_SIZE)
    {
      return -EINVAL;
    }

  ret = atecc608_pubkey(priv, args->public_key_id, pubkey);
  if (ret < 0)
    {
      return ret;
    }

  ret = atecc608_command(priv, ATECC608_OP_ECDH, ATECC608_ECDH_SLOT,
                         args->private_key_id, pubkey, sizeof(pubkey),
                         ATECC608_TIME_ECDH, response, sizeof(response));
  if (ret >= 0)
    {
      memcpy(args->content.buffer, &response[1], ATECC608_KEY_SIZE);
      args->content.buffer_content_size = ATECC608_KEY_SIZE;
    }

  explicit_bzero(response, sizeof(response));
  return ret;
}

/****************************************************************************
 * Name: atecc608_read
 *
 * Description:
 *   Return random bytes from the TRNG.
 *
 ****************************************************************************/

static ssize_t atecc608_read(FAR struct file *filep, FAR char *buffer,
                             size_t buflen)
{
  FAR struct inode *inode = filep->f_inode;
  FAR struct atecc608_dev_s *priv = inode->i_private;
  uint8_t response[ATECC608_RSP_SIZE(ATECC608_BLOCK_SIZE)];
  size_t nread = 0;
  int ret;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  /* With the config zone unlocked the Random command returns a fixed
   * pattern.
   */

  if (priv->config[CONFIG_LOCKCONFIG] == CONFIG_UNLOCKED)
    {
      ret = -EACCES;
    }

  while (ret >= 0 && nread < buflen)
    {
      size_t n = MIN(buflen - nread, ATECC608_BLOCK_SIZE);

      ret = atecc608_command(priv, ATECC608_OP_RANDOM, 0, 0, NULL, 0,
                             ATECC608_TIME_RANDOM, response,
                             sizeof(response));
      if (ret >= 0)
        {
          memcpy(buffer + nread, &response[1], n);
          nread += n;
        }
    }

  explicit_bzero(response, sizeof(response));
  nxmutex_unlock(&priv->lock);
  return nread > 0 ? nread : ret;
}

/****************************************************************************
 * Name: atecc608_ioctl
 ****************************************************************************/

static int atecc608_ioctl(FAR struct file *filep, int cmd,
                          unsigned long arg)
{
  FAR struct inode *inode = filep->f_inode;
  FAR struct atecc608_dev_s *priv = inode->i_private;
  FAR struct se_key_transmission_s *transmission;
  FAR struct atecc608_info_s *info;
  FAR struct se_buffer_s *buffer;
  FAR struct se_uid_s *uid;
  uint8_t response[ATECC608_RSP_SIZE(ATECC608_REVISION_SIZE)];
  int ret;

  if (cmd == SEIOC_DELETE_KEY)
    {
      /* A key cannot be deleted, only replaced */

      return -ENOTSUP;
    }

  if (arg == 0)
    {
      return -EINVAL;
    }

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  switch (cmd)
    {
      case SEIOC_GET_INFO:
        info = (FAR struct atecc608_info_s *)arg;
        ret  = atecc608_command(priv, ATECC608_OP_INFO, 0, 0, NULL, 0,
                                ATECC608_TIME_INFO, response,
                                sizeof(response));
        if (ret >= 0)
          {
            memcpy(info->revision, &response[1], ATECC608_REVISION_SIZE);
          }
        break;

      case SEIOC_GET_UID:
        uid = (FAR struct se_uid_s *)arg;
        memset(uid, 0, sizeof(*uid));
        memcpy(uid->uid, &priv->config[CONFIG_SN03], 4);
        memcpy(uid->uid + 4, &priv->config[CONFIG_SN48], 5);
        break;

      case SEIOC_GENERATE_KEYPAIR:
        ret = atecc608_generate_keypair(priv,
                                (FAR struct se_generate_keypair_s *)arg);
        break;

      case SEIOC_SET_KEY:
        ret = atecc608_set_key(priv,
                               (FAR struct se_key_transmission_s *)arg);
        break;

      case SEIOC_GET_KEY:
        ret = atecc608_get_key(priv,
                               (FAR struct se_key_transmission_s *)arg);
        break;

      case SEIOC_SET_DATA:
        transmission = (FAR struct se_key_transmission_s *)arg;
        ret = atecc608_slot_io(priv, true, transmission->entry.id,
                               transmission->content.buffer,
                               transmission->content.buffer_content_size);
        break;

      case SEIOC_GET_DATA:
        ret = atecc608_get_data(priv,
                                (FAR struct se_key_transmission_s *)arg);
        break;

      case SEIOC_CREATE_SIGNATURE:
        ret = atecc608_create_signature(priv,
                                        (FAR struct se_signature_s *)arg);
        break;

      case SEIOC_VERIFY_SIGNATURE:
        ret = atecc608_verify_signature(priv,
                                        (FAR struct se_signature_s *)arg);
        break;

      case SEIOC_DERIVE_SYMM_KEY:
        ret = atecc608_derive_key(priv, (FAR struct se_derive_key_s *)arg);
        break;

      case SEIOC_GET_CONFIG:
        buffer = (FAR struct se_buffer_s *)arg;
        if (buffer->buffer == NULL ||
            buffer->buffer_size < ATECC608_CONFIG_SIZE)
          {
            ret = -EINVAL;
            break;
          }

        ret = atecc608_read_config(priv, priv->config);
        if (ret >= 0)
          {
            memcpy(buffer->buffer, priv->config, ATECC608_CONFIG_SIZE);
            buffer->buffer_content_size = ATECC608_CONFIG_SIZE;
          }
        break;

      case SEIOC_SET_CONFIG:
        buffer = (FAR struct se_buffer_s *)arg;
        if (buffer->buffer == NULL ||
            buffer->buffer_content_size != ATECC608_CONFIG_SIZE)
          {
            ret = -EINVAL;
            break;
          }

        ret = atecc608_write_config(priv, buffer->buffer);
        break;

#ifdef CONFIG_DEV_ATECC608_LOCK
      case SEIOC_LOCK:
        ret = atecc608_lock(priv, (FAR struct se_lock_s *)arg);
        break;
#endif

      default:
        ret = -ENOTTY;
        break;
    }

  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: atecc608_register
 *
 * Description:
 *   Register the ATECC608 character device.
 *
 ****************************************************************************/

int atecc608_register(FAR const char *devpath, FAR struct i2c_master_s *i2c,
                      uint8_t addr)
{
  FAR struct atecc608_dev_s *priv;
  int ret;

  DEBUGASSERT(devpath != NULL && i2c != NULL);

  priv = kmm_zalloc(sizeof(struct atecc608_dev_s));
  if (priv == NULL)
    {
      return -ENOMEM;
    }

  priv->i2c  = i2c;
  priv->addr = addr;
  nxmutex_init(&priv->lock);

  /* Check that the device answers and read the lock state */

  ret = atecc608_read_config(priv, priv->config);
  if (ret < 0)
    {
      crypterr("ERROR: ATECC608 not found: %d\n", ret);
      goto errout;
    }

  ret = register_driver(devpath, &g_atecc608_fops, 0600, priv);
  if (ret < 0)
    {
      goto errout;
    }

  return OK;

errout:
  nxmutex_destroy(&priv->lock);
  kmm_free(priv);
  return ret;
}
