/****************************************************************************
 * include/nuttx/wireless/ioctl.h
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

/* This file includes common definitions to be used in all wireless
 * character drivers (when applicable).
 */

#ifndef __INCLUDE_NUTTX_WIRELESS_IOCTL_H
#define __INCLUDE_NUTTX_WIRELESS_IOCTL_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <stdbool.h>
#include <nuttx/fs/ioctl.h>

#ifdef CONFIG_DRIVERS_WIRELESS

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/****************************************************************************
 * Character Driver IOCTL commands
 * Non-compatible, NuttX only IOCTL definitions for use with low-level
 * wireless drivers that are accessed via a character device.
 * Use of these IOCTL commands requires a file descriptor created by
 * the open() interface.
 ****************************************************************************/

/****************************************************************************
 * RF common IOCTL commands
 ****************************************************************************/

/* Offsets */

#define _WLIOC_COM_OFFS     1
#define _WLIOC_COM(x)       _WLCIOC(_WLIOC_COM_OFFS+x)

/* Commands */

/* arg: Pointer to uint32_t,
 * frequency value (in Hz)
 */

#define WLIOC_SETRADIOFREQ  _WLCIOCW(_WLIOC_COM_OFFS + 0, uint32_t)

/* arg: Pointer to uint32_t,
 * frequency value (in Hz)
 */

#define WLIOC_GETRADIOFREQ  _WLCIOCR(_WLIOC_COM_OFFS + 1, uint32_t)

/* arg: Pointer to address value, format
 * of the address is driver specific
 */

#define WLIOC_SETADDR       _WLCIOCD(_WLIOC_COM_OFFS + 2, _IOC_WRITE)

/* arg: Pointer to address value, format
 * of the address is driver specific
 */

#define WLIOC_GETADDR       _WLCIOCD(_WLIOC_COM_OFFS + 3, _IOC_READ)

/* arg: Pointer to int32_t,
 * Set output power in dBm
 */

#define WLIOC_SETTXPOWER    _WLCIOCW(_WLIOC_COM_OFFS + 4, int32_t)

/* arg: Pointer to int32_t,
 * Get output power in dBm
 */

#define WLIOC_GETTXPOWER    _WLCIOCR(_WLIOC_COM_OFFS + 5, int32_t)

/* arg: Pointer to int32_t,
 * Set power in steps of 0.01 dBm
 */

#define WLIOC_SETFINEPOWER  _WLCIOCW(_WLIOC_COM_OFFS + 6, int32_t)

/* arg: Pointer to int32_t,
 * Get power in steps of 0.01 dBm
 */

#define WLIOC_GETFINEPOWER  _WLCIOCR(_WLIOC_COM_OFFS + 7, int32_t)

/* arg: Pointer to enum wlioc_modulation_e.
 * This sets the modulation technology.
 */

#define WLIOC_SETMODU       \
  _WLCIOCW(_WLIOC_COM_OFFS + 8, enum wlioc_modulation_e)

/* arg: Pointer to enum wlioc_modulation_e.
 * Get current modulation technology.
 */

#define WLIOC_GETMODU       \
  _WLCIOCR(_WLIOC_COM_OFFS + 9, enum wlioc_modulation_e)

/* Number of commands */

#define _WLIOC_COM_COMMANDS 10 /* ! Must be corrected after changes to commands.
                                * ! Equal to the amount of commands above. */

/****************************************************************************
 * LoRa common IOCTL commands
 ****************************************************************************/

/* Offsets */

#define _WLIOC_LORA_OFFS        _WLIOC_COM_OFFS+_WLIOC_COM_COMMANDS
#define _WLIOC_LORA(x)          _WLCIOC(_WLIOC_LORA_OFFS+x)

/* Commands */

#define WLIOC_LORA_SETSF        _WLCIOCW(_WLIOC_LORA_OFFS + 0, uint8_t)

/* arg: Pointer to uint8_t
 * Spreading factor
 */

#define WLIOC_LORA_GETSF        _WLCIOCR(_WLIOC_LORA_OFFS + 1, uint8_t)

/* arg: Pointer to uint32_t
 * Bandwidth Hz
 */

#define WLIOC_LORA_SETBW        _WLCIOCW(_WLIOC_LORA_OFFS + 2, uint32_t)

/* arg: Pointer to uint32_t
 * Bandwidth Hz
 */

#define WLIOC_LORA_GETBW        _WLCIOCR(_WLIOC_LORA_OFFS + 3, uint32_t)

/* arg: Pointer to wlioc_lora_cr_e
 * Coding rate
 */

#define WLIOC_LORA_SETCR        \
  _WLCIOCW(_WLIOC_LORA_OFFS + 4, enum wlioc_lora_cr_e)

/* arg: Pointer to wlioc_lora_cr_e
 * Coding rate
 */

#define WLIOC_LORA_GETCR        \
  _WLCIOCR(_WLIOC_LORA_OFFS + 5, enum wlioc_lora_cr_e)

/* arg: Pointer to uint8_t
 * Enable/disable CRC
 */

#define WLIOC_LORA_SETCRC       _WLCIOCW(_WLIOC_LORA_OFFS + 6, uint8_t)

/* arg: Pointer to uint8_t
 * Enabled/disabled CRC
 */

#define WLIOC_LORA_GETCRC       _WLCIOCR(_WLIOC_LORA_OFFS + 7, uint8_t)

/* arg: Pointer to uint8_t
 * Enable/disable length byte
 */

#define WLIOC_LORA_SETFIXEDHDR  _WLCIOCW(_WLIOC_LORA_OFFS + 8, uint8_t)

/* arg: Pointer to uint8_t
 * Enabled/disabled length byte
 */

#define WLIOC_LORA_GETFIXEDHDR  _WLCIOCR(_WLIOC_LORA_OFFS + 9, uint8_t)

/* arg: Pointer to wlioc_lora_syncword_s
 * Sets custom length syncword
 */

#define WLIOC_LORA_SETSYNCWORD  \
  _WLCIOCW(_WLIOC_LORA_OFFS + 10, struct wlioc_lora_syncword_s)

/* arg: Pointer to wlioc_lora_syncword_s
 * Gets custom length syncword
 */

#define WLIOC_LORA_GETSYNCWORD  \
  _WLCIOCR(_WLIOC_LORA_OFFS + 11, struct wlioc_lora_syncword_s)

/* Number of commands */

#define _WLIOC_LORA_COMMANDS    12 /* ! Must be corrected after changes to commands.
                                    * ! Equal to the amount of commands above. */

/****************************************************************************
 * FSK common IOCTL commands (Including GFSK and similar)
 ****************************************************************************/

/* Offsets. Must follow WLIOC_LORA */

#define _WLIOC_FSK_OFFS         _WLIOC_LORA_OFFS+_WLIOC_LORA_COMMANDS
#define _WLIOC_FSK(x)           _WLCIOC(_WLIOC_FSK_OFFS+x)

/* Commands */

#define WLIOC_FSK_SETBITRATE    _WLCIOCW(_WLIOC_FSK_OFFS + 0, uint32_t)

/* arg: uint32_t ptr
 * In bits per second
 */

#define WLIOC_FSK_GETBITRATE    _WLCIOCR(_WLIOC_FSK_OFFS + 1, uint32_t)

/* arg: uint32_t ptr
 * In bits per second
 */

#define WLIOC_FSK_SETFDEV       _WLCIOCW(_WLIOC_FSK_OFFS + 2, uint32_t)

/* arg: uint32_t ptr
 * Frequency deviation Hz
 */

#define WLIOC_FSK_GETFDEV       _WLCIOCR(_WLIOC_FSK_OFFS + 3, uint32_t)

/* Number of commands */

#define _WLIOC_FSK_COMMANDS     4   /* ! Must be corrected after changes to commands.
                                     * ! Equal to the amount of commands above. */

/****************************************************************************
 * OOK (Also called "binary" ASK) common IOCTL commands
 ****************************************************************************/

/* Offsets. Must follow WLIOC_FSK */

#define _WLIOC_OOK_OFFS         _WLIOC_FSK_OFFS+_WLIOC_FSK_COMMANDS
#define _WLIOC_OOK(x)           _WLCIOC(_WLIOC_OOK_OFFS+x)

/* Commands */

#define WLIOC_OOK_SETBITRATE    _WLCIOCW(_WLIOC_OOK_OFFS + 0, uint32_t)

/* arg: uint32_t ptr
 * In bits per second
 */

#define WLIOC_OOK_GETBITRATE    _WLCIOCR(_WLIOC_OOK_OFFS + 1, uint32_t)

/* Number of commands */

#define _WLIOC_OOK_COMMANDS     2   /* ! Must be corrected after changes to commands.
                                     * ! Equal to the amount of commands above. */

/****************************************************************************
 * LoRa gateway common IOCTL commands
 ****************************************************************************/

/* A LoRa gateway receives on several channels at once, so the frequency, the
 * spreading factor and the coding rate belong to each packet rather than
 * being settings of one radio: the commands above have nothing to act upon.
 * What such a concentrator needs is a channel plan, a way to be started and
 * stopped, and the counter its timestamps are taken from.  The types these
 * commands take are in include/nuttx/wireless/lpwan/lora_gw.h.
 */

/* Offsets. Must follow WLIOC_OOK */

#define _WLIOC_GW_OFFS          _WLIOC_OOK_OFFS+_WLIOC_OOK_COMMANDS
#define _WLIOC_GW(x)            _WLCIOC(_WLIOC_GW_OFFS+x)

/* Commands */

#define WLIOC_GW_START      _WLIOC_GW(0) /* arg: none. Load the firmware, */
                                         /* calibrate and start receiving */
#define WLIOC_GW_STOP       _WLIOC_GW(1) /* arg: none */
#define WLIOC_GW_RESET      _WLIOC_GW(2) /* arg: none. Stop then start */

/* arg: Pointer to a NUL terminated channel plan name */

#define WLIOC_GW_SETREGION  _WLCIOCD(_WLIOC_GW_OFFS + 3, _IOC_WRITE)

/* arg: Pointer to struct lora_gw_regionreq_s */

#define WLIOC_GW_GETREGION  \
  _WLCIOCWR(_WLIOC_GW_OFFS + 4, struct lora_gw_regionreq_s)

/* arg: Pointer to struct lora_gw_status_s */

#define WLIOC_GW_GETSTATUS  \
  _WLCIOCR(_WLIOC_GW_OFFS + 5, struct lora_gw_status_s)

/* arg: Pointer to uint32_t, concentrator counter in us */

#define WLIOC_GW_GETTRIGCNT _WLCIOCR(_WLIOC_GW_OFFS + 6, uint32_t)

/* Number of commands */

#define _WLIOC_GW_COMMANDS  7 /* ! Must be corrected after changes to cmds.
                               * ! Equal to the amount of commands above. */

/****************************************************************************
 * Device-specific IOCTL commands
 ****************************************************************************/

/* WARNING: The following WLIOC command are EXPERIMENTAL and unstable. They
 * may be removed or modified in upcoming changes that introduce a common
 * LoRa API. These commands are currently only used by the RN2XX3 driver.
 */

/* Offsets. Must follow WLIOC_GW */

#define _WLIOC_RN2XX3_OFFS  _WLIOC_GW_OFFS+_WLIOC_GW_COMMANDS
#define _WLIOC_RN2XX3(x)    _WLCIOC(_WLIOC_RN2XX3_OFFS+x)

/* Commands */

#define WLIOC_SETBANDWIDTH  _WLIOC_RN2XX3(0) /* arg: uint32_t */

/* arg: Pointer to uint32_t, bandwidth in Hz */

#define WLIOC_GETBANDWIDTH  _WLCIOCR(_WLIOC_RN2XX3_OFFS + 1, uint32_t)

#define WLIOC_SETSPREAD     _WLIOC_RN2XX3(2) /* arg: uint8_t spread factor */

/* arg: Pointer to uint8_t, spread factor */

#define WLIOC_GETSPREAD     _WLCIOCR(_WLIOC_RN2XX3_OFFS + 3, uint8_t)

/* arg: Pointer to int8_t, signal to noise ratio */

#define WLIOC_GETSNR        _WLCIOCR(_WLIOC_RN2XX3_OFFS + 4, int8_t)

#define WLIOC_SETPRLEN      _WLIOC_RN2XX3(5) /* arg: uint16_t */

/* arg: Pointer to uint16_t, preamble length */

#define WLIOC_GETPRLEN      _WLCIOCR(_WLIOC_RN2XX3_OFFS + 6, uint16_t)

#define WLIOC_SETMOD        _WLIOC_RN2XX3(7) /* arg: enum */

/* arg: enum pointer, modulation type */

#define WLIOC_GETMOD        _WLCIOCD(_WLIOC_RN2XX3_OFFS + 8, _IOC_READ)

#define WLIOC_RESET         _WLIOC_RN2XX3(9) /* arg: none */

/* arg: uint64_t pointer */

#define WLIOC_SETSYNC       _WLCIOCW(_WLIOC_RN2XX3_OFFS + 10, uint64_t)

/* arg: uint64_t pointer, sync word */

#define WLIOC_GETSYNC       _WLCIOCR(_WLIOC_RN2XX3_OFFS + 11, uint64_t)

#define WLIOC_SETBITRATE    _WLIOC_RN2XX3(12) /* arg: uint32_t */

/* arg: uint32_t pointer, bit rate */

#define WLIOC_GETBITRATE    _WLCIOCR(_WLIOC_RN2XX3_OFFS + 13, uint32_t)

#define WLIOC_IQIEN         _WLIOC_RN2XX3(14) /* arg: bool */
#define WLIOC_CRCEN         _WLIOC_RN2XX3(15) /* arg: bool */

#define WLIOC_SETCODERATE   _WLIOC_RN2XX3(16) /* arg: enum */

/* arg: enum pointer, coding rate */

#define WLIOC_GETCODERATE   \
  _WLCIOCD(_WLIOC_RN2XX3_OFFS + 17, _IOC_READ)

/* arg: Pointer to int32_t, output power (in dBm) */

#define WLIOC_SETTXPOWERF   _WLCIOCWR(_WLIOC_RN2XX3_OFFS + 18, int32_t)

/* arg: Pointer to int32_t, output power (in dBm) */

#define WLIOC_GETTXPOWERF   _WLCIOCR(_WLIOC_RN2XX3_OFFS + 19, int32_t)

/* Number of commands */

#define _WLIOC_RN2XX3_COMMANDS 20 /* ! Must be corrected after changes to commands.
                                   * ! Equal to the amount of commands above. */

/* End of RN2XX3 experimental warning */

/* Offsets */

#define WL_FIRST            0x0001 /* First common command */
#define WL_NCMDS            _WLIOC_RN2XX3_OFFS+_WLIOC_RN2XX3_COMMANDS

/* User defined ioctl commands are also supported. These will be forwarded
 * by the upper-half driver to the lower-half driver via the ioctl()
 * method of the lower-half interface.  However, the lower-half driver
 * must reserve a block of commands as follows in order prevent IOCTL
 * command numbers from overlapping.
 */

/* See include/nuttx/wireless/nrf24l01.h */

#define NRF24L01_FIRST      (WL_FIRST + WL_NCMDS)
#define NRF24L01_NCMDS      16

/* See include/nuttx/wireless/lpwan/sx127x.h */

#define SX127X_FIRST        (NRF24L01_FIRST + NRF24L01_NCMDS)
#define SX127X_NCMDS        11

/* See include/nuttx/wireless/lpwan/sx126x.h */

#define SX126X_FIRST        (SX127X_FIRST + SX127X_NCMDS)
#define SX126X_NCMDS        11

/* See include/nuttx/wireless/gs2200m.h */

#define GS2200M_FIRST       (SX126X_FIRST + SX126X_NCMDS)
#define GS2200M_NCMDS       9

/* See include/nuttx/wireless/cc1101.h */

#define CC1101_FIRST        (GS2200M_FIRST + GS2200M_NCMDS)
#define CC1101_NCMDS        2

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* wlioc_mod_type_e is the RF modualtion technology to be used. */

enum wlioc_modulation_e
{
  WLIOC_LORA,
  WLIOC_FSK,
  WLIOC_GFSK,
  WLIOC_OOK,
  WLIOC_4FSK,
  WLIOC_MSK
};

/* LoRa common types ********************************************************/

/* wlioc_lora_cr_e is the coding rate, which is commonly
 * supported by LoRa devices to correct errors.
 */

enum wlioc_lora_cr_e
{
  WLIOC_LORA_CR_4_5 = 0x01,
  WLIOC_LORA_CR_4_6 = 0x02,
  WLIOC_LORA_CR_4_7 = 0x03,
  WLIOC_LORA_CR_4_8 = 0x04
};

/* wlioc_lora_syncword_s is used to separate lora networks.
 * Radios will try to catch only packets with the specified syncword.
 */

struct wlioc_lora_syncword_s
{
  size_t syncword_length;
  FAR uint8_t *syncword;
};

/* Common RF types **********************************************************/

/* wlioc_rx_hdr_s gets written to by reading the character device.
 * Contains information about the payload.
 */

struct wlioc_rx_hdr_s
{
  /* Length of payload in bytes.
   * The amount written to the
   * payload buffer
   */

  size_t payload_length;

  /* Pointer to user buffer
   * This will be filled in with
   * the payload
   */

  FAR uint8_t *payload_buffer;

  /* When error detection is supported and enabled,
   * this will be greater than 0 when an error is
   * detected. The payload is still returned which
   * allows the user to reconstruct the payload
   */

  uint8_t error;

  /* RSSI dBm in 1/100 dBm */

  int32_t rssi_dbm;

  /* SNR dB in 1/100 dB  */

  int32_t snr_db;
};

#endif /* CONFIG_DRIVERS_WIRELESS */
#endif /* __INCLUDE_NUTTX_WIRELESS_IOCTL_H */
