/****************************************************************************
 * arch/arm/src/gd32w51x/gdwifi/gdwifi_sdk.h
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

/* Interface between the two halves of the GD32W51x Wi-Fi driver:
 *
 *  - gdwifi_sdk.c is built with the headers of the GigaDevice SDK only: it
 *    drives the prebuilt libgd32w51x_wifi.a (wifi_ops_entry) and receives
 *    its callbacks;
 *  - gdwifi_netdev.c is built with the NuttX headers only: it is the wlan0
 *    network device.
 *
 * The SDK headers define generic macros (BIT, REG32, register names) that
 * collide with the NuttX ones, hence the split.  Only plain C types cross
 * this interface; the structures of the library stay in gdwifi_sdk.c.
 */

#ifndef __ARCH_ARM_SRC_GD32W51X_GDWIFI_GDWIFI_SDK_H
#define __ARCH_ARM_SRC_GD32W51X_GDWIFI_GDWIFI_SDK_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <stdbool.h>
#include <stdint.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define GDWIFI_MAC_LEN        6
#define GDWIFI_SSID_MAX_LEN   32
#define GDWIFI_PASSWD_MAX_LEN 63

/* gdwifi_sdk_xmit() results */

#define GDWIFI_XMIT_OK        0
#define GDWIFI_XMIT_NOMEM     1   /* Out of TX buffers, try again later */
#define GDWIFI_XMIT_NOLINK    2   /* Not associated */

/****************************************************************************
 * Public Types
 ****************************************************************************/

enum gdwifi_security_e
{
  GDWIFI_SEC_OPEN = 0,
  GDWIFI_SEC_WEP,
  GDWIFI_SEC_WPA,
  GDWIFI_SEC_WPA2,
  GDWIFI_SEC_WPA3_TRANSITION,   /* WPA2/WPA3 mixed: joined with WPA2-PSK */
  GDWIFI_SEC_WPA3,              /* SAE only */
  GDWIFI_SEC_OTHER              /* WAPI, 802.1X: not supported */
};

/* One scan result */

struct gdwifi_ap_s
{
  uint8_t  bssid[GDWIFI_MAC_LEN];
  uint8_t  ssid_len;
  char     ssid[GDWIFI_SSID_MAX_LEN + 1];
  int16_t  rssi;                 /* dBm */
  uint8_t  channel;
  uint8_t  security;             /* enum gdwifi_security_e */
};

typedef void (*gdwifi_ap_cb_t)(void *arg, const struct gdwifi_ap_s *ap);

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/* gdwifi_sdk.c *************************************************************/

/* Power the Wi-Fi up, open the MAC and return its address */

int gdwifi_sdk_initialize(uint8_t *mac);

/* Interrupt handlers of the Wi-Fi sources (WIFI_INT0/1/2).  WIFI_WKUP, the
 * wake-up from the power save of the MAC, is not used.
 */

void gdwifi_sdk_irq_rx(void);
void gdwifi_sdk_irq_tx(void);
void gdwifi_sdk_irq_common(void);

/* Start a scan of all the networks.  The end of the scan is reported
 * through gdwifi_netdev_scan_done().
 */

int gdwifi_sdk_scan(void);

/* Call cb for each network found by the last scan; returns their number */

int gdwifi_sdk_scan_results(gdwifi_ap_cb_t cb, void *arg);

/* Join a network (passwd NULL or empty: open network).  The result is
 * reported through gdwifi_netdev_connected().
 */

int gdwifi_sdk_connect(const char *ssid, const char *passwd);
int gdwifi_sdk_disconnect(void);

/* Switch the MAC to an access point on the given channel (passwd NULL or
 * empty: open network, WPA2-PSK otherwise), and back to station.  Both
 * close and reopen the MAC, which deletes and recreates its tasks: call
 * them from a kernel thread (a user task may not delete kernel threads).
 */

int gdwifi_sdk_ap_start(const char *ssid, const char *passwd,
                        uint8_t channel);
int gdwifi_sdk_ap_stop(void);

/* Transmit one Ethernet frame; returns a GDWIFI_XMIT_* value */

int gdwifi_sdk_xmit(const uint8_t *frame, uint16_t len);

/* gdwifi_netdev.c **********************************************************/

/* A received Ethernet frame, as fragments that are only valid during the
 * call.
 */

void gdwifi_netdev_input(uint8_t *const *frag, const uint16_t *frag_len,
                         int nfrags, uint16_t len);

void gdwifi_netdev_scan_done(bool success);
void gdwifi_netdev_connected(int result);   /* 0: associated */
void gdwifi_netdev_disconnected(void);

#endif /* __ARCH_ARM_SRC_GD32W51X_GDWIFI_GDWIFI_SDK_H */
