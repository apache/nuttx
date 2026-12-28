/****************************************************************************
 * arch/arm/src/gd32w51x/gdwifi/gdwifi_sdk.c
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

/* SDK half of the GD32W51x Wi-Fi driver (see gdwifi_sdk.h).  Built with the
 * headers of the GigaDevice SDK only.
 *
 * It replaces the layers of the vendor demo that sit on top of the prebuilt
 * library: wifi_netlink.c / wifi_management.c (connection state machine,
 * settings saved through the boot loader) and the lwIP port (ethernetif.c,
 * wifi_netif.c).  The library itself only needs:
 *
 *  - wifi_ops_entry, its request interface (open, scan, connect, ...);
 *  - ethernetif_register_wifi() and an input function, for the data path;
 *  - the wifi_netlink_* event callbacks, for scan, connect and disconnect.
 *
 * The bring-up order follows the vendor demo: platform_init() (crypto
 * engine clocks off) then, from wifi_management_init() and
 * wifi_netlink_dev_open(): crypto locks, wake lock, PMU, RCU, settings,
 * then the open from ethernetif_init().
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <sys/param.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <syslog.h>

#include <nuttx/mutex.h>

#include "wrapper_os.h"
#include "bsp_inc.h"
#include "bsp_wlan.h"
#include "wlan_intf.h"
#include "net_intf.h"
#include "rom_pka.h"

#ifdef CONFIG_GD32W51X_WIFI_WPA3
#  include "mbedtls/platform.h"
#endif

#include "gdwifi_sdk.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* What the library registers through ethernetif_register_wifi() */

struct gdwifi_ethif_s
{
  void           *adapter;
  uint8_t         mac[GDWIFI_MAC_LEN];
  wifi_output_fn  output;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

/* Entry points of the library and of bsp_gd32w51x.c without a prototype in
 * the SDK headers (the vendor sources call them implicitly declared).
 */

void wlan_interrupt_rx_handler(void);
void wlan_interrupt_tx_handler(void);
void wlan_interrupt_others_handler(void);
void hw_sec_engine_disable(void);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct gdwifi_ethif_s g_ethif;
static struct wifi_ssid_config g_connect;
static bool g_opened;
static bool g_ap_started;
static volatile bool g_sta_linked;

/* Locks of the crypto engines, used by bsp_gd32w51x.c (wifi_management.c
 * defines them in the vendor demo)
 */

os_mutex_t hw_pka_lock;
os_mutex_t hw_cryp_lock;
os_mutex_t hw_hash_lock;

/* The mutexes of the NuttX drivers (gd32w51x_cau.h and gd32w51x_hau.h, whose
 * names are also those of headers of the library).  An os_mutex_t is a
 * pointer to a rmutex_t.
 */

#ifdef CONFIG_GD32W51X_CAU
rmutex_t *gd32_cau_mutex(void);
#endif

#ifdef CONFIG_GD32W51X_HAU
rmutex_t *gd32_hau_mutex(void);
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/* The library delivers each received frame here, from its RX task */

static void gdwifi_sdk_input(void *ethif, struct tcpip_packet_info *pkt)
{
  if (pkt->buf_num == 0 || pkt->buf_num > MAX_PBUF_ONE_PKT)
    {
      return;
    }

  gdwifi_netdev_input(pkt->data_ptr, pkt->data_len, pkt->buf_num,
                      pkt->packet_len);
}

static uint8_t gdwifi_sdk_security(WIFI_ENCRYPT_PROTOCOL_E proto)
{
  switch (proto)
    {
      case WIFI_ENCRYPT_PROTOCOL_OPENSYS:
        return GDWIFI_SEC_OPEN;
      case WIFI_ENCRYPT_PROTOCOL_WEP:
        return GDWIFI_SEC_WEP;
      case WIFI_ENCRYPT_PROTOCOL_WPA:
        return GDWIFI_SEC_WPA;
      case WIFI_ENCRYPT_PROTOCOL_WPA2:
        return GDWIFI_SEC_WPA2;
      case WIFI_ENCRYPT_PROTOCOL_WPA3_TRANSITION:
        return GDWIFI_SEC_WPA3_TRANSITION;
      case WIFI_ENCRYPT_PROTOCOL_WPA3_ONLY:
        return GDWIFI_SEC_WPA3;
      default:
        return GDWIFI_SEC_OTHER;
    }
}

/****************************************************************************
 * Public Functions: called by the library
 ****************************************************************************/

void ethernetif_register_wifi(void *ethif, void *adapter, uint8_t *mac_addr,
                              wifi_output_fn xmit_func)
{
  struct gdwifi_ethif_s *eth = ethif;

  eth->adapter = adapter;
  memcpy(eth->mac, mac_addr, GDWIFI_MAC_LEN);
  eth->output = xmit_func;
}

int wifi_netlink_scan_result_notify(WIFI_SCAN_RESULT_E *result)
{
  gdwifi_netdev_scan_done(*result == WIFI_SCAN_RESULT_SUCC);
  return 0;
}

int wifi_netlink_indicate_connect(struct wifi_connect_result *result)
{
  g_sta_linked = result->result == WIFI_CONN_RESULT_SUCC;
  gdwifi_netdev_connected(result->result == WIFI_CONN_RESULT_SUCC ?
                          0 : result->result);
  return 0;
}

int wifi_netlink_indicate_disconnect(struct wifi_disconnect_info *info)
{
  g_sta_linked = false;

  /* A disconnection we asked for (to join another network) may be
   * reported after the next association: the driver has already dropped
   * the carrier then.
   */

  if (info->reason != WIFI_DISCON_FROM_UI)
    {
      gdwifi_netdev_disconnected();
    }

  return 0;
}

int wifi_netlink_indicate_softap_sta_del(uint8_t *mac_addr)
{
  return 0;
}

/****************************************************************************
 * Public Functions: called by gdwifi_netdev.c
 ****************************************************************************/

/* wifi_netlink_dev_open() of the demo, with the open of the MAC that its
 * lwIP port does in low_level_init(): power, clocks, settings, then the
 * open (with RF calibration), which calls ethernetif_register_wifi() back
 * with the MAC address.
 */

static int gdwifi_sdk_open(void)
{
  void *adapter;

  wifi_wakelock_acquire();
  wifi_pmu_config();
  wifi_rcu_config();
  wifi_setting_config();

  adapter = wifi_ops_entry.wifi_open_func(1);
  if (adapter == NULL)
    {
      return -EIO;
    }

  wifi_register_ethernetif(&g_ethif, adapter, gdwifi_sdk_input);
  if (g_ethif.output == NULL)
    {
      return -EIO;
    }

  g_opened = true;
  return 0;
}

/* wifi_netlink_dev_close() of the demo: leave the network, close the MAC
 * (its tasks are deleted), gate the clocks and put the Wi-Fi to sleep.
 */

static void gdwifi_sdk_close(void)
{
  if (!g_opened)
    {
      return;
    }

  if (g_sta_linked)
    {
      gdwifi_sdk_disconnect();
    }

  g_opened = false;
  g_ethif.output = NULL;
  wifi_ops_entry.wifi_close_func();
  wifi_clock_gate();
  wifi_power_state_set(PMU_WIFI_SLEEP);
  sys_ms_sleep(10);
  wifi_wakelock_release();
}

/* The MAC switches between station and AP through a full close and open,
 * as wifi_netlink_ap_start() and wifi_netlink_connect_req() of the demo do.
 */

static int gdwifi_sdk_reopen(void)
{
  gdwifi_sdk_close();
  g_ap_started = false;
  return gdwifi_sdk_open();
}

int gdwifi_sdk_initialize(uint8_t *mac)
{
  int ret;

  sys_os_init();

  /* platform_init() and wifi_management_init() of the demo */

  hw_sec_engine_disable();
  hw_crypt_lock_init();

  /* Share the engines with the NuttX drivers */

#ifdef CONFIG_GD32W51X_CAU
  sys_mutex_free(&hw_cryp_lock);
  hw_cryp_lock = gd32_cau_mutex();
#endif

#ifdef CONFIG_GD32W51X_HAU
  sys_mutex_free(&hw_hash_lock);
  hw_hash_lock = gd32_hau_mutex();
#endif

#ifdef CONFIG_GD32W51X_WIFI_WPA3
  /* The mbedTLS of the SDK has no standard functions
   * (MBEDTLS_PLATFORM_NO_STD_FUNCTIONS): its allocator returns NULL until
   * one is set, which init_rom.c of the demo does.
   */

  mbedtls_platform_set_calloc_free(sys_calloc, sys_mfree);
#endif

  ret = gdwifi_sdk_open();
  if (ret == 0)
    {
      memcpy(mac, g_ethif.mac, GDWIFI_MAC_LEN);
    }

  return ret;
}

void gdwifi_sdk_irq_rx(void)
{
  wlan_interrupt_rx_handler();
}

void gdwifi_sdk_irq_tx(void)
{
  wlan_interrupt_tx_handler();
}

void gdwifi_sdk_irq_common(void)
{
  wlan_interrupt_others_handler();
}

int gdwifi_sdk_scan(void)
{
  struct wifi_scan_req req;

  /* After a failed reopen (mode switch), open the MAC again */

  if (!g_opened && gdwifi_sdk_open() < 0)
    {
      return -ENETDOWN;
    }

  memset(&req, 0, sizeof(req));
  return wifi_ops_entry.wifi_scan_proc_func(&req) ? 0 : -EIO;
}

int gdwifi_sdk_scan_results(gdwifi_ap_cb_t cb, void *arg)
{
  struct wifi_scan_info *list;
  struct gdwifi_ap_s ap;
  uint8_t num = 0;
  int i;

  list = sys_zalloc(SUPPORT_MAX_AP_NUM * sizeof(*list));
  if (list == NULL)
    {
      return -ENOMEM;
    }

  wifi_ops_entry.wifi_get_scan_list_func(list, &num);
  num = MIN(num, SUPPORT_MAX_AP_NUM);

  for (i = 0; i < num; i++)
    {
      memset(&ap, 0, sizeof(ap));
      memcpy(ap.bssid, list[i].bssid_info.bssid, GDWIFI_MAC_LEN);
      ap.ssid_len = MIN(list[i].ssid.ssid_len, GDWIFI_SSID_MAX_LEN);
      memcpy(ap.ssid, list[i].ssid.ssid, ap.ssid_len);
      ap.rssi     = list[i].rssi;
      ap.channel  = list[i].channel;
      ap.security = gdwifi_sdk_security(list[i].encryp_protocol);
      cb(arg, &ap);
    }

  sys_mfree(list);
  return num;
}

int gdwifi_sdk_connect(const char *ssid, const char *passwd)
{
  size_t len = strlen(ssid);
  size_t plen = passwd != NULL ? strlen(passwd) : 0;

  if (len == 0 || len > WIFI_SSID_MAX_LEN ||
      (plen > 0 && (plen < WPA_MIN_PSK_LEN || plen > WPA_MAX_PSK_LEN)))
    {
      return -EINVAL;
    }

  if (g_ap_started && gdwifi_sdk_reopen() < 0)
    {
      return -EIO;
    }

  if (!g_opened && gdwifi_sdk_open() < 0)
    {
      return -ENETDOWN;
    }

  /* The MAC refuses to join while associated */

  if (g_sta_linked)
    {
      gdwifi_sdk_disconnect();
    }

  /* The library reads the request after the call returns: keep it */

  memset(&g_connect, 0, sizeof(g_connect));
  memcpy(g_connect.ssid.ssid, ssid, len);
  g_connect.ssid.ssid_len = len;
  if (plen > 0)
    {
      memcpy(g_connect.passwd, passwd, plen);
    }

  return wifi_ops_entry.wifi_connect_req_func(&g_connect) ? 0 : -EIO;
}

int gdwifi_sdk_disconnect(void)
{
  struct wifi_disconnect_req req;

  memset(&req, 0, sizeof(req));
  memcpy(&req.ssid, &g_connect.ssid, sizeof(req.ssid));
  wifi_ops_entry.wifi_disconnect_req_func(&req);
  g_sta_linked = false;
  return 0;
}

int gdwifi_sdk_ap_start(const char *ssid, const char *passwd,
                        uint8_t channel)
{
  struct wifi_ap_config conf;
  size_t len = strlen(ssid);
  size_t plen = passwd != NULL ? strlen(passwd) : 0;

  if (len == 0 || len > WIFI_SSID_MAX_LEN ||
      (plen > 0 && (plen < WPA_MIN_PSK_LEN || plen > WPA_MAX_PSK_LEN)))
    {
      return -EINVAL;
    }

  if (gdwifi_sdk_reopen() < 0)
    {
      return -EIO;
    }

  /* WPA2-AES with a password, open otherwise: what the MAC supports */

  memset(&conf, 0, sizeof(conf));
  memcpy(conf.ssid, ssid, len);
  if (plen > 0)
    {
      memcpy(conf.password, passwd, plen);
    }

  conf.security = plen > 0 ? WIFI_ENCRYPT_PROTOCOL_WPA2 :
                             WIFI_ENCRYPT_PROTOCOL_OPENSYS;
  conf.channel  = channel;
  conf.hidden   = 0;

  if (wifi_ops_entry.wifi_softap_func == NULL ||
      wifi_ops_entry.wifi_softap_func(&conf) != 1)
    {
      return -EIO;
    }

  g_ap_started = true;
  return 0;
}

int gdwifi_sdk_ap_stop(void)
{
  return g_ap_started ? gdwifi_sdk_reopen() : 0;
}

int gdwifi_sdk_xmit(const uint8_t *frame, uint16_t len)
{
  struct tcpip_packet_info pkt;
  uint8_t ret;

  if (g_ethif.output == NULL)
    {
      return GDWIFI_XMIT_NOLINK;
    }

  memset(&pkt, 0, sizeof(pkt));
  pkt.data_ptr[0] = (uint8_t *)frame;
  pkt.data_len[0] = len;
  pkt.buf_num     = 1;
  pkt.packet_len  = len;

  ret = g_ethif.output(g_ethif.adapter, &pkt);
  if (ret == 0)
    {
      return GDWIFI_XMIT_OK;
    }

  return ret == 1 ? GDWIFI_XMIT_NOMEM : GDWIFI_XMIT_NOLINK;
}

/* Text output of the library.  Its tasks are kernel threads, without the
 * stdio streams printf() needs: route it to the NuttX log.  The build
 * renames the printf() references of libgd32w51x_wifi.a to gdwifi_printf()
 * (see Wireless.mk).
 */

int gdwifi_printf(const char *format, ...)
{
  va_list ap;

  va_start(ap, format);
  vsyslog(LOG_INFO, format, ap);
  va_end(ap);
  return 0;
}

int co_printf(const char *format, ...)
{
  va_list ap;

  va_start(ap, format);
  vsyslog(LOG_INFO, format, ap);
  va_end(ap);
  return 0;
}

/* Locks of the crypto engines for the mbedTLS of the SDK (MUTEX_TYPE_* of
 * rom_pka.h): take the lock, then clock and reset the engine; release in
 * the reverse order.  The demo defines them in init_rom.c.
 */

void sys_mutex_get_func(int type)
{
  switch (type)
    {
      case MUTEX_TYPE_PKA:
        sys_mutex_get(&hw_pka_lock);
        rcu_periph_clock_enable(RCU_PKCAU);
        pkcau_deinit();
        while (pkcau_flag_get(PKCAU_STAT_BUSY) != RESET)
          {
          }
        break;

      case MUTEX_TYPE_CRYP:
        sys_mutex_get(&hw_cryp_lock);
        rcu_periph_clock_enable(RCU_CAU);
        cau_deinit();
        break;

      case MUTEX_TYPE_HASH:
        sys_mutex_get(&hw_hash_lock);
        rcu_periph_clock_enable(RCU_HAU);
        hau_deinit();
        break;

      default:
        break;
    }
}

void sys_mutex_put_func(int type)
{
  switch (type)
    {
      case MUTEX_TYPE_PKA:
        rcu_periph_clock_disable(RCU_PKCAU);
        sys_mutex_put(&hw_pka_lock);
        break;

      case MUTEX_TYPE_CRYP:
        rcu_periph_clock_disable(RCU_CAU);
        sys_mutex_put(&hw_cryp_lock);
        break;

      case MUTEX_TYPE_HASH:
        rcu_periph_clock_disable(RCU_HAU);
        sys_mutex_put(&hw_hash_lock);
        break;

      default:
        break;
    }
}

/* Random numbers for the SAE helpers (wpas_sae_crypto_mbedtls.c), which
 * the SDK takes from its TRNG driver: the NuttX random pool, fed by the
 * TRNG (CONFIG_GD32W51X_RNG).
 */

#ifdef CONFIG_GD32W51X_WIFI_WPA3
int random_get(unsigned char *output, unsigned int len)
{
  arc4random_buf(output, len);
  return 0;
}
#endif

/* Busy-wait helpers that the SDK implements on the SysTick, which belongs
 * to the NuttX timer here.
 */

void systick_udelay(uint32_t us)
{
  extern void up_udelay(unsigned long microseconds);

  up_udelay(us);
}
