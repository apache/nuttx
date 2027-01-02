/****************************************************************************
 * drivers/wireless/esp_hosted/esp_hosted.h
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

#ifndef __DRIVERS_WIRELESS_ESP_HOSTED_ESP_HOSTED_H
#define __DRIVERS_WIRELESS_ESP_HOSTED_ESP_HOSTED_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stdint.h>

#include <nuttx/clock.h>
#include <nuttx/fs/fs.h>
#include <nuttx/mutex.h>
#include <nuttx/sdio.h>
#include <nuttx/semaphore.h>
#include <nuttx/spi/spi.h>
#include <nuttx/wireless/esp_hosted.h>

#include "esp_hosted_proto.h"
#include "esp_hosted_rpc.pb.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Over SPI a transaction carries one frame.  Over a UART the bytes come in
 * any number: leave room for a whole frame after an incomplete one.  Over
 * SDIO the data comes in blocks, with many frames together: they are read in
 * chunks, behind some room for an incomplete frame of the previous chunk.
 *
 * The boot event comes when the firmware starts.  The SPI transport waits
 * for that during the reset, the other ones do not.
 */

#ifdef CONFIG_WL_ESP_HOSTED_SPI
#  define ESPH_TXBUF_SIZE      ESPH_FRAME_SIZE
#  define ESPH_RXBUF_SIZE      ESPH_FRAME_SIZE
#  define ESPH_BUF_ALIGN       4
#  define ESPH_BOOT_TIMEOUT_MS 1000
#elif defined(CONFIG_WL_ESP_HOSTED_UART)
#  define ESPH_TXBUF_SIZE      ESPH_FRAME_SIZE
#  define ESPH_RXBUF_SIZE      (2 * ESPH_FRAME_SIZE)
#  define ESPH_BUF_ALIGN       4
#  define ESPH_BOOT_TIMEOUT_MS 3000
#elif defined(CONFIG_WL_ESP_HOSTED_SDIO)
#  define ESPH_SDIO_BLOCK      512
#  define ESPH_SDIO_CHUNK      (8 * ESPH_SDIO_BLOCK)
#  define ESPH_SDIO_NREGS      64
#  define ESPH_TXBUF_SIZE      (4 * ESPH_SDIO_BLOCK)
#  define ESPH_RXBUF_SIZE      (ESPH_FRAME_SIZE + ESPH_SDIO_CHUNK)
#  define ESPH_BUF_ALIGN       64  /* DMA and data cache */
#  define ESPH_BOOT_TIMEOUT_MS 6000
#endif

/* Time between the boot event and the first command.  The co-processor may
 * send the event before the rest of its firmware is initialized, and refuse
 * the commands meanwhile.
 */

#define ESPH_READY_DELAY_MS    500

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* Event counters.  They are only written by the transport thread, except
 * the interrupt ones and txbusy.
 */

struct esph_stats_s
{
  uint32_t xfers;              /* Transactions */
  uint32_t txframes;           /* Frames sent */
  uint32_t rxframes;           /* Valid frames received */
  uint32_t rxidle;             /* Transactions that brought no frame */
  uint32_t rxbad;              /* Invalid headers */
  uint32_t rxdrop;             /* Valid frames nobody wanted */
  uint32_t boots;              /* Boot events */
  uint32_t rpcrx;              /* RPC messages */
  uint32_t rpcbad;             /* Invalid or too large RPC messages */
  uint32_t rpclate;            /* Responses nobody was waiting for */
  uint32_t txbusy;             /* Packets returned, the queue was full */
  uint32_t rxnobuf;            /* Packets dropped, no buffer */
  uint32_t btnobuf;            /* HCI packets dropped, no room */

#ifdef CONFIG_WL_ESP_HOSTED_SPI
  uint32_t hs_edges;           /* Handshake interrupts with the line high */
  uint32_t hs_glitches;        /* Handshake interrupts with the line low */
  uint32_t hs_fallback;        /* Transactions started without an edge */
#elif defined(CONFIG_WL_ESP_HOSTED_UART)
  uint32_t skipped;            /* Bytes that did not belong to a frame */
  uint32_t stale;              /* Incomplete frames given up */
  uint32_t rxerr;              /* Read errors */
  uint32_t txerr;              /* Write errors */
  uint32_t credit_waits;       /* Frames that waited for credit */
  uint32_t credit_lost;        /* Waits that got no credit at all */
  uint32_t credit_bad;         /* Impossible credits received */
#elif defined(CONFIG_WL_ESP_HOSTED_SDIO)
  uint32_t irqs;               /* Card interrupts */
  uint32_t buserr;             /* Failed transfers */
  uint32_t reopens;            /* Restarts because of them */
  uint32_t credit_waits;       /* Times it slept waiting for credit */
#endif
};

struct esph_netdev_s;
struct esph_bt_s;

#ifdef CONFIG_WL_ESP_HOSTED_C6_AUTO
struct esph_dev_s;

enum esph_profile_e
{
  ESPH_UNSET,
  ESPH_PROBING,
  ESPH_LEGACY,
  ESPH_NATIVE,
  ESPH_REJECTED
};

int esph_c6_start(FAR struct esph_dev_s *dev, FAR uint8_t *mac);
void esph_c6_reset(FAR struct esph_dev_s *dev);
#endif

struct esph_dev_s
{
  FAR const struct esp_hosted_lower_s *lower;

  /* Transport.  The lock is held while a thread sends a frame (over SPI,
   * also while it receives one).
   */

  mutex_t       xfer_lock;
  sem_t         wake;          /* Posted when there may be something to do */
  volatile bool running;       /* False while the co-processor restarts */

#ifdef CONFIG_WL_ESP_HOSTED_SPI
  FAR struct spi_dev_s *spi;
  volatile bool armed;         /* The co-processor expects a transaction */
  clock_t       last;          /* End of the last transaction */
#elif defined(CONFIG_WL_ESP_HOSTED_UART)
  struct file   uart;
  mutex_t       credit_lock;
  sem_t         credit_sem;    /* Posted when there is new credit */
  struct esph_credit_s credit;
#elif defined(CONFIG_WL_ESP_HOSTED_SDIO)
  FAR struct sdio_dev_s *sdio;
  volatile bool restart;       /* The co-processor has to be reset */
  uint8_t       errors;        /* Transfers failed in a row */
  uint32_t      rxbytes;       /* Read, as the co-processor counts them */
  uint32_t      txbufs;        /* Receive buffers of it used */
#endif

  /* Core */

  sem_t              boot_sem; /* Posted by the boot event */
  struct esph_boot_s boot;
  struct esph_stats_s stats;
  uint16_t           seq;
#ifdef CONFIG_WL_ESP_HOSTED_C6_AUTO
  volatile enum esph_profile_e profile;
  uint8_t             legacy_mac[6];
  bool                caps_pending;
#endif

  /* Network interface, NULL until it is registered */

  FAR struct esph_netdev_s *netdev;

#ifdef CONFIG_WL_ESP_HOSTED_BT
  /* Bluetooth controller, NULL if there is none */

  FAR struct esph_bt_s *bt;
#endif

  /* Command in progress: rpc is the buffer of its caller.  The lock of the
   * context is only held for a moment, the other one during the command.
   */

  mutex_t             rpc_lock;
  mutex_t             rpc_ctx_lock;
  sem_t               rpc_sem;
  FAR esph_rpc_t     *rpc;
  int                 rpc_result;
  uint32_t            rpc_uid;

  /* RPC message to send, one at a time.  The length is zero if there is
   * none.
   */

  mutex_t             rpctx_lock;
  volatile uint16_t   rpctxlen;
  uint8_t             rpctx[ESPH_MAX_PAYLOAD];

  /* RPC message being received */

  esph_rpc_t          rpcmsg;
  struct esph_reasm_s rpcrx;
  uint8_t             rpcrxbuf[CONFIG_WL_ESP_HOSTED_RPC_BUFSIZE];

  /* Frames */

  uint8_t txbuf[ESPH_TXBUF_SIZE] aligned_data(ESPH_BUF_ALIGN);
  uint8_t rxbuf[ESPH_RXBUF_SIZE] aligned_data(ESPH_BUF_ALIGN);
#ifdef CONFIG_WL_ESP_HOSTED_SDIO
  uint8_t regs[ESPH_SDIO_NREGS] aligned_data(ESPH_BUF_ALIGN);
#endif
};

/****************************************************************************
 * Public Data
 ****************************************************************************/

extern FAR struct esph_dev_s *g_esph_dev;

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: esph_core_txnext
 *
 * Description:
 *   Build the next frame to send in dev->txbuf.  Called by the transport
 *   thread.
 *
 * Returned Value:
 *   Frame length; zero if there is nothing to send.
 *
 ****************************************************************************/

int esph_core_txnext(FAR struct esph_dev_s *dev);

/****************************************************************************
 * Name: esph_core_txpending
 *
 * Description:
 *   Tell if there is any frame to send.
 *
 ****************************************************************************/

bool esph_core_txpending(FAR struct esph_dev_s *dev);

/****************************************************************************
 * Name: esph_core_rx
 *
 * Description:
 *   Dispatch a received frame.  Called by the transport thread.
 *
 * Input Parameters:
 *   dev - Driver state
 *   hdr - Frame header, already validated, with at least one byte of payload
 *
 ****************************************************************************/

void esph_core_rx(FAR struct esph_dev_s *dev,
                  FAR const struct esph_hdr_s *hdr,
                  FAR const uint8_t *payload);

/****************************************************************************
 * Name: esph_core_restart
 *
 * Description:
 *   Reset the co-processor and wait for its boot event.  Do not call it from
 *   the transport thread.
 *
 * Returned Value:
 *   OK on success; -ENODEV if the co-processor does not answer.
 *
 ****************************************************************************/

int esph_core_restart(FAR struct esph_dev_s *dev);

/****************************************************************************
 * Name: esph_transport_initialize
 *
 * Description:
 *   Start the transport.  It stays idle until esph_transport_reset().
 *
 ****************************************************************************/

int esph_transport_initialize(FAR struct esph_dev_s *dev);

/****************************************************************************
 * Name: esph_transport_reset
 *
 * Description:
 *   Stop the transport, reset the co-processor and start again.
 *
 ****************************************************************************/

int esph_transport_reset(FAR struct esph_dev_s *dev);

/****************************************************************************
 * Name: esph_transport_kick
 *
 * Description:
 *   Tell the transport that there is a frame to send.
 *
 ****************************************************************************/

void esph_transport_kick(FAR struct esph_dev_s *dev);

/****************************************************************************
 * Name: esph_rpc_initialize / esph_rpc_uninitialize
 *
 * Description:
 *   Initialize and release the state of the commands.
 *
 ****************************************************************************/

void esph_rpc_initialize(FAR struct esph_dev_s *dev);
void esph_rpc_uninitialize(FAR struct esph_dev_s *dev);

/****************************************************************************
 * Name: esph_rpc_call
 *
 * Description:
 *   Send a command to the co-processor and wait for the response.  Do not
 *   call it from the transport thread, which has to receive the response.
 *
 * Input Parameters:
 *   dev - Driver state
 *   msg - Request: only the payload and which_payload are needed.  On
 *         success it is replaced by the response; release it if it has any
 *         pointer.
 *
 * Returned Value:
 *   OK on success; -ETIMEDOUT if there is no response; -ECONNRESET if the
 *   co-processor restarted; another negated errno value if it refused the
 *   command.
 *
 ****************************************************************************/

int esph_rpc_call(FAR struct esph_dev_s *dev, FAR esph_rpc_t *msg);

/****************************************************************************
 * Name: esph_rpc_release
 *
 * Description:
 *   Release the memory of a response.
 *
 ****************************************************************************/

void esph_rpc_release(FAR esph_rpc_t *msg);

/****************************************************************************
 * Name: esph_rpc_cancel
 *
 * Description:
 *   End the command in progress, whose response will not come.
 *
 ****************************************************************************/

void esph_rpc_cancel(FAR struct esph_dev_s *dev);

/****************************************************************************
 * Name: esph_rpc_rx
 *
 * Description:
 *   Handle a message from the co-processor.  Called by the transport thread.
 *
 ****************************************************************************/

void esph_rpc_rx(FAR struct esph_dev_s *dev, FAR const uint8_t *buf,
                 size_t len);

/****************************************************************************
 * Name: esph_netdev_register
 *
 * Description:
 *   Start the Wi-Fi of the co-processor and register the network interface.
 *
 ****************************************************************************/

int esph_netdev_register(FAR struct esph_dev_s *dev);

/****************************************************************************
 * Name: esph_netdev_stop
 *
 * Description:
 *   The co-processor does not answer: drop the link.  Called by the
 *   transport thread.
 *
 ****************************************************************************/

void esph_netdev_stop(FAR struct esph_dev_s *dev);

/****************************************************************************
 * Name: esph_netdev_restart
 *
 * Description:
 *   The co-processor restarted and forgot everything: drop the link and
 *   start the Wi-Fi again.  Called by the transport thread.
 *
 ****************************************************************************/

void esph_netdev_restart(FAR struct esph_dev_s *dev);

/****************************************************************************
 * Name: esph_netdev_event
 *
 * Description:
 *   Handle an event of the Wi-Fi.  Called by the transport thread.
 *
 ****************************************************************************/

void esph_netdev_event(FAR struct esph_dev_s *dev,
                       FAR const esph_rpc_t *msg);

/****************************************************************************
 * Name: esph_netdev_rx
 *
 * Description:
 *   Give a received Ethernet frame to the network.  Called by the transport
 *   thread; it does not block, the frame is dropped if there is no buffer.
 *
 ****************************************************************************/

void esph_netdev_rx(FAR struct esph_dev_s *dev, FAR const uint8_t *frame,
                    size_t len);

/****************************************************************************
 * Name: esph_netdev_txpending
 *
 * Description:
 *   Tell if there is any Ethernet frame to send.
 *
 ****************************************************************************/

bool esph_netdev_txpending(FAR struct esph_dev_s *dev);

/****************************************************************************
 * Name: esph_netdev_txnext
 *
 * Description:
 *   Copy the next Ethernet frame to send.  Called by the transport thread.
 *
 * Input Parameters:
 *   dev - Driver state
 *   buf - Buffer of ESPH_MAX_PAYLOAD bytes
 *
 * Returned Value:
 *   Frame length; zero if there is nothing to send.
 *
 ****************************************************************************/

size_t esph_netdev_txnext(FAR struct esph_dev_s *dev, FAR uint8_t *buf);

#ifdef CONFIG_WL_ESP_HOSTED_BT
/****************************************************************************
 * Name: esph_bt_register
 *
 * Description:
 *   Start the Bluetooth controller of the co-processor and register it.
 *
 * Returned Value:
 *   OK on success; -EOPNOTSUPP if the co-processor has no Bluetooth; another
 *   negated errno value on any other failure.
 *
 ****************************************************************************/

int esph_bt_register(FAR struct esph_dev_s *dev);

/****************************************************************************
 * Name: esph_bt_restart
 *
 * Description:
 *   The co-processor restarted: start the Bluetooth controller again.
 *   Called by the transport thread.
 *
 ****************************************************************************/

void esph_bt_restart(FAR struct esph_dev_s *dev);

/****************************************************************************
 * Name: esph_bt_rx
 *
 * Description:
 *   Handle a HCI packet from the controller.  Called by the transport
 *   thread; it does not block, the packet is dropped if there is no room.
 *
 * Input Parameters:
 *   dev - Driver state
 *   pkt - H4 packet type, followed by the packet
 *   len - Length, at least one
 *
 ****************************************************************************/

void esph_bt_rx(FAR struct esph_dev_s *dev, FAR const uint8_t *pkt,
                size_t len);

/****************************************************************************
 * Name: esph_bt_txpending
 *
 * Description:
 *   Tell if there is any HCI packet to send.
 *
 ****************************************************************************/

bool esph_bt_txpending(FAR struct esph_dev_s *dev);

/****************************************************************************
 * Name: esph_bt_txnext
 *
 * Description:
 *   Copy the next HCI packet to send.  Called by the transport thread.
 *
 * Input Parameters:
 *   dev  - Driver state
 *   type - Location to return the H4 packet type
 *   buf  - Buffer of ESPH_MAX_PAYLOAD bytes
 *
 * Returned Value:
 *   Packet length; zero if there is nothing to send.
 *
 ****************************************************************************/

size_t esph_bt_txnext(FAR struct esph_dev_s *dev, FAR uint8_t *type,
                      FAR uint8_t *buf);
#endif

#ifdef CONFIG_WL_ESP_HOSTED_OTA
/****************************************************************************
 * Name: esph_ota_register
 *
 * Description:
 *   Register the device to update the firmware of the co-processor.
 *
 ****************************************************************************/

int esph_ota_register(FAR struct esph_dev_s *dev);
#endif

#endif /* __DRIVERS_WIRELESS_ESP_HOSTED_ESP_HOSTED_H */
