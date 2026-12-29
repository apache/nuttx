/****************************************************************************
 * include/nuttx/trace.h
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

#ifndef __INCLUDE_NUTTX_TRACE_H
#define __INCLUDE_NUTTX_TRACE_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/sched_note.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef CONFIG_TRACE
#  define trace_begin(tag) sched_note_begin(tag)
#  define trace_end(tag) sched_note_end(tag)
#  define trace_beginex(tag, name) sched_note_beginex(tag, name)
#  define trace_endex(tag, name) sched_note_endex(tag, name)
#  define trace_mark(tag, s) sched_note_mark(tag, s)
#  define trace_printf(tag, fmt, ...) sched_note_printf(tag, LOG_INFO, fmt, ##__VA_ARGS__)
#  define trace_diag(tag, id, fmt, ...) \
    sched_note_printf_ip(tag, LOG_EMERG, id, fmt, 0, ##__VA_ARGS__)
#else
#  define trace_begin(tag)
#  define trace_end(tag)
#  define trace_beginex(tag, name)
#  define trace_endex(tag, name)
#  define trace_mark(tag, s)
#  define trace_printf(...)
#  define trace_diag(...)
#endif

#ifdef CONFIG_TRACE_APP
#  define app_trace_begin() trace_begin(NOTE_TAG_APP)
#  define app_trace_end() trace_end(NOTE_TAG_APP)
#  define app_trace_beginex(name) trace_beginex(NOTE_TAG_APP, name)
#  define app_trace_endex(name) trace_endex(NOTE_TAG_APP, name)
#  define app_trace_mark(s) trace_mark(NOTE_TAG_APP, s)
#  define app_trace_printf(fmt, ...) trace_printf(NOTE_TAG_APP, fmt, ##__VA_ARGS__)
#  define app_trace_diag(id, fmt, ...) \
    trace_diag(NOTE_TAG_APP, id, fmt, ##__VA_ARGS__)
#else
#  define app_trace_begin()
#  define app_trace_end()
#  define app_trace_beginex(name)
#  define app_trace_endex(name)
#  define app_trace_mark(s)
#  define app_trace_printf(...)
#  define app_trace_diag(...)
#endif

#ifdef CONFIG_TRACE_ARCH
#  define arch_trace_begin() trace_begin(NOTE_TAG_ARCH)
#  define arch_trace_end() trace_end(NOTE_TAG_ARCH)
#  define arch_trace_beginex(name) trace_beginex(NOTE_TAG_ARCH, name)
#  define arch_trace_endex(name) trace_endex(NOTE_TAG_ARCH, name)
#  define arch_trace_mark(s) trace_mark(NOTE_TAG_ARCH, s)
#  define arch_trace_printf(fmt, ...) \
    trace_printf(NOTE_TAG_ARCH, fmt, ##__VA_ARGS__)
#  define arch_trace_diag(id, fmt, ...) \
    trace_diag(NOTE_TAG_ARCH, id, fmt, ##__VA_ARGS__)
#else
#  define arch_trace_begin()
#  define arch_trace_end()
#  define arch_trace_beginex(name)
#  define arch_trace_endex(name)
#  define arch_trace_mark(s)
#  define arch_trace_printf(...)
#  define arch_trace_diag(...)
#endif

#ifdef CONFIG_TRACE_AUDIO
#  define audio_trace_begin() trace_begin(NOTE_TAG_AUDIO)
#  define audio_trace_end() trace_end(NOTE_TAG_AUDIO)
#  define audio_trace_beginex(name) trace_beginex(NOTE_TAG_AUDIO, name)
#  define audio_trace_endex(name) trace_endex(NOTE_TAG_AUDIO, name)
#  define audio_trace_mark(s) trace_mark(NOTE_TAG_AUDIO, s)
#  define audio_trace_printf(fmt, ...) \
    trace_printf(NOTE_TAG_AUDIO, fmt, ##__VA_ARGS__)
#  define audio_trace_diag(id, fmt, ...) \
    trace_diag(NOTE_TAG_AUDIO, id, fmt, ##__VA_ARGS__)
#else
#  define audio_trace_begin()
#  define audio_trace_end()
#  define audio_trace_beginex(name)
#  define audio_trace_endex(name)
#  define audio_trace_mark(s)
#  define audio_trace_printf(...)
#  define audio_trace_diag(...)
#endif

#ifdef CONFIG_TRACE_BOARDS
#  define boards_trace_begin() trace_begin(NOTE_TAG_BOARDS)
#  define boards_trace_end() trace_end(NOTE_TAG_BOARDS)
#  define boards_trace_beginex(name) trace_beginex(NOTE_TAG_BOARDS, name)
#  define boards_trace_endex(name) trace_endex(NOTE_TAG_BOARDS, name)
#  define boards_trace_mark(s) trace_mark(NOTE_TAG_BOARDS, s)
#  define boards_trace_printf(fmt, ...) \
    trace_printf(NOTE_TAG_BOARDS, fmt, ##__VA_ARGS__)
#  define boards_trace_diag(id, fmt, ...) \
    trace_diag(NOTE_TAG_BOARDS, id, fmt, ##__VA_ARGS__)
#else
#  define boards_trace_begin()
#  define boards_trace_end()
#  define boards_trace_beginex(name)
#  define boards_trace_endex(name)
#  define boards_trace_mark(s)
#  define boards_trace_printf(...)
#  define boards_trace_diag(...)
#endif

#ifdef CONFIG_TRACE_CRYPTO
#  define crypto_trace_begin() trace_begin(NOTE_TAG_CRYPTO)
#  define crypto_trace_end() trace_end(NOTE_TAG_CRYPTO)
#  define crypto_trace_beginex(name) trace_beginex(NOTE_TAG_CRYPTO, name)
#  define crypto_trace_endex(name) trace_endex(NOTE_TAG_CRYPTO, name)
#  define crypto_trace_mark(s) trace_mark(NOTE_TAG_CRYPTO, s)
#  define crypto_trace_printf(fmt, ...) \
    trace_printf(NOTE_TAG_CRYPTO, fmt, ##__VA_ARGS__)
#  define crypto_trace_diag(id, fmt, ...) \
    trace_diag(NOTE_TAG_CRYPTO, id, fmt, ##__VA_ARGS__)
#else
#  define crypto_trace_begin()
#  define crypto_trace_end()
#  define crypto_trace_beginex(name)
#  define crypto_trace_endex(name)
#  define crypto_trace_mark(s)
#  define crypto_trace_printf(...)
#  define crypto_trace_diag(...)
#endif

#ifdef CONFIG_TRACE_DRIVERS
#  define drivers_trace_begin() trace_begin(NOTE_TAG_DRIVERS)
#  define drivers_trace_end() trace_end(NOTE_TAG_DRIVERS)
#  define drivers_trace_beginex(name) trace_beginex(NOTE_TAG_DRIVERS, name)
#  define drivers_trace_endex(name) trace_endex(NOTE_TAG_DRIVERS, name)
#  define drivers_trace_mark(s) trace_mark(NOTE_TAG_DRIVERS, s)
#  define drivers_trace_printf(fmt, ...) \
    trace_printf(NOTE_TAG_DRIVERS, fmt, ##__VA_ARGS__)
#  define drivers_trace_diag(id, fmt, ...) \
    trace_diag(NOTE_TAG_DRIVERS, id, fmt, ##__VA_ARGS__)
#else
#  define drivers_trace_begin()
#  define drivers_trace_end()
#  define drivers_trace_beginex(name)
#  define drivers_trace_endex(name)
#  define drivers_trace_mark(s)
#  define drivers_trace_printf(...)
#  define drivers_trace_diag(...)
#endif

#ifdef CONFIG_TRACE_FS
#  define fs_trace_begin() trace_begin(NOTE_TAG_FS)
#  define fs_trace_end() trace_end(NOTE_TAG_FS)
#  define fs_trace_beginex(name) trace_beginex(NOTE_TAG_FS, name)
#  define fs_trace_endex(name) trace_endex(NOTE_TAG_FS, name)
#  define fs_trace_mark(s) trace_mark(NOTE_TAG_FS, s)
#  define fs_trace_printf(fmt, ...) \
    trace_printf(NOTE_TAG_FS, fmt, ##__VA_ARGS__)
#  define fs_trace_diag(id, fmt, ...) \
    trace_diag(NOTE_TAG_FS, id, fmt, ##__VA_ARGS__)
#else
#  define fs_trace_begin()
#  define fs_trace_end()
#  define fs_trace_beginex(name)
#  define fs_trace_endex(name)
#  define fs_trace_mark(s)
#  define fs_trace_printf(...)
#  define fs_trace_diag(...)
#endif

#ifdef CONFIG_TRACE_GRAPHICS
#  define graphics_trace_begin() trace_begin(NOTE_TAG_GRAPHICS)
#  define graphics_trace_end() trace_end(NOTE_TAG_GRAPHICS)
#  define graphics_trace_beginex(name) trace_beginex(NOTE_TAG_GRAPHICS, name)
#  define graphics_trace_endex(name) trace_endex(NOTE_TAG_GRAPHICS, name)
#  define graphics_trace_mark(s) trace_mark(NOTE_TAG_GRAPHICS, s)
#  define graphics_trace_printf(fmt, ...) \
    trace_printf(NOTE_TAG_GRAPHICS, fmt, ##__VA_ARGS__)
#  define graphics_trace_diag(id, fmt, ...) \
    trace_diag(NOTE_TAG_GRAPHICS, id, fmt, ##__VA_ARGS__)
#else
#  define graphics_trace_begin()
#  define graphics_trace_end()
#  define graphics_trace_beginex(name)
#  define graphics_trace_endex(name)
#  define graphics_trace_mark(s)
#  define graphics_trace_printf(...)
#  define graphics_trace_diag(...)
#endif

#ifdef CONFIG_TRACE_INPUT
#  define input_trace_begin() trace_begin(NOTE_TAG_INPUT)
#  define input_trace_end() trace_end(NOTE_TAG_INPUT)
#  define input_trace_beginex(name) trace_beginex(NOTE_TAG_INPUT, name)
#  define input_trace_endex(name) trace_endex(NOTE_TAG_INPUT, name)
#  define input_trace_mark(s) trace_mark(NOTE_TAG_INPUT, s)
#  define input_trace_printf(fmt, ...) \
    trace_printf(NOTE_TAG_INPUT, fmt, ##__VA_ARGS__)
#  define input_trace_diag(id, fmt, ...) \
    trace_diag(NOTE_TAG_INPUT, id, fmt, ##__VA_ARGS__)
#else
#  define input_trace_begin()
#  define input_trace_end()
#  define input_trace_beginex(name)
#  define input_trace_endex(name)
#  define input_trace_mark(s)
#  define input_trace_printf(...)
#  define input_trace_diag(...)
#endif

#ifdef CONFIG_TRACE_LIBS
#  define libs_trace_begin() trace_begin(NOTE_TAG_LIBS)
#  define libs_trace_end() trace_end(NOTE_TAG_LIBS)
#  define libs_trace_beginex(name) trace_beginex(NOTE_TAG_LIBS, name)
#  define libs_trace_endex(name) trace_endex(NOTE_TAG_LIBS, name)
#  define libs_trace_mark(s) trace_mark(NOTE_TAG_LIBS, s)
#  define libs_trace_printf(fmt, ...) \
    trace_printf(NOTE_TAG_LIBS, fmt, ##__VA_ARGS__)
#  define libs_trace_diag(id, fmt, ...) \
    trace_diag(NOTE_TAG_LIBS, id, fmt, ##__VA_ARGS__)
#else
#  define libs_trace_begin()
#  define libs_trace_end()
#  define libs_trace_beginex(name)
#  define libs_trace_endex(name)
#  define libs_trace_mark(s)
#  define libs_trace_printf(...)
#  define libs_trace_diag(...)
#endif

#ifdef CONFIG_TRACE_MM
#  define mm_trace_begin() trace_begin(NOTE_TAG_MM)
#  define mm_trace_end() trace_end(NOTE_TAG_MM)
#  define mm_trace_beginex(name) trace_beginex(NOTE_TAG_MM, name)
#  define mm_trace_endex(name) trace_endex(NOTE_TAG_MM, name)
#  define mm_trace_mark(s) trace_mark(NOTE_TAG_MM, s)
#  define mm_trace_printf(fmt, ...) \
    trace_printf(NOTE_TAG_MM, fmt, ##__VA_ARGS__)
#  define mm_trace_diag(id, fmt, ...) \
    trace_diag(NOTE_TAG_MM, id, fmt, ##__VA_ARGS__)
#else
#  define mm_trace_begin()
#  define mm_trace_end()
#  define mm_trace_beginex(name)
#  define mm_trace_endex(name)
#  define mm_trace_mark(s)
#  define mm_trace_printf(...)
#  define mm_trace_diag(...)
#endif

#ifdef CONFIG_TRACE_NET
#  define net_trace_begin() trace_begin(NOTE_TAG_NET)
#  define net_trace_end() trace_end(NOTE_TAG_NET)
#  define net_trace_beginex(name) trace_beginex(NOTE_TAG_NET, name)
#  define net_trace_endex(name) trace_endex(NOTE_TAG_NET, name)
#  define net_trace_mark(s) trace_mark(NOTE_TAG_NET, s)
#  define net_trace_printf(fmt, ...) \
    trace_printf(NOTE_TAG_NET, fmt, ##__VA_ARGS__)
#  define net_trace_diag(id, fmt, ...) \
    trace_diag(NOTE_TAG_NET, id, fmt, ##__VA_ARGS__)
#else
#  define net_trace_begin()
#  define net_trace_end()
#  define net_trace_beginex(name)
#  define net_trace_endex(name)
#  define net_trace_mark(s)
#  define net_trace_printf(...)
#  define net_trace_diag(...)
#endif

#ifdef CONFIG_TRACE_SCHED
#  define sched_trace_begin() trace_begin(NOTE_TAG_SCHED)
#  define sched_trace_end() trace_end(NOTE_TAG_SCHED)
#  define sched_trace_beginex(name) trace_beginex(NOTE_TAG_SCHED, name)
#  define sched_trace_endex(name) trace_endex(NOTE_TAG_SCHED, name)
#  define sched_trace_mark(s) trace_mark(NOTE_TAG_SCHED, s)
#  define sched_trace_printf(fmt, ...) \
    trace_printf(NOTE_TAG_SCHED, fmt, ##__VA_ARGS__)
#  define sched_trace_diag(id, fmt, ...) \
    trace_diag(NOTE_TAG_SCHED, id, fmt, ##__VA_ARGS__)
#else
#  define sched_trace_begin()
#  define sched_trace_end()
#  define sched_trace_beginex(name)
#  define sched_trace_endex(name)
#  define sched_trace_mark(s)
#  define sched_trace_printf(...)
#  define sched_trace_diag(...)
#endif

#ifdef CONFIG_TRACE_VIDEO
#  define video_trace_begin() trace_begin(NOTE_TAG_VIDEO)
#  define video_trace_end() trace_end(NOTE_TAG_VIDEO)
#  define video_trace_beginex(name) trace_beginex(NOTE_TAG_VIDEO, name)
#  define video_trace_endex(name) trace_endex(NOTE_TAG_VIDEO, name)
#  define video_trace_mark(s) trace_mark(NOTE_TAG_VIDEO, s)
#  define video_trace_printf(fmt, ...) \
    trace_printf(NOTE_TAG_VIDEO, fmt, ##__VA_ARGS__)
#  define video_trace_diag(id, fmt, ...) \
    trace_diag(NOTE_TAG_VIDEO, id, fmt, ##__VA_ARGS__)
#else
#  define video_trace_begin()
#  define video_trace_end()
#  define video_trace_beginex(name)
#  define video_trace_endex(name)
#  define video_trace_mark(s)
#  define video_trace_printf(...)
#  define video_trace_diag(...)
#endif

#ifdef CONFIG_TRACE_WIRELESS
#  define wireless_trace_begin() trace_begin(NOTE_TAG_WIRLESS)
#  define wireless_trace_end() trace_end(NOTE_TAG_WIRLESS)
#  define wireless_trace_beginex(name) trace_beginex(NOTE_TAG_WIRLESS, name)
#  define wireless_trace_endex(name) trace_endex(NOTE_TAG_WIRLESS, name)
#  define wireless_trace_mark(s) trace_mark(NOTE_TAG_WIRLESS, s)
#  define wireless_trace_printf(fmt, ...) \
    trace_printf(NOTE_TAG_WIRLESS, fmt, ##__VA_ARGS__)
#  define wireless_trace_diag(id, fmt, ...) \
    trace_diag(NOTE_TAG_WIRLESS, id, fmt, ##__VA_ARGS__)
#else
#  define wireless_trace_begin()
#  define wireless_trace_end()
#  define wireless_trace_beginex(name)
#  define wireless_trace_endex(name)
#  define wireless_trace_mark(s)
#  define wireless_trace_printf(...)
#  define wireless_trace_diag(...)
#endif

/* Rpmsg and rptun fault reporting hooks.  The fault sites call these
 * through rpmsg_diag()/rptun_diag(), which also emit the syslog error.
 * They expand to nothing until the diagnostic record API is available.
 */

#define rpmsg_trace_diag(level, id, fmt, ...)
#define rptun_trace_diag(level, id, fmt, ...)

/* Diagnostic IDs */

#define DIAG_MM_ALLOC_FAIL       0
#define DIAG_MM_FREE_FAIL        1

/* Boot timing tracepoints: wrap the common trace macros with NXTAG_BOOT
 * so the milestones of the bring-up and the shutdown are easy to filter.
 */

#ifdef CONFIG_TRACE_BOOT
#  define boot_trace_begin()              trace_begin(NXTAG_BOOT)
#  define boot_trace_end()                trace_end(NXTAG_BOOT)
#  define boot_trace_beginex(name)        trace_beginex(NXTAG_BOOT, name)
#  define boot_trace_endex(name)          trace_endex(NXTAG_BOOT, name)
#  define boot_trace_mark(s)              sched_note_mark(NXTAG_BOOT, s)
#  define boot_trace_printf(fmt, ...) \
    trace_printf(NXTAG_BOOT, fmt, ##__VA_ARGS__)
#  define boot_trace_mark_once(s)       do                        \
                                        {                         \
                                          static bool once = false; \
                                          if (!once)               \
                                            {                       \
                                              boot_trace_mark(s);   \
                                              once = true;          \
                                            }                       \
                                        }  while (0)
#else
#  define boot_trace_begin()
#  define boot_trace_end()
#  define boot_trace_beginex(name)
#  define boot_trace_endex(name)
#  define boot_trace_mark(s)
#  define boot_trace_printf(fmt, ...)
#  define boot_trace_mark_once(s)
#endif

/* Network module diagnostic IDs */

#define DIAG_NET_BASE                    961030000
#define DIAG_NET_DHCP_FAIL               (DIAG_NET_BASE + 1)  /* 961030001 */
#define DIAG_NET_DNS_FAIL                (DIAG_NET_BASE + 2)  /* 961030002 */
#define DIAG_NET_NTP_FAIL                (DIAG_NET_BASE + 3)  /* 961030003 */
#define DIAG_NET_CONN_STATE_ABNORM       (DIAG_NET_BASE + 4)  /* 961030004 */
#define DIAG_NET_WIFI_SCAN_FAIL          (DIAG_NET_BASE + 5)  /* 961030005 */
#define DIAG_NET_WIFI_CONNECT_FAIL       (DIAG_NET_BASE + 6)  /* 961030006 */
#define DIAG_NET_CARRIER_OFF             (DIAG_NET_BASE + 7)  /* 961030007 */
#define DIAG_NET_NIC_START_FAIL          (DIAG_NET_BASE + 10) /* 961030010 */
#define DIAG_NET_DNS_LATENCY_HIGH        (DIAG_NET_BASE + 13) /* 961030013 */
#define DIAG_NET_TCP_LATENCY_HIGH        (DIAG_NET_BASE + 14) /* 961030014 */

/* DIAG_NET_DHCP_FAIL (961030001) ErrorCode definitions */

#define DIAG_NET_DHCP_ERR_DISCOVER_SEND   1  /* DISCOVER send failed */
#define DIAG_NET_DHCP_ERR_DISCOVER_RECV   2  /* DISCOVER recv socket error */
#define DIAG_NET_DHCP_ERR_NO_OFFER        3  /* No OFFER response (timeout) */
#define DIAG_NET_DHCP_ERR_REQUEST_SEND    4  /* REQUEST send failed */
#define DIAG_NET_DHCP_ERR_NAK             5  /* Received NAK (server rejected) */
#define DIAG_NET_DHCP_ERR_REQUEST_RECV    6  /* REQUEST recv socket error */
#define DIAG_NET_DHCP_ERR_NO_ACK          7  /* No ACK response (timeout) */
#define DIAG_NET_DHCP_ERR_IP_CONFLICT     8  /* IP conflict (ACD detected) */
#define DIAG_NET_DHCP_ERR_INIT_FAIL       9  /* DHCP client init failed */
#define DIAG_NET_DHCP_ERR_LEASE_LOST      10 /* Lease lost (renew failed) */
#define DIAG_NET_DHCP_ERR_IPV4LL_FALLBACK 11 /* Fallback to IPv4LL */

/* DIAG_NET_DNS_FAIL (961030002) ErrorCode definitions */

#define DIAG_NET_DNS_ERR_TIMEOUT          1  /* Query timeout (retries exhausted) */
#define DIAG_NET_DNS_ERR_NO_SERVER        2  /* No DNS server configured */
#define DIAG_NET_DNS_ERR_PARSE            3  /* Response parse error */

/* DIAG_NET_CONN_STATE_ABNORM (961030004) ErrorCode definitions */

#define DIAG_NET_ERR_ARP_UNREACHABLE      1  /* ARP no response (target unreachable) */
#define DIAG_NET_ERR_GW_MAC_CHANGED       2  /* Gateway MAC address changed */
#define DIAG_NET_ERR_IOB_STALL            3  /* IOB allocation stalled for too long */
#define DIAG_NET_ERR_TCP_RETRANS          4  /* TCP retransmission limit exceeded */
#define DIAG_NET_ERR_UDP_SEND_FAIL        5  /* UDP send failure */

/* DIAG_NET_DNS_LATENCY_HIGH (961030013) threshold (ms) */

#define DIAG_NET_DNS_LATENCY_THRESHOLD_MS 1000

#endif /* __INCLUDE_NUTTX_TRACE_H */
