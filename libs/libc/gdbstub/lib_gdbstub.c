/****************************************************************************
 * libs/libc/gdbstub/lib_gdbstub.c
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

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <ctype.h>
#include <elf.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <sys/param.h>
#include <sys/types.h>

#include <nuttx/nuttx.h>
#include <nuttx/sched.h>
#include <nuttx/ascii.h>
#include <nuttx/gdbstub.h>
#include <inttypes.h>

#include <hex2bin.h>

#include <nuttx/lib/lib.h>
#include <nuttx/clock.h>
#include <nuttx/panic_notifier.h>
#include <nuttx/nuttx.h>
#include <nuttx/syslog/syslog.h>
#include <nuttx/debug.h>
#include <nuttx/memoryregion.h>
#include <nuttx/streams.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef CONFIG_LIBC_GDBSTUB_DEBUG
#  define GDB_DEBUG(stat, ...) \
          lib_sprintf((FAR struct lib_outstream_s *)&state->stream, \
                      ##__VA_ARGS__)
#  define GDB_ASSERT() __assert(__FILE__, __LINE__, 0)
#else
#  define GDB_DEBUG(...)
#  define GDB_ASSERT() do {} while (0)
#endif

#define BUFSIZE CONFIG_LIBC_GDBSTUB_PKTSIZE

#define REPBIAS 29
#define REPSIZE (255 - REPBIAS)

#define IS_SPECIAL_CHARACTERS(c) \
        ((c) == '#' || (c) == '$' || (c) == '}' || (c) == '*')

/* Architecture can overwrite the default XCPTCONTEXT alignment */

#ifndef XCPTCONTEXT_ALIGN
#  define XCPTCONTEXT_ALIGN 16
#endif

#define PID0_REPLACE INT32_MAX

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gdb_state_s
{
  uint8_t running_regs[XCPTCONTEXT_SIZE]; /* Registers of running thread */
#ifdef CONFIG_LIBC_GDBSTUB_DEBUG
  struct lib_syslograwstream_s stream;
#endif
  gdb_send_func_t send;                   /* Send buffer to gdb */
  gdb_recv_func_t recv;                   /* Recv buffer from gdb */
  bool nonblock;                          /* Recv returns 0 if no data */
  FAR void *priv;                         /* Private data for transport */
  gdb_monitor_func_t monitor;             /* Monitor will be called when gdb
                                           * receive a monitor command
                                           */
  int last_stopreason;                    /* Last stop reason */
  FAR void *last_stopaddr;                /* Last stop address */
  pid_t pid;                              /* Current NuttX thread pid */
  FAR char *pkt_next;                     /* Pointer to next byte in packet */
  FAR char *pkt_buf;                      /* Packet buffer */
  size_t pkt_size;                        /* Packet buffer size */
  size_t pkt_len;                         /* Packet send and receive length */
  FAR char *rx_buf;                       /* RX read-ahead buffer */
  size_t rx_size;                         /* RX buffer size */
  size_t rx_pos;                          /* RX buffer read position */
  size_t rx_len;                          /* RX buffer valid length */
  FAR char *tx_buf;                       /* TX coalescing buffer */
  size_t tx_size;                         /* TX buffer size */
  size_t tx_pos;                          /* Current TX buffer position */
  int panic_timeout;                      /* <0 infinite, 0 disabled, >0 s */
  struct notifier_block nb;               /* Panic notifier block */
  FAR void *xcpregs;                      /* Pointer to the registers in
                                           * context. */
};

struct gdb_debugpoint_s
{
  int type;
  FAR void *addr;
  size_t size;
  debug_callback_t callback;
  FAR void *arg;
};

typedef CODE ssize_t (*gdb_format_func_t)(FAR void *buf, size_t buf_len,
                                          FAR const void *data,
                                          size_t data_len);

/* Calculate remaining space in packet from ptr_next position. */

#define gdb_remaining_len(state) ((state)->pkt_len - \
                                  ((state)->pkt_next - (state)->pkt_buf))

/****************************************************************************
 * Private Data
 ****************************************************************************/

#ifdef CONFIG_BOARD_MEMORY_RANGE
static const struct memory_region_s g_memory_region[] =
{
  CONFIG_BOARD_MEMORY_RANGE
};
#endif

#if defined(CONFIG_SMP) && defined(CONFIG_ARCH_HAVE_DEBUG)
static struct cpu_call_data_s g_call_data;
#endif

/****************************************************************************
 * Private Functions Prototypes
 ****************************************************************************/

/* System functions, supported by all stubs */

static int gdb_getchar(FAR struct gdb_state_s *state);
static int gdb_putchar(FAR struct gdb_state_s *state, int ch,
                       FAR char *csum);
static void gdb_escapechar(FAR struct gdb_state_s *state, char c,
                           FAR char *csum);
static size_t gdb_count_repeat(FAR const char *data, size_t data_len);

/* Packet functions */

static int gdb_send_packet(FAR struct gdb_state_s *state);
static int gdb_recv_packet(FAR struct gdb_state_s *state);
static int gdb_recv_ack(FAR struct gdb_state_s *state);

/* Data format */

static ssize_t gdb_bin2hex(FAR void *buf, size_t buf_len,
                           FAR const void *data, size_t data_len);
static ssize_t gdb_hex2bin(FAR void *buf, size_t buf_len,
                           FAR const void *data, size_t data_len);

/* Packet creation helpers */

static int gdb_send_ok_packet(FAR struct gdb_state_s *state);
static int gdb_send_error_packet(FAR struct gdb_state_s *state,
                                 unsigned char error);

/* Command functions */

static ssize_t gdb_get_memory(FAR struct gdb_state_s *state,
                              FAR void *buf, size_t buf_len,
                              uintptr_t addr, size_t len,
                              gdb_format_func_t format);
static ssize_t gdb_put_memory(FAR struct gdb_state_s *state,
                              FAR const void *buf, size_t buf_len,
                              uintptr_t addr, size_t len,
                              gdb_format_func_t format);

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Packet buffer Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gdb_expect_separator
 *
 * Description:
 *   Check if the next byte in the packet is a separator.
 *
 * Input Parameters:
 *   state - The pointer to the GDB state structure.
 *   c     - The expected separator.
 *
 * Returned Value:
 *   0 on success, -EINVAL on error.
 *
 ****************************************************************************/

static int gdb_expect_separator(FAR struct gdb_state_s *state, char c)
{
  if (!state->pkt_next || *state->pkt_next != c)
    {
      return -EINVAL;
    }
  else
    {
      state->pkt_next++;
    }

  return 0;
}

/****************************************************************************
 * Name: gdb_expect_integer
 *
 * Description:
 *   Parse an integer argument from the packet.
 *
 * Input Parameters:
 *   state - The pointer to the GDB state structure.
 *   arg   - The parsed integer argument.
 *
 * Returned Value:
 *   0 on success
 *
 ****************************************************************************/

static int gdb_expect_integer(FAR struct gdb_state_s *state,
                              FAR uintptr_t *arg)
{
  size_t len = gdb_remaining_len(state);
  char tmp = state->pkt_next[len];

  state->pkt_next[len] = '\0';
  *arg = strtoul(state->pkt_next, &state->pkt_next, 16);
  state->pkt_next[len] = tmp;
  return 0;
}

/****************************************************************************
 * Name: gdb_expect_addr_length
 *
 * Description:
 *   Parse an address and length argument from the packet.
 *
 * Input Parameters:
 *   state - The pointer to the GDB state structure.
 *   addr  - The parsed address.
 *   length - The parsed length.
 *
 * Returned Value:
 *   0 on success, -EINVAL on error.
 *
 ****************************************************************************/

static int gdb_expect_addr_length(FAR struct gdb_state_s *state,
                                  FAR uintptr_t *addr, FAR size_t *length)
{
  int ret;

  ret = gdb_expect_integer(state, addr);
  if (ret < 0)
    {
      return ret;
    }

  ret = gdb_expect_separator(state, ',');
  if (ret < 0)
    {
      return ret;
    }

  return gdb_expect_integer(state, length);
}

/****************************************************************************
 * Packet Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gdb_putchar_direct
 *
 * Description:
 *   Send a character to the GDB server directly.
 *
 * Input Parameters:
 *   state   - The pointer to the GDB state structure.
 *   ch      - The character to be sent.
 *   csum    - The checksum pointer (optional).
 *
 * Returned Value:
 *   The character sent to the GDB server.
 *
 ****************************************************************************/

static int gdb_putchar_direct(FAR struct gdb_state_s *state, int ch,
                              FAR char *csum)
{
  char tmp = ch & 0xff;
  ssize_t ret;

  ret = state->send(state->priv, &tmp, 1);
  if (ret < 0)
    {
      return ret;
    }

  if (csum)
    {
      *csum += tmp;
    }

  return tmp;
}

/****************************************************************************
 * Name: gdb_putchar_flush
 *
 * Description:
 *   Flush the buffered outgoing packet.
 *
 * Input Parameters:
 *   state   - The pointer to the GDB state structure.
 *
 * Returned Value:
 *   Error code returned by the send function.
 *
 ****************************************************************************/

static int gdb_putchar_flush(FAR struct gdb_state_s *state)
{
  int ret = 0;

  if (state->tx_pos > 0)
    {
      ret = state->send(state->priv, state->tx_buf, state->tx_pos);
      if (ret < 0)
        {
          return ret;
        }

      state->tx_pos = 0;
    }

  return ret;
}

/****************************************************************************
 * Name: gdb_putchar
 *
 * Description:
 *   Buffer a character for the current outgoing packet.
 *
 * Input Parameters:
 *   state   - The pointer to the GDB state structure.
 *   ch      - The character to be buffered.
 *   csum    - The checksum pointer (optional).
 *
 * Returned Value:
 *   The buffered character, or a negative value on error.
 *
 ****************************************************************************/

static int gdb_putchar(FAR struct gdb_state_s *state, int ch,
                       FAR char *csum)
{
  char tmp = ch & 0xff;

  if (!state->tx_size)
    {
      return gdb_putchar_direct(state, ch, csum);
    }

  if (state->tx_pos >= state->tx_size)
    {
      GDB_DEBUG(state, "Tx buffer overflow\n");
      return -EOVERFLOW;
    }

  state->tx_buf[state->tx_pos++] = tmp;
  if (csum)
    {
      *csum += tmp;
    }

  return tmp;
}

/****************************************************************************
 * Name: gdb_escapechar
 *
 * Description:
 *   Send out a char, do escaping if necessary.
 *   Do note that for RLE encoded data, the length byte should NOT escape.
 *   See gdb src of remote.c remote_target::read_frame
 *
 * Input Parameters:
 *   state   - The pointer to the GDB state structure.
 *   ch      - The character to be sent.
 *   csum    - The checksum.
 *
 ****************************************************************************/

static void gdb_escapechar(FAR struct gdb_state_s *state, char c,
                           FAR char *csum)
{
  if (IS_SPECIAL_CHARACTERS(c))
    {
      gdb_putchar(state, '}', csum);
      gdb_putchar(state, c ^ 0x20, csum); /* See https://sourceware.org/gdb/current/onlinedocs/gdb.html/Overview.html#Binary-Data */
    }
  else
    {
      gdb_putchar(state, c, csum);
    }
}

/****************************************************************************
 * Name: gdb_getchar
 *
 * Description:
 *  Get a character from the GDB server.
 *
 * Input Parameters:
 *   state   - The pointer to the GDB state structure.
 *
 * Returned Value:
 *   The character read from the GDB server.
 *
 ****************************************************************************/

static int gdb_getchar(FAR struct gdb_state_s *state)
{
  ssize_t ret;

  if (state->rx_size == 0)
    {
      unsigned char tmp;

      do
        {
          ret = state->recv(state->priv, &tmp, 1);
        }
      while (ret == 0 && state->nonblock);

      if (ret == 0)
        {
          return -ECONNRESET;
        }

      return ret > 0 ? tmp : ret;
    }

  if (state->rx_pos < state->rx_len)
    {
      return state->rx_buf[state->rx_pos++];
    }

  state->rx_pos = 0;
  state->rx_len = 0;

  /* NOTE: The transport may block until data is available. */

  while (state->rx_len == 0)
    {
      ret = state->recv(state->priv, state->rx_buf, state->rx_size);
      if (ret < 0)
        {
          return ret;
        }
      else if (ret == 0 && !state->nonblock)
        {
          return -ECONNRESET;
        }

      state->rx_len = ret;
    }

  return state->rx_buf[state->rx_pos++];
}

/****************************************************************************
 * Name: gdb_send_packet
 *
 * Description:
 *   Transmits a packet of data.
 *   Packets are of the form: $<packet-data>#<checksum>
 *
 * Input Parameters:
 *   state - The pointer to the GDB state structure.
 *
 * Returned Value:
 *   0       if the packet was transmitted and acknowledged.
 *   1       if the packet was transmitted but not acknowledged.
 *   Negative value on error.
 *
 ****************************************************************************/

static int gdb_send_packet(FAR struct gdb_state_s *state)
{
  FAR char *buf = state->pkt_buf;
  size_t len = state->pkt_len;
  size_t i = 0;
  char csum = 0;
  char hex[2];
  int ret;

  ret = gdb_putchar(state, '$', NULL); /* Send packet start, no checksum */
  if (ret < 0)
    {
      return ret;
    }

#ifdef CONFIG_LIBC_GDBSTUB_DEBUG
  {
    size_t p;

    GDB_DEBUG(state, "-> ");
    for (p = 0; p < len; p++)
      {
        if (isprint(buf[p]))
          {
            GDB_DEBUG(state, "%c", buf[p]);
          }
        else
          {
            GDB_DEBUG(state, "\\x%02x", buf[p] & 0xff);
          }
      }

    GDB_DEBUG(state, "\n");
  }
#endif

  while (i < len)
    {
      const char c = buf[i];
      size_t count = gdb_count_repeat(&buf[i], len - i);

      i += count;

      /* GDB cannot process repeated special characters. */

      if (IS_SPECIAL_CHARACTERS(c))
        {
          while (count--)
            {
              gdb_escapechar(state, c, &csum);
            }

          continue;
        }

      if (count <= 3)
        {
          while (count-- > 0)
            {
              gdb_escapechar(state, c, &csum);
            }

          continue;
        }

      gdb_escapechar(state, c, &csum);  /* The data to repeat */
      count--;

      /* Avoid special repeat count. */

      count += REPBIAS;
      if (count == '$')
        {
          gdb_escapechar(state, c, &csum);
          gdb_escapechar(state, c, &csum);
          count -= 2;
        }
      else if (count == '#' || count == 126)
        {
          gdb_escapechar(state, c, &csum);
          count -= 1;
        }

      gdb_putchar(state, '*', &csum);
      gdb_putchar(state, count, &csum);
    }

  /* Append the end marker and checksum to the packet */

  gdb_putchar(state, '#', NULL);
  ret = gdb_bin2hex(hex, sizeof(hex), &csum, 1);
  if (ret < 0)
    {
      return ret;
    }

  gdb_putchar(state, hex[0], NULL);
  gdb_putchar(state, hex[1], NULL);

  ret = gdb_putchar_flush(state);
  if (ret < 0)
    {
      return ret;
    }

  return gdb_recv_ack(state);
}

/****************************************************************************
 * Name: gdb_recv_packet
 *
 * Description:
 *   Receives a packet of data, assuming a 7-bit clean connection.
 *
 * Input Parameters:
 *   state   - The pointer to the GDB state structure.
 *
 * Returned Value:
 *   0          if the packet was received.
 *   -EIO       if the packet was not received.
 *   -EOVERFLOW if the packet was too long.
 *   Negative value on error.
 *
 ****************************************************************************/

static int gdb_recv_packet(FAR struct gdb_state_s *state)
{
  bool escaping = false;
  char expected;
  char buf[2];
  char csum;
  int ret;

  /* Wait for packet start */

  do
    {
      while (1)
        {
          ret = gdb_getchar(state);
          if (ret < 0)
            {
              return ret;
            }
          else if (ret == '$')
            {
              /* Detected start of packet. */

              break;
            }
          else if (ret == ASCII_ETX)
            {
              state->pkt_buf[0] = ASCII_ETX;
              state->pkt_len = 1;
              return 0;
            }
        }

      /* Read until checksum */

      csum = 0;
      state->pkt_len = 0;
      while (1)
        {
          ret = gdb_getchar(state);
          if (ret < 0) /* Error receiving character */
            {
              return ret;
            }
          else if (ret == '}')
            {
              csum += ret;
              escaping = true;
              continue;
            }
          else if (escaping)
            {
              csum += ret;
              ret ^= 0x20;
              escaping = false;
            }
          else if (ret == '#') /* End of packet */
            {
              break;
            }
          else
            {
              csum += ret;
            }

          /* Normal or escaped data */

          if (state->pkt_len >= state->pkt_size)
            {
              GDB_DEBUG(state, "packet buffer overflow\n");
              return -EOVERFLOW;
            }

          state->pkt_buf[state->pkt_len++] = (char)ret;
        }
    }
  while (state->pkt_len == 0); /* Ignore empty packets */

  /* Receive the checksum (two hex digits). Read it through gdb_getchar()
   * so that a transport which blocks until the full requested length is
   * available is not forced to supply two bytes at once.
   */

  ret = gdb_getchar(state);
  if (ret < 0)
    {
      return ret;
    }

  buf[0] = ret;

  ret = gdb_getchar(state);
  if (ret < 0)
    {
      return ret;
    }

  buf[1] = ret;

#ifdef CONFIG_LIBC_GDBSTUB_DEBUG
  {
    size_t p;

    GDB_DEBUG(state, "<- ");
    for (p = 0; p < state->pkt_len; p++)
      {
        if (isprint(state->pkt_buf[p]))
          {
            GDB_DEBUG(state, "%c", state->pkt_buf[p]);
          }
        else
          {
            GDB_DEBUG(state, "\\x%02x", state->pkt_buf[p] & 0xff);
          }
      }

    GDB_DEBUG(state, "\n");
  }
#endif

  ret = gdb_hex2bin(&expected, 1, buf, 2);
  if (ret < 0)
    {
      return ret;
    }

  if (csum != expected) /* Verify */
    {
      GDB_DEBUG(state, "received packet with bad checksum\n");
      gdb_putchar_direct(state, '-', NULL); /* Send packet nack */
      return -EIO;
    }

  gdb_putchar_direct(state, '+', NULL); /* Send packet ack */
  state->pkt_next = state->pkt_buf;
  return 0;
}

/****************************************************************************
 * Name: gdb_recv_ack
 *
 * Description:
 *   Receive a packet acknowledgment.
 *
 * Input Parameters:
 *   state - The pointer to the GDB state structure.
 *
 * Returned Value:
 *   0       if an ACK (+) was received
 *   1       if a NACK (-) was received
 *   -EINVAL if a bad response was received
 *
 ****************************************************************************/

static int gdb_recv_ack(FAR struct gdb_state_s *state)
{
  int response;

  switch (response = gdb_getchar(state)) /* Wait for packet ack */
    {
      case '+': /* Packet acknowledged */
        return 0;
      case '-': /* Packet negative acknowledged */
        return 1;
      default: /* Bad response! */
        GDB_DEBUG(state, "received bad packet response: 0x%2x\n", response);
        return -EINVAL;
    }
}

/****************************************************************************
 * Data Encoding/Decoding
 ****************************************************************************/

/****************************************************************************
 * Name: gdb_bin2hex
 *
 * Description:
 *   Encode data to its hex-value representation in a buffer.
 *
 * Input Parameters:
 *   buf      - The buffer to encode to.
 *   buf_len  - The length of the buffer.
 *   data     - The data to encode.
 *   data_len - The length of the data to encode.
 *
 * Returned Value:
 *    The number of bytes written to buf on success.
 *    -EOVERFLOW if the buffer is too small.
 *
 ****************************************************************************/

static ssize_t gdb_bin2hex(FAR void *buf, size_t buf_len,
                           FAR const void *data, size_t data_len)
{
  size_t ret = hex_encode(data, data_len, buf, buf_len);

  /* hex_encode() also returns 0 for empty input, which is success here. */

  if (ret == 0 && data_len != 0)
    {
      return -EOVERFLOW; /* Buffer too small */
    }

  return ret;
}

/****************************************************************************
 * Name: gdb_hex2bin
 *
 * Description:
 *   Decode data from its hex-value representation to a buffer.
 *
 * Input Parameters:
 *   buf      - The buffer containing the encoded data.
 *   buf_len  - The length of the buffer.
 *   data     - The buffer to store the decoded data.
 *   data_len - The length of the data to decode.
 *
 * Returned Value:
 *   The number of bytes written to data on success.
 *   -EOVERFLOW if the buffer is too small.
 *   Negative value on error.
 *
 ****************************************************************************/

static ssize_t gdb_hex2bin(FAR void *buf, size_t buf_len,
                           FAR const void *data, size_t data_len)
{
  size_t ret;

  /* hex_decode() returns 0 for empty input too; without this early
   * return it would be mistaken for junk.
   */

  if (data_len == 0)
    {
      return 0;
    }

  if (buf_len * 2 < data_len)
    {
      return -EOVERFLOW; /* Buffer too small */
    }

  ret = hex_decode((FAR const char *)data, data_len,
                   (FAR uint8_t *)buf, buf_len);
  if (ret == 0)
    {
      return -EINVAL; /* Buffer contained junk. */
    }

  return (ssize_t)ret;
}

/****************************************************************************
 * Name: gdb_memcpy
 *
 * Description:
 *   Copy data from src to dest.
 *
 * Input Parameters:
 *   dest - The destination buffer.
 *   src  - The source buffer.
 *   len  - The length of the data to copy.
 *
 * Returned Value:
 *   The destination buffer.
 *
 ****************************************************************************/

static FAR void *gdb_memcpy(FAR void *dest, FAR const void *src, size_t len)
{
#ifdef CONFIG_MM_KASAN
  FAR char *d = dest;
  FAR const char *s = src;

  while (len--)
    {
      *d++ = *s++;
    }

  return dest;
#else
  return memcpy(dest, src, len);
#endif
}

/****************************************************************************
 * Name: gdb_count_repeat
 *
 * Description:
 *   Get how many bytes are repeated in coming data.
 *
 * Input Parameters:
 *   data     - The buffer containing the encoded data.
 *   data_len - The length of the data to decode.
 *
 * Returned Value:
 *     The number of bytes repeated, at maximum of REPSIZE.
 *
 ****************************************************************************/

static size_t gdb_count_repeat(FAR const char *data, size_t data_len)
{
  char c = data[0];
  size_t i = 1;

  while (i < data_len && data[i] == c && i < REPSIZE)
    {
      i++;
    }

  return i;
}

/****************************************************************************
 * Name: gdb_is_valid_region
 * Description:
 *   Check if the address is in the memory region.
 *
 ****************************************************************************/

static bool gdb_is_valid_region(FAR struct gdb_state_s *state,
                                uintptr_t addr, size_t len, uint32_t flags)
{
#ifdef CONFIG_BOARD_MEMORY_RANGE
  FAR const struct memory_region_s *region = g_memory_region;

  while (region->start < region->end)
    {
      if (addr >= region->start &&
          addr <= region->end - len &&
          (region->flags & flags) == flags)
        {
          return true;
        }

      region++;
    }

  return false;
#else
  return true;
#endif
}

/****************************************************************************
 * Command Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gdb_get_memory
 *
 * Description:
 *  Get data from memory.
 *
 * Input Parameters:
 *   state   - The state structure.
 *   buf     - The buffer to store the encoded data.
 *   buf_len - The length of the buffer.
 *   addr    - The address to read from.
 *   len     - The length of the data to read.
 *   format  - The formatting function to use.
 *
 * Returned Value:
 *   The number of bytes written to buf on success.
 *   Negative value on error.
 *
 ****************************************************************************/

static ssize_t gdb_get_memory(FAR struct gdb_state_s *state,
                              FAR void *buf, size_t buf_len,
                              uintptr_t addr, size_t len,
                              gdb_format_func_t format)
{
  ssize_t ret = -EINVAL;

  if (gdb_is_valid_region(state, addr, len, PF_R))
    {
      if (format)
        {
          return format(buf, buf_len, (FAR const void *)addr, len);
        }
      else
        {
          ret = MIN(len, buf_len);
          gdb_memcpy(buf, (FAR const void *)addr, ret);
        }
    }

  return ret;
}

/****************************************************************************
 * Name: gdb_put_memory
 *
 * Description:
 *   Put data from buf into memory.
 *
 * Input Parameters:
 *   state   - The pointer to the GDB state structure.
 *   buf     - The buffer containing the encoded data.
 *   buf_len - The length of the buffer.
 *   addr    - The address to write to.
 *   len     - The length of the data to write.
 *   format  - The formatting function to use.
 *
 * Returned Value:
 *   The number of bytes written to addr on success.
 *   Negative value on error.
 *
 ****************************************************************************/

static ssize_t gdb_put_memory(FAR struct gdb_state_s *state,
                              FAR const void *buf, size_t buf_len,
                              uintptr_t addr, size_t len,
                              gdb_format_func_t format)
{
  ssize_t ret = -EINVAL;

  if (gdb_is_valid_region(state, addr, len, PF_W))
    {
      if (format)
        {
          return format((FAR void *)addr, len, buf, buf_len);
        }
      else
        {
          ret = MIN(len, buf_len);
          gdb_memcpy((FAR void *)addr, buf, ret);
        }
    }

  return ret;
}

/****************************************************************************
 * Packet Creation Helpers
 ****************************************************************************/

/****************************************************************************
 * Name: gdb_send_ok_packet
 *
 * Description:
 *   Send OK packet.
 *
 * Input Parameters:
 *   state   - The pointer to the GDB state structure.
 *
 * Returned Value:
 *    Zero on success.
 *    Negative value on error.
 *
 ****************************************************************************/

static int gdb_send_ok_packet(FAR struct gdb_state_s *state)
{
  state->pkt_buf[0] = 'O';
  state->pkt_buf[1] = 'K';
  state->pkt_len = 2;

  return gdb_send_packet(state);
}

/****************************************************************************
 * Name: gdb_send_signal_packet
 *
 * Description:
 *   Send a signal packet (S AA).
 *
 * Input Parameters:
 *   state   - The pointer to the GDB state structure.
 *   signal  - The signal to send.
 *
 * Returned Value:
 *   Zero on success.
 *   Negative value on error.
 *
 ****************************************************************************/

static int gdb_send_signal_packet(FAR struct gdb_state_s *state,
                                  unsigned char signal)
{
  int ret;

  state->pkt_buf[0] = 'S';
  ret = gdb_bin2hex(&state->pkt_buf[1], state->pkt_size - 1,
                    &signal, 1);
  if (ret < 0)
    {
      return ret;
    }

  state->pkt_len = 1 + ret;
  return gdb_send_packet(state);
}

/****************************************************************************
 * Name: gdb_send_error_packet
 *
 * Description:
 *   Send a error packet (E AA).
 *
 * Input Parameters:
 *   state   - The pointer to the GDB state structure.
 *   error   - The error to send.
 *
 * Returned Value:
 *   Zero on success.
 *   Negative value on error.
 *
 ****************************************************************************/

static int gdb_send_error_packet(FAR struct gdb_state_s *state,
                                 unsigned char error)
{
  int ret;

  state->pkt_buf[0] = 'E';
  ret = gdb_bin2hex(&state->pkt_buf[1], state->pkt_size - 1,
                    &error, 1);
  if (ret < 0)
    {
      return ret;
    }

  state->pkt_len = 1 + ret;
  return gdb_send_packet(state);
}

/****************************************************************************
 * Communication Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gdb_update_regcache
 *
 * Description:
 *   Get the registers of the specified task.
 *
 * Input Parameters:
 *   state   - The pointer to the GDB state structure.
 ****************************************************************************/

static void gdb_update_regcache(FAR struct gdb_state_s *state)
{
  FAR uint8_t *reg;

  if (state->pid == _SCHED_GETTID())
    {
      if (up_interrupt_context() && running_regs())
        {
          reg = (FAR uint8_t *)running_regs();
        }
      else
        {
          up_saveusercontext(state->running_regs);
          reg = state->running_regs;
        }
    }
  else
    {
      /* Other threads are resolved with a TCB reference per command. */

      reg = NULL;
    }

  state->xcpregs = reg;
}

/****************************************************************************
 * Name: gdb_get_regcache
 *
 * Description:
 *   Get a register cache and hold a TCB reference for other threads.
 *
 * Input Parameters:
 *   state - The pointer to the GDB state structure.
 *   tcb   - Returns the referenced TCB, or NULL for the current thread.
 *
 * Returned Value:
 *   The register cache of the selected thread.
 ****************************************************************************/

static FAR char *gdb_get_regcache(FAR struct gdb_state_s *state,
                                  FAR struct tcb_s **tcb)
{
  FAR struct tcb_s *t;

  *tcb = NULL;

  if (state->pid == _SCHED_GETTID())
    {
      return state->xcpregs;
    }

  t = nxsched_get_tcb(state->pid);
  if (t == NULL)
    {
      /* The task is gone; report zeroed registers. */

      memset(state->running_regs, 0, XCPTCONTEXT_SIZE);
      return (FAR char *)state->running_regs;
    }

  *tcb = t;
  return (FAR char *)t->xcp.regs;
}

/****************************************************************************
 * Name: gdb_put_regcache
 *
 * Description:
 *   Release the TCB reference held by gdb_get_regcache.
 *
 * Input Parameters:
 *   tcb - The referenced TCB, or NULL for the current thread.
 ****************************************************************************/

static void gdb_put_regcache(FAR struct tcb_s *tcb)
{
  if (tcb != NULL)
    {
      nxsched_put_tcb(tcb);
    }
}

static FAR const struct reginfo_s *gdb_find_reginfo(int regnum)
{
  size_t i;

  for (i = 0; i < g_tcbinfo.regs_num; i++)
    {
      if (g_tcbinfo.u.reginfo[i].regnum == regnum &&
          g_tcbinfo.u.reginfo[i].goffset != REGINFO_OFFSET_INVALID)
        {
          return &g_tcbinfo.u.reginfo[i];
        }
    }

  return NULL;
}

/****************************************************************************
 * Name: gdb_read_registers
 *
 * Description:
 *   Read Registers Command Format: g.
 *
 * Input Parameters:
 *   state   - The pointer to the GDB state structure.
 *
 * Returned Value:
 *   Zero on success.
 *   Negative value on error.
 *
 * Note: Command Format: g.
 *       Response Format: xxxxxxxxyyyyyyyyy...
 ****************************************************************************/

static int gdb_read_registers(FAR struct gdb_state_s *state)
{
  FAR struct tcb_s *tcb;
  FAR const char *xcpregs = gdb_get_regcache(state, &tcb);
  ssize_t offset = 0; /* Offset in g/G packet */
  size_t i;
  int ret;

  memset(state->pkt_buf, '0', state->pkt_size);

  for (i = 0; i < g_tcbinfo.regs_num; i++)
    {
      FAR const struct reginfo_s *reg = &g_tcbinfo.u.reginfo[i];
      uintptr_t value = 0;

      if (reg->goffset == REGINFO_OFFSET_INVALID)
        {
          continue;
        }
      else if (reg->goffset != REGINFO_OFFSET_AUTO)
        {
          offset = reg->goffset;
        }

      if (reg->toffset != REGINFO_OFFSET_INVALID)
        {
          memcpy(&value, xcpregs + reg->toffset, reg->size);
          ret = gdb_bin2hex(&state->pkt_buf[offset * 2],
                            state->pkt_size - offset * 2,
                            &value, reg->size);
          if (ret < 0)
            {
              gdb_put_regcache(tcb);
              return ret;
            }
        }

      offset += reg->size;
    }

  state->pkt_len = offset * 2;
  gdb_send_packet(state);
  gdb_put_regcache(tcb);
  return 0;
}

/****************************************************************************
 * Name: gdb_write_registers
 *
 * Description:
 *   Write Registers Command Format: G XX...
 *
 * Input Parameters:
 *   state   - The pointer to the GDB state structure.
 *
 * Returned Value:
 *   Zero on success.
 *   Negative value on error.
 *
 *   Note: This function is not really change the register values.
 *         Command Format: Gxxxxxxxxyyyyyyyyy
 *         Response Format: OK
 ****************************************************************************/

static int gdb_write_registers(FAR struct gdb_state_s *state)
{
  FAR struct tcb_s *tcb;
  FAR char *xcpregs = gdb_get_regcache(state, &tcb);
  ssize_t offset = 0; /* Offset in g/G packet */
  size_t i;
  int ret;

  for (i = 0; i < g_tcbinfo.regs_num; i++)
    {
      FAR const struct reginfo_s *reg = &g_tcbinfo.u.reginfo[i];
      uintptr_t value = 0;

      offset = reg->goffset > 0 ? reg->goffset : offset;
      ret = gdb_hex2bin(&value, sizeof(value),
                        state->pkt_buf + offset, state->pkt_len - offset);
      if (ret < 0)
        {
          /* xxxx means to register value not available. */

          continue;
        }

      memcpy(xcpregs + reg->toffset, &value, reg->size);
      offset += reg->size;
    }

  gdb_send_ok_packet(state);
  gdb_put_regcache(tcb);
  return 0;
}

/****************************************************************************
 * Name: gdb_read_register
 *
 * Description:
 *   Read a Register Command Format: p n.
 *
 * Input Parameters:
 *   state   - The pointer to the GDB state structure.
 *
 * Returned Value:
 *   Zero on success.
 *   Negative value on error.
 *
 * Note: Command Format: Pn.
 *       Response Format: OK
 ****************************************************************************/

static int gdb_read_register(FAR struct gdb_state_s *state)
{
  FAR struct tcb_s *tcb;
  FAR const char *xcpregs = gdb_get_regcache(state, &tcb);
  FAR const struct reginfo_s *reg;
  uintptr_t value = 0;
  uintptr_t regnum;
  int ret;

  state->pkt_next++;
  ret = gdb_expect_integer(state, &regnum);
  if (ret < 0)
    {
      gdb_put_regcache(tcb);
      return ret;
    }

  reg = gdb_find_reginfo(regnum);
  if (reg == NULL)
    {
      gdb_put_regcache(tcb);
      return -EINVAL;
    }

  /* If toffset equal to REGINFO_OFFSET_INVALID, return register value zero.
   * See g_reginfo[] of xtensa arch for an example of this situation.
   */

  if (reg->toffset != REGINFO_OFFSET_INVALID)
    {
      memcpy(&value, xcpregs + reg->toffset, reg->size);
    }

  ret = gdb_bin2hex(state->pkt_buf, state->pkt_size,
                    &value, reg->size);
  if (ret < 0)
    {
      gdb_put_regcache(tcb);
      return ret;
    }

  state->pkt_len = ret;
  gdb_send_packet(state);
  gdb_put_regcache(tcb);
  return 0;
}

/****************************************************************************
 * Name: gdb_write_register
 *
 * Description:
 *   Write a Register Command Format: P n.
 *   Note that this won't work for all architectures because the GDB remote
 *   register number is not always the same as the NuttX register number.
 *
 * Input Parameters:
 *   state   - The pointer to the GDB state structure.
 *
 * Returned Value:
 *   Zero on success.
 *   Negative value on error.
 *
 * Note: Command Format: Pn.
 *       Response Format: OK or negative value for error number.
 ****************************************************************************/

static int gdb_write_register(FAR struct gdb_state_s *state)
{
  FAR struct tcb_s *tcb;
  FAR char *xcpregs = gdb_get_regcache(state, &tcb);
  FAR const struct reginfo_s *reg;
  uintptr_t value = 0;
  uintptr_t regnum;
  int ret;

  state->pkt_next++;

  ret = gdb_expect_integer(state, &regnum);
  if (ret < 0)
    {
      gdb_put_regcache(tcb);
      return ret;
    }

  reg = gdb_find_reginfo(regnum);
  if (reg == NULL)
    {
      gdb_put_regcache(tcb);
      return -EINVAL;
    }

  ret = gdb_expect_separator(state, '=');
  if (ret < 0)
    {
      gdb_put_regcache(tcb);
      return ret;
    }

  ret = gdb_hex2bin(&value, sizeof(uintptr_t),
                    state->pkt_next, gdb_remaining_len(state));
  if (ret < 0)
    {
      gdb_put_regcache(tcb);
      return ret;
    }

  memcpy(xcpregs + reg->toffset, &value, reg->size);

  gdb_send_ok_packet(state);
  gdb_put_regcache(tcb);
  return 0;
}

/****************************************************************************
 * Name: gdb_read_memory
 *
 * Description:
 *   Read Memory Command Format: m addr,length
 *
 * Input Parameters:
 *   state   - The pointer to the GDB state structure.
 *
 * Returned Value:
 *   The number of bytes read if successful.
 *   Negative value on error.
 *
 * Note: Command Format: mAAAAAAAAA,LLLLLLLL
 *       Response Format: XXXXXXXXYYYYYYYYY...
 ****************************************************************************/

static int gdb_read_memory(FAR struct gdb_state_s *state)
{
  uintptr_t addr;
  size_t length;
  int ret;

  state->pkt_next++;
  ret = gdb_expect_addr_length(state, &addr, &length);
  if (ret < 0)
    {
      return ret;
    }

  ret = gdb_get_memory(state, state->pkt_buf, state->pkt_size,
                       addr, length, gdb_bin2hex);
  if (ret < 0)
    {
      return ret;
    }

  state->pkt_len = ret;
  gdb_send_packet(state);

  return ret;
}

/****************************************************************************
 * Name: gdb_read_bin_memory
 *
 * Description:
 *   Read Memory (Binary) Command Format: M addr,length
 *
 * Input Parameters:
 *   state   - The pointer to the GDB state structure.
 *
 * Returned Value:
 *   The number of bytes read if successful.
 *   Negative value on error.
 *
 * Note : Command Format: MAAAAAAAAA,LLLLLLLL
 *        Response Format: bXXXXXXXXYYYYYYYYY...
 ****************************************************************************/

static int gdb_read_bin_memory(FAR struct gdb_state_s *state)
{
  uintptr_t addr;
  size_t length;
  int ret;

  state->pkt_next++;
  ret = gdb_expect_addr_length(state, &addr, &length);
  if (ret < 0)
    {
      return ret;
    }

  state->pkt_buf[0] = 'b';
  ret = gdb_get_memory(state, state->pkt_buf + 1, state->pkt_size - 1,
                       addr, length, NULL);
  if (ret < 0)
    {
      return ret;
    }

  state->pkt_len = ret + 1;
  gdb_send_packet(state);
  return ret + 1;
}

/****************************************************************************
 * Name: gdb_write_memory
 *
 * Description:
 *   Write Memory Command Format: M addr,length:XX..
 *
 * Input Parameters:
 *   state   - The pointer to the GDB state structure.
 *
 * Returned Value:
 *   The number of bytes written if successful.
 *   Negative value on error.
 *
 * Note : Command Format: MAAAAAAAAA,LLLLLLLL:XXXXXXXXX...
 *        Response Format: OK
 ****************************************************************************/

static int gdb_write_memory(FAR struct gdb_state_s *state)
{
  uintptr_t addr;
  size_t length;
  int ret;

  state->pkt_next++;
  ret = gdb_expect_addr_length(state, &addr, &length);
  if (ret < 0)
    {
      return ret;
    }

  ret = gdb_put_memory(state, state->pkt_next, gdb_remaining_len(state),
                       addr, length, gdb_hex2bin);
  if (ret < 0)
    {
      return ret;
    }

  gdb_send_ok_packet(state);
  return ret;
}

/****************************************************************************
 * Name: gdb_write_bin_memory
 *
 * Description:
 *   Write Memory (Binary) Command Format: X addr,length:XX..
 *
 * Input Parameters:
 *   state   - The pointer to the GDB state structure.
 *
 * Returned Value:
 *   The number of bytes written if successful.
 *   Negative value on error.
 *
 * Note : Command Format: XAAAAAAAAA,LLLLLLLL:XXXXXXXXX...
 *        Response Format: OK
 ****************************************************************************/

static int gdb_write_bin_memory(FAR struct gdb_state_s *state)
{
  uintptr_t addr;
  size_t length;
  int ret;

  state->pkt_next++;
  ret = gdb_expect_addr_length(state, &addr, &length);
  if (ret < 0)
    {
      return ret;
    }

  ret = gdb_expect_separator(state, ':');
  if (ret < 0)
    {
      return ret;
    }

  ret = gdb_put_memory(state, state->pkt_next, gdb_remaining_len(state),
                       addr, length, NULL);
  if (ret < 0)
    {
      return ret;
    }

  gdb_send_ok_packet(state);
  return ret;
}

/****************************************************************************
 * Name: gdb_get_thread
 *
 * Description:
 *   Get the all thread id.
 *
 * Input Parameters:
 *   state   - The pointer to the GDB state structure.
 *
 ****************************************************************************/

static void gdb_get_thread(FAR struct tcb_s *tcb, FAR void *arg)
{
  int pid = tcb->pid == 0 ? PID0_REPLACE : tcb->pid;
  FAR struct gdb_state_s *state = arg;

  state->pkt_len += sprintf(&state->pkt_buf[state->pkt_len], "%x,", pid);
}

/****************************************************************************
 * Name: gdb_query
 *
 * Description:
 *  The query packet is used by GDB to request information from the stub.
 *
 * Input Parameters:
 *   state   - The pointer to the GDB state structure.
 *
 * Returned Value:
 *   0  if successful.
 *   Negative value on error.
 *
 * Note : Command Format: qSTRING
 *        STRING:is the query string.
 ****************************************************************************/

static int gdb_query(FAR struct gdb_state_s *state)
{
  static const char thread_extra_info[] = "ThreadExtraInfo";
  static const char fthread_info[] = "fThreadInfo";
  static const char sthread_info[] = "sThreadInfo";
  static const char supported_info[] = "Supported";
  static const char r_cmd[] = "Rcmd";

  if (memcmp(&state->pkt_buf[1], fthread_info,
              sizeof(fthread_info) - 1) == 0)
    {
      state->pkt_buf[0] = 'm';
      state->pkt_len = 1;
      nxsched_foreach(gdb_get_thread, state);
      state->pkt_len--;
      state->pkt_buf[state->pkt_len] = 0;
      gdb_send_packet(state);
    }
  else if (memcmp(&state->pkt_buf[1], sthread_info,
                   sizeof(sthread_info) - 1) == 0)
    {
      state->pkt_buf[0] = 'l';
      state->pkt_len = 1;
      gdb_send_packet(state);
    }
  else if (memcmp(&state->pkt_buf[1], supported_info,
                  sizeof(supported_info) - 1) == 0)
    {
#ifdef CONFIG_ARCH_HAVE_DEBUG
      state->pkt_len = sprintf(state->pkt_buf,
                               "binary-upload+;hwbreak+;PacketSize=%zx",
                               state->pkt_size);
#else
      state->pkt_len = sprintf(state->pkt_buf,
                               "binary-upload+;PacketSize=%zx",
                               state->pkt_size);
#endif
      gdb_send_packet(state);
    }
  else if (memcmp(&state->pkt_buf[1], thread_extra_info,
                   sizeof(thread_extra_info) - 1) == 0)
    {
      FAR struct tcb_s *tcb;
      char thread_state[32];
      char thread_info[128];
      uintptr_t pid;
      int ret;

      state->pkt_next += sizeof(thread_extra_info) + 1;
      ret = gdb_expect_integer(state, &pid);
      if (ret < 0)
        {
          return ret;
        }

      if (pid == PID0_REPLACE)
        {
          pid = 0;
        }

      tcb = nxsched_get_tcb(pid);
      if (tcb == NULL)
        {
          return -EINVAL;
        }

      nxsched_get_stateinfo(tcb, thread_state, sizeof(thread_state));
      snprintf(thread_info, sizeof(thread_info),
               "Name: %s, State: %s, Priority: %d, Stack: %zu",
                get_task_name(tcb), thread_state, tcb->sched_priority,
                tcb->adj_stack_size);

      ret = gdb_bin2hex(state->pkt_buf, state->pkt_size,
                        thread_info, strlen(thread_info));

      state->pkt_len = ret;
      gdb_send_packet(state);
      nxsched_put_tcb(tcb);
    }
  else if (state->monitor != NULL &&
           memcmp(&state->pkt_buf[1], r_cmd, sizeof(r_cmd) - 1) == 0)
    {
      ssize_t len = state->pkt_len - sizeof(r_cmd) - 1; /* skip the 'Rcmd,' */
      char cmd[128];
      int ret;

      len = gdb_hex2bin(cmd, len / 2,
                        &state->pkt_buf[sizeof(r_cmd) + 1], len);
      if (len < 0)
        {
          return len;
        }

      cmd[len] = '\0';
      ret = state->monitor(state, cmd);
      if (ret < 0)
        {
          return ret;
        }
      else
        {
          gdb_send_ok_packet(state);
        }
    }
  else
    {
      return -EPROTONOSUPPORT;
    }

  return 0;
}

/****************************************************************************
 * Name: gdb_is_thread_active
 *
 * Description:
 *  The is thread active packet is used by GDB to request information from
 *
 * Input Parameters:
 *   state   - The pointer to the GDB state structure.
 *
 * Returned Value:
 *   0  if successful.
 *   Negative value on error.
 *
 * Note : Command Format: T<id>
 *        id:is the thread id.
 *        Response Format: OK
 ****************************************************************************/

static int gdb_is_thread_active(FAR struct gdb_state_s *state)
{
  FAR struct tcb_s *tcb;
  uintptr_t pid;
  int ret;

  state->pkt_next++;
  ret = gdb_expect_integer(state, &pid);
  if (ret < 0)
    {
      return ret;
    }

  if (pid == PID0_REPLACE)
    {
      pid = 0;
    }

  tcb = nxsched_get_tcb(pid);
  if (tcb == NULL)
    {
      return -EINVAL;
    }

  state->pid = pid;
  gdb_send_ok_packet(state);
  nxsched_put_tcb(tcb);
  return ret;
}

/****************************************************************************
 * Name: gdb_thread_context
 *
 * Description:
 *  The thread context packet is used by GDB to request information from
 *  the stub.
 *  Set thread for subsequent operations (m, M, g, G, etc)
 *  Thread ID of -1 means all all thread, 0 means any thread.
 *
 * Input Parameters:
 *   state   - The pointer to the GDB state structure.
 *
 * Returned Value:
 *   0  if successful.
 *   Negative value on error.
 *
 * Note : Command Format: Hg<id>
 *                       Hc<id>
 *        Response Format: OK
 ****************************************************************************/

static int gdb_thread_context(FAR struct gdb_state_s *state)
{
  FAR struct tcb_s *tcb;
  uintptr_t pid;
  int ret;
  char c = state->pkt_buf[1];

  if (c != 'g' && c != 'c')
    {
      return -EINVAL;
    }

  state->pkt_next += 2;   /* Skip Hg/Hc */

  ret = gdb_expect_integer(state, &pid);
  if (ret < 0)
    {
      return ret;
    }

  if (pid == 0 || pid == -1)
    {
      /* ‘-1’ to indicate all threads, or ‘0’ to pick any thread. */

      pid = state->pid;   /* Keep unchanged */
    }
  else if (pid == PID0_REPLACE)
    {
      pid = 0;
    }

  tcb = nxsched_get_tcb(pid);
  if (tcb == NULL)
    {
      return -EINVAL;
    }

  state->pid = pid;

  gdb_update_regcache(state);

  gdb_send_ok_packet(state);
  nxsched_put_tcb(tcb);
  return 0;
}

/****************************************************************************
 * Name: gdb_send_stop
 *
 * Description:
 *  The stop packet is used by GDB to request information from the stub.
 *
 * Input Parameters:
 *   state   - The pointer to the GDB state structure.
 *
 * Returned Value:
 *   0  if successful.
 *   Negative value on error.
 *
 * Note : Response Format: T AA n1:r1;n2:r2;...
 *        The program received signal number AA
 *        n is thread id in current.
 *        r is stop reason.
 *
 ****************************************************************************/

static int gdb_send_stop(FAR struct gdb_state_s *state, int stopreason,
                         FAR void *stopaddr)
{
  int ret;
  int pid;

  state->pid = pid = _SCHED_GETTID();
  if (pid == 0)
    {
      pid = PID0_REPLACE;
    }

retry:
  switch (stopreason)
    {
      case GDB_STOPREASON_WATCHPOINT_RO:
        ret = sprintf(state->pkt_buf, "T05thread:%x;rwatch:%" PRIxPTR ";",
                      pid, (uintptr_t)stopaddr);
        break;
      case GDB_STOPREASON_WATCHPOINT_WO:
        ret = sprintf(state->pkt_buf, "T05thread:%x;awatch:%" PRIxPTR ";",
                      pid, (uintptr_t)stopaddr);
        break;
      case GDB_STOPREASON_WATCHPOINT_RW:
        ret = sprintf(state->pkt_buf, "T05thread:%x;watch:%" PRIxPTR ";",
                      pid, (uintptr_t)stopaddr);
        break;
      case GDB_STOPREASON_BREAKPOINT:
        ret = sprintf(state->pkt_buf, "T05thread:%x;hwbreak:;",
                      pid);
        break;
      case GDB_STOPREASON_STEPPOINT:
        if (state->last_stopreason == GDB_STOPREASON_WATCHPOINT_RW ||
            state->last_stopreason == GDB_STOPREASON_WATCHPOINT_WO)
          {
            stopreason = state->last_stopreason;
            stopaddr = state->last_stopaddr;
            goto retry;
          }

      case GDB_STOPREASON_CTRLC:
      default:
        ret = sprintf(state->pkt_buf, "T05thread:%x;", pid);
    }

  if (ret < 0)
    {
      return ret;
    }

  state->pkt_len = ret;
  return gdb_send_packet(state);
}

#ifdef CONFIG_ARCH_HAVE_DEBUG

#ifdef CONFIG_SMP

/****************************************************************************
 * Name: gdb_smp_debugpoint_add
 *
 * Description:
 *  Add debug point to all cpu.
 *
 ****************************************************************************/

static int gdb_smp_debugpoint_add(FAR void *arg)
{
  FAR struct gdb_debugpoint_s *point = arg;

  return up_debugpoint_add(point->type, point->addr, point->size,
                           point->callback, point->arg);
}

/****************************************************************************
 * Name: gdb_smp_debugpoint_remove
 *
 * Description:
 *  Remove debug point to all cpu.
 *
 ****************************************************************************/

static int gdb_smp_debugpoint_remove(FAR void *arg)
{
  FAR struct gdb_debugpoint_s *point = arg;

  return up_debugpoint_remove(point->type, point->addr, point->size);
}
#endif

/****************************************************************************
 * Name: gdb_debugpoint_callback
 *
 * Description:
 *  The debugpoint callback is used by GDB to request.
 *
 ****************************************************************************/

static void gdb_debugpoint_callback(int type, FAR void *addr,
                                    size_t size, FAR void *arg)
{
  int stopreason;

  switch (type)
    {
      case DEBUGPOINT_BREAKPOINT:
        stopreason = GDB_STOPREASON_BREAKPOINT;
        break;
      case DEBUGPOINT_WATCHPOINT_RO:
        stopreason = GDB_STOPREASON_WATCHPOINT_RO;
        break;
      case DEBUGPOINT_WATCHPOINT_WO:
        stopreason = GDB_STOPREASON_WATCHPOINT_WO;
        break;
      case DEBUGPOINT_WATCHPOINT_RW:
        stopreason = GDB_STOPREASON_WATCHPOINT_RW;
        break;
      case DEBUGPOINT_STEPPOINT:
        stopreason = GDB_STOPREASON_STEPPOINT;
        gdb_debugpoint_remove(GDB_STOPREASON_STEPPOINT, NULL, 0);
        break;
      default:
        return;
    }

  gdb_process(arg, stopreason, addr);
}

/****************************************************************************
 * Name: gdb_debugpoint
 *
 * Description:
 *   The debugpoint packet is used by GDB to request information from
 *
 * Input Parameters:
 *   state  - The pointer to the GDB state structure.
 *   enable - Enable or disable debugpoint.
 *
 * Returned Value:
 *   0  if successful.
 *   Negative value on error.
 *
 * Note : Command Format: Z/z type,addr,length
 *        Response Format: OK
 *   Z is set breakpoint.
 *   z is clear breakpoint.
 *   type: 0 is software breakpoint.
 *         1 is hardware breakpoint.
 *         2 is write watchpoint.
 *         3 is read watchpoint.
 *         4 is read/write watchpoint.
 *   length: is the length of watchpoint.
 *           if is breakpoint, length is instruction type.
 *
 ****************************************************************************/

static int gdb_debugpoint(FAR struct gdb_state_s *state, bool enable)
{
  uintptr_t type;
  uintptr_t addr;
  uintptr_t size;
  int ret;

  state->pkt_next += 1;
  ret = gdb_expect_integer(state, &type);
  if (ret < 0)
    {
      return ret;
    }

  ret = gdb_expect_separator(state, ',');
  if (ret < 0)
    {
      return ret;
    }

  ret = gdb_expect_integer(state, &addr);
  if (ret < 0)
    {
      return ret;
    }

  ret = gdb_expect_separator(state, ',');
  if (ret < 0)
    {
      return ret;
    }

  ret = gdb_expect_integer(state, &size);
  if (ret < 0)
    {
      return ret;
    }

  switch (type)
    {
      case 0: /* just use hardware break */
      case 1:
        type = DEBUGPOINT_BREAKPOINT;
        break;
      case 2:
        type = DEBUGPOINT_WATCHPOINT_WO;
        break;
      case 3:
        type = DEBUGPOINT_WATCHPOINT_RO;
        break;
      case 4:
        type = DEBUGPOINT_WATCHPOINT_RW;
        break;
      default:
        return -EPROTONOSUPPORT;
    }

  if (enable)
    {
      ret = gdb_debugpoint_add(type, (FAR void *)addr, size,
                               gdb_debugpoint_callback, state);
    }
  else
    {
      ret = gdb_debugpoint_remove(type, (FAR void *)addr, size);
    }

  if (ret < 0)
    {
      return ret;
    }

  return gdb_send_ok_packet(state);
}

/****************************************************************************
 * Name: gdb_step
 *
 * Description:
 *   The handle step packet is used by GDB to request information from
 *
 * Input Parameters:
 *   state  - The pointer to the GDB state structure.
 *
 * Returned Value:
 *   0  if successful.
 *   Negative value on error.
 *
 * Note : Command Format: s
 *        Response Format: OK
 *
 ****************************************************************************/

static int gdb_step(FAR struct gdb_state_s *state)
{
  int ret = gdb_debugpoint_add(GDB_STOPREASON_STEPPOINT, NULL, 0,
                               gdb_debugpoint_callback, state);

  if (ret < 0)
    {
      return ret;
    }

  return gdb_send_ok_packet(state);
}

/****************************************************************************
 * Name: gdb_continue
 *
 * Description:
 *   The handle continue packet is used by GDB to request information from
 *
 * Input Parameters:
 *   state  - The pointer to the GDB state structure.
 *
 * Returned Value:
 *   0  if successful.
 *   Negative value on error.
 *
 * Note : Command Format: c
 *        Response Format: OK
 *
 ****************************************************************************/

static int gdb_continue(FAR struct gdb_state_s *state)
{
  return gdb_send_ok_packet(state);
}

#endif

/****************************************************************************
 * Public Data
 ****************************************************************************/

extern const struct tcbinfo_s g_tcbinfo;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static int gdb_panic_callback(FAR struct notifier_block *nb,
                              unsigned long action, FAR void *data)
{
  FAR struct gdb_state_s *state =
    container_of(nb, struct gdb_state_s, nb);
  clock_t base;
  char c;
  ssize_t ret;

  UNUSED(data);

  if (action != PANIC_KERNEL_FINAL)
    {
      return 0;
    }

  _alert("Entering panic gdbstub mode, waiting for GDB connection...\n");
  _alert("Use: gdb-multiarch nuttx -ex \"target remote <device>\"\n");
  syslog_flush();

  if (state->panic_timeout > 0)
    {
      base = clock_systime_ticks();
      while (clock_systime_ticks() - base < SEC2TICK(state->panic_timeout))
        {
          ret = state->recv(state->priv, &c, 1);
          if (ret > 0)
            {
              break;
            }
        }

      if (ret <= 0)
        {
          _alert("Timeout after %d seconds, continuing panic flow\n",
                 state->panic_timeout);
          return 0;
        }
    }
  else
    {
      for (; ; )
        {
          ret = state->recv(state->priv, &c, 1);
          if (ret > 0)
            {
              break;
            }
        }
    }

  gdb_process(state, GDB_STOPREASON_NONE, NULL);
  return 0;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

#ifdef CONFIG_ARCH_HAVE_DEBUG

/****************************************************************************
 * Name: gdbstub_debugpoint_add
 ****************************************************************************/

int gdb_debugpoint_add(int type, FAR void *addr, size_t size,
                       debug_callback_t callback, FAR void *arg)
{
#ifdef CONFIG_SMP
  struct gdb_debugpoint_s point;

  point.type = type;
  point.addr = addr;
  point.size = size;
  point.callback = callback;
  point.arg = arg;

  nxsched_cpu_call_init(&g_call_data, gdb_smp_debugpoint_add, &point);
  return nxsched_cpu_call_async((1 << CPU_SETSIZE) - 1, &g_call_data);
#else
  return up_debugpoint_add(type, addr, size, callback, arg);
#endif
}

/****************************************************************************
 * Name: gdb_debugpoint_remove
 ****************************************************************************/

int gdb_debugpoint_remove(int type, FAR void *addr, size_t size)
{
#ifdef CONFIG_SMP
  struct gdb_debugpoint_s point;

  point.type = type;
  point.addr = addr;
  point.size = size;

  nxsched_cpu_call_init(&g_call_data, gdb_smp_debugpoint_remove, &point);
  return nxsched_cpu_call_async((1 << CPU_SETSIZE) - 1, &g_call_data);
#else
  return up_debugpoint_remove(type, addr, size);
#endif
}

#endif

/****************************************************************************
 * Name: gdb_state_init
 *
 * Description:
 *   Initialize the GDB state structure.
 *
 * Input Parameters:
 *   init - The pointer to the initialization configuration structure.
 *
 * Returned Value:
 *   The pointer to the GDB state structure on success.
 *   NULL on failure.
 *
 ****************************************************************************/

FAR struct gdb_state_s *gdb_state_init(
    FAR const struct gdb_state_init_s *init)
{
  size_t pkt_size = init->pkt_size ? init->pkt_size : BUFSIZE;
  size_t extra = pkt_size + (init->packet ? 3 * pkt_size + 4 : 0);
  size_t total = sizeof(struct gdb_state_s) + extra;
  FAR struct gdb_state_s *state = lib_memalign(XCPTCONTEXT_ALIGN, total);

  if (state == NULL)
    {
      return NULL;
    }

  memset(state, 0, total);
  state->send = init->send;
  state->recv = init->recv;
  state->nonblock = init->nonblock;
  state->priv = init->priv;
  state->monitor = init->monitor;
  state->pkt_size = pkt_size;
  state->pkt_buf = (FAR char *)state + sizeof(*state);

  if (init->packet)
    {
      /* The TX buffer holds the escaped payload and the framing; the RX
       * buffer holds read-ahead bytes.
       */

      state->tx_buf = state->pkt_buf + pkt_size;
      state->tx_size = 2 * pkt_size + 4;
      state->rx_buf = state->tx_buf + state->tx_size;
      state->rx_size = pkt_size;
    }

  if (init->panic_timeout != 0)
    {
      state->panic_timeout = init->panic_timeout;
      state->nb.notifier_call = gdb_panic_callback;
      panic_notifier_chain_register(&state->nb);
    }

#ifdef CONFIG_LIBC_GDBSTUB_DEBUG
  lib_syslograwstream_open(&state->stream);
#endif

  if (init->wait)
    {
      gdb_process(state, GDB_STOPREASON_NONE, NULL);
    }

  return state;
}

/****************************************************************************
 * Name: gdb_state_uninit
 *
 * Description:
 *   Uninitialize the GDB state structure.
 *
 * Input Parameters:
 *   state   - The pointer to the GDB state structure.
 *
 ****************************************************************************/

void gdb_state_uninit(FAR struct gdb_state_s *state)
{
  if (state != NULL)
    {
      if (state->panic_timeout != 0)
        {
          panic_notifier_chain_unregister(&state->nb);
        }

      lib_free(state);
    }
}

/****************************************************************************
 * Name: gdb_console_message
 *
 * Description:
 *   Send a message to the GDB console (via O XX... packet).
 *
 * Input Parameters:
 *   state   - The pointer to the GDB state structure.
 *
 * Returned Value:
 *    Zero on success.
 *    Negative value on error.
 *
 ****************************************************************************/

int gdb_console_message(FAR struct gdb_state_s *state, FAR const char *msg)
{
  ssize_t ret;

  if (state == NULL || msg == NULL)
    {
      return -EINVAL;
    }

  state->pkt_buf[0] = 'O';
  ret = gdb_bin2hex(&state->pkt_buf[1], state->pkt_size - 1,
                    msg, strlen(msg));
  if (ret < 0)
    {
      return ret;
    }

  state->pkt_len = 1 + ret;
  return gdb_send_packet(state);
}

/****************************************************************************
 * Name: gdb_process
 *
 * Description:
 *   Main debug loop. Handles commands.
 *
 * Input Parameters:
 *   state   - The pointer to the GDB state structure.
 *
 * Returned Value:
 *   Zero if successful.
 *   Negative value on error.
 *
 ****************************************************************************/

int gdb_process(FAR struct gdb_state_s *state, int stopreason,
                FAR void *stopaddr)
{
  int ret;

  if (stopreason != GDB_STOPREASON_NONE)
    {
      state->pid = _SCHED_GETTID();
      gdb_update_regcache(state);
      gdb_send_stop(state, stopreason, stopaddr);
    }

  while ((ret = gdb_recv_packet(state)) >= 0)
    {
      /* Handle one letter commands */

      switch (state->pkt_buf[0])
        {
          case '?': /* gdbserial status */
            ret = gdb_send_signal_packet(state, 0x00);
            break;
          case 'g': /* Read registers */
            ret = gdb_read_registers(state);
            break;
          case 'G': /* Write registers */
            ret = gdb_write_registers(state);
            break;
          case 'p': /* Read one register */
            ret = gdb_read_register(state);
            break;
          case 'P': /* Write one register */
            ret = gdb_write_register(state);
            break;
          case 'm': /* Read memory */
            ret = gdb_read_memory(state);
            break;
          case 'M': /* Write memory */
            ret = gdb_write_memory(state);
            break;
          case 'x': /* Read binary memory */
            ret = gdb_read_bin_memory(state);
            break;
          case 'X': /* Write binary memory */
            ret = gdb_write_bin_memory(state);
            break;
          case 'q': /* Query command */
            ret = gdb_query(state);
            break;
          case 'T': /* Query thread */
            ret = gdb_is_thread_active(state);
            break;
          case 'H': /* Thread related */
            ret = gdb_thread_context(state);
            break;
          case 'k': /* Kill request */
            ret = -ECONNRESET;
            break;
          case ASCII_ETX: /* Ctrl C */
            ret = gdb_send_ok_packet(state);
            break;
#ifdef CONFIG_ARCH_HAVE_DEBUG
          case 'Z': /* Insert breakpoint/watchpoint */
            ret = gdb_debugpoint(state, true);
            break;
          case 'z': /* Remove breakpoint/watchpoint */
            ret = gdb_debugpoint(state, false);
            break;
          case 's': /* Single step */
            ret = gdb_step(state);
            if (ret < 0)
              {
                break;
              }

            goto out;
          case 'c': /* Continue */
            ret = gdb_continue(state);
            if (ret < 0)
              {
                break;
              }

            goto out;
#endif
          default:
            ret = -EPROTONOSUPPORT;
        }

      if (ret == -EPROTONOSUPPORT)
        {
          state->pkt_len = 0;
          gdb_send_packet(state);
        }
      else if (ret == -ECONNRESET)
        {
          break;
        }
      else if (ret < 0)
        {
          gdb_send_error_packet(state, 0x00);
        }
    }

#ifdef CONFIG_ARCH_HAVE_DEBUG
out:
#endif
  state->last_stopreason = stopreason;
  state->last_stopaddr = stopaddr;
  return ret;
}
