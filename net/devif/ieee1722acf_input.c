/****************************************************************************
 * net/devif/ieee1722acf_input.c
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

#include <nuttx/config.h>

#include <nuttx/debug.h>
#include <errno.h>

#include <nuttx/net/can.h>
#include <nuttx/net/cangw.h>
#include <nuttx/net/ieee1722.h>
#include <nuttx/net/netdev.h>
#include <netinet/if_ether.h>
#ifdef CONFIG_NET_STATISTICS
#include <nuttx/net/netstats.h>
#endif

#include "netforward/ieee1722acf.h"
#include "netforward/netforward.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/****************************************************************************
 * Private Data
 ****************************************************************************/

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ieee1722acf_parse_can_hdr
 *
 * Description:
 *   Parse the header portion of an ACF CAN message directly from the AVTP
 *   IOB (no CAN IOB required): read the CAN common header and CAN id, and
 *   locate the CAN data payload.  This is the shared "front half" used by
 *   both the input pre-filter (which only needs the CAN id) and
 *   ieee1722acf_fill_can_frame() (which builds the CAN frame), so the ACF
 *   header is read only once per message.
 *
 * Input Parameters:
 *   dev         - The device holding the received AVTP frame in dev->d_iob.
 *   offset      - Offset of the ACF message header within the AVTP payload.
 *   msg_hdr     - The already-copied ACF message header.
 *   can_hdr     - Location to return the CAN common header.
 *   canid       - Location to return the CAN id (CAN_EFF_FLAG set for
 *                 extended frames, matching the gateway hash convention).
 *   data_offset - Location to return the offset of the CAN data payload
 *                 within dev->d_iob.
 *   data_len    - Location to return the CAN data length in bytes.
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int
ieee1722acf_parse_can_hdr(FAR struct net_driver_s *dev, int offset,
                          FAR struct ieee1722acf_msg_hdr_s *msg_hdr,
                          FAR struct ieee1722acf_can_common_hdr_s *can_hdr,
                          FAR canid_t *canid, FAR int *data_offset,
                          FAR size_t *data_len)
{
  uint16_t total_len;
  uint16_t hrd_size;
  uint32_t can_id;
  int id_offset;
  int ret;

  /* Copy CAN common header */

  ret = iob_copyout((FAR uint8_t *)can_hdr, dev->d_iob, sizeof(*can_hdr),
                    offset + sizeof(struct ieee1722acf_msg_hdr_s));
  if (ret != sizeof(*can_hdr))
    {
      nerr("ERROR: Failed to copyout acf can common hdr\n");
      return ret < 0 ? ret : -EINVAL;
    }

  switch (msg_hdr->acf_msg_type)
    {
      case IEEE1722ACF_TYPE_CAN_BRIEF:
        id_offset = offset +
                       offsetof(struct ieee1722acf_canbrief_hdr_s, canid);
        hrd_size = sizeof(struct ieee1722acf_canbrief_hdr_s);
        break;

      case IEEE1722ACF_TYPE_CAN:
        id_offset = offset +
                       offsetof(struct ieee1722acf_can_hdr_s, canid);
        hrd_size = sizeof(struct ieee1722acf_can_hdr_s);
        break;

      default:
        nerr("ERROR: Invalid acf can msg type %d\n", msg_hdr->acf_msg_type);
        return -EINVAL;
    }

  /* Total message length (headers + data + padding) as encoded in the
   * message header, in IEEE1722ACF_MSG_LEN_ALIGN units.
   */

  total_len = (msg_hdr->acf_msg_lenth_l + (msg_hdr->acf_msg_lenth_h << 8))
              * IEEE1722ACF_MSG_LEN_ALIGN;
  if (total_len < hrd_size + can_hdr->padding)
    {
      nerr("ERROR: Malformed acf can msg length %u\n", total_len);
      return -EINVAL;
    }

  /* Copy CAN message id */

  ret = iob_copyout((FAR uint8_t *)&can_id, dev->d_iob,
                    sizeof(can_id), id_offset);
  if (ret != sizeof(can_id))
    {
      nerr("ERROR: Failed to copyout acf can id\n");
      return ret < 0 ? ret : -EINVAL;
    }

  can_id = HTONL(can_id);
  if (can_hdr->eff)
    {
      *canid = (can_id & CAN_EFF_MASK) | CAN_EFF_FLAG;
    }
  else
    {
      *canid = can_id & CAN_SFF_MASK;
    }

  *data_offset = id_offset + sizeof(can_id);
  *data_len    = total_len - can_hdr->padding - hrd_size;
  return OK;
}

/****************************************************************************
 * Name: ieee1722acf_fill_can_frame
 *
 * Description:
 *   Build a CAN frame in the provided CAN IOB from a message previously
 *   parsed by ieee1722acf_parse_can_hdr(), and copy the CAN data payload.
 *
 * Input Parameters:
 *   dev         - The device holding the received AVTP frame in dev->d_iob.
 *   can_iob     - The CAN IOB to populate.
 *   can_hdr     - The CAN common header parsed from the ACF message.
 *   canid       - The CAN id (already in NuttX canonical form).
 *   data_offset - Offset of the CAN data payload within dev->d_iob.
 *   data_len    - CAN data length in bytes.
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int
ieee1722acf_fill_can_frame(FAR struct net_driver_s *dev,
                           FAR struct iob_s *can_iob,
                           FAR struct ieee1722acf_can_common_hdr_s *can_hdr,
                           canid_t canid, int data_offset, size_t data_len)
{
#ifdef CONFIG_NET_CAN_CANFD
  FAR struct canfd_frame *can_frame =
      (FAR struct canfd_frame *)IOB_DATA(can_iob);
#else
  FAR struct can_frame *can_frame =
      (FAR struct can_frame *)IOB_DATA(can_iob);
#endif
  size_t frame_len;
  int ret;

#ifdef CONFIG_NET_CAN_CANFD
  can_frame->flags = 0;

  if (can_hdr->esi)
    {
      can_frame->flags |= CANFD_ESI;
    }

  if (can_hdr->brs)
    {
      can_frame->flags |= CANFD_BRS;
    }

  if (can_hdr->fdf)
    {
      can_frame->flags |= CANFD_FDF;
    }
#endif

  can_frame->can_id = canid;

#ifdef CONFIG_NET_CAN_CANFD
  if (data_len > CANFD_MAX_DLEN ||
      (!can_hdr->fdf && data_len > CAN_MAX_DLEN))
    {
      nerr("ERROR: Invalid CAN data len %zu\n", data_len);
      return -EINVAL;
    }

  can_frame->len = data_len;

  /* The packet length must be a whole CAN or CAN-FD frame, as the CAN
   * stack tells the frame type by it.
   */

  frame_len = can_hdr->fdf ? CANFD_MTU : CAN_MTU;
#else
  if (data_len > CAN_MAX_DLEN)
    {
      nerr("ERROR: Invalid CAN data len %zu\n", data_len);
      return -EINVAL;
    }

  can_frame->can_dlc = data_len;
  frame_len = CAN_MTU;
#endif

  iob_update_pktlen(can_iob, frame_len, true);

  /* Copy CAN message data */

  ret = iob_copyout((FAR uint8_t *)&can_frame->data, dev->d_iob,
                    data_len, data_offset);
  if (ret != data_len)
    {
      nerr("ERROR: Failed to copyout acf can msg data\n");
      return ret < 0 ? ret : -EINVAL;
    }

  return OK;
}

/****************************************************************************
 * Name: ieee1722acf_canforward
 *
 * Description:
 *   This function is called from ieee1722acf_input when it is necessary to
 *   forward a can packet to different device.  In this case, the forwarding
 *   operation must be performed asynchronously when the TX poll is received
 *   from the forwarding device.
 *
 * Input Parameters:
 *   dev       - The device on which the packet was received and which
 *               contains the packet.
 *   can_iob   - The can iob to be forwarded.
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static inline void ieee1722acf_canforward(FAR struct net_driver_s *dev,
                                          FAR struct iob_s *can_iob)
{
  FAR struct iob_s *o_iob = dev->d_iob;

#ifdef CONFIG_NET_STATISTICS
  g_netstats.cangw.acf_can_recv++;
#endif

  dev->d_iob = can_iob;

  /* The frame already passed the pre-filter (can_forward_match) before the
   * CAN IOB was built, so it matches a gateway rule.  Deliver it via the
   * normal input path; can_forward() applies the per-rule route/receive
   * (four-quadrant) decision.
   */

  can_input(dev);

  /* Release old buffer */

  netdev_iob_release(dev);

  /* Set old buffer */

  dev->d_iob = o_iob;
  dev->d_len = o_iob->io_pktlen;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ieee1722acf_input
 *
 * Description:
 *   This function is called from eth_input when avtp acf frame received.
 *   In this case, the packet need to be parsed to get the CAN frame and
 *   forward to target CAN device.
 *
 * Input Parameters:
 *   dev      - The device on which the packet was received and which
 *              contains the packet.
 *   subtype  - 1722 ACF frame subtype.
 *
 * Returned Value:
 *   Zero is returned if the packet was successfully parsed;  A negated
 *   errno value is returned if the packet is not forwardable.
 *
 ****************************************************************************/

int ieee1722acf_input(FAR struct net_driver_s *dev, uint8_t subtype)
{
  struct ieee1722acf_msg_hdr_s msg_hdr;
  FAR struct iob_s *can_iob = NULL;
  size_t payload_len;
  canid_t canid;
  int offset;
  int ret = OK;

  switch (subtype)
    {
      case IEEE1722_SUBTYPE_NTSCF:
        {
          FAR struct ieee1722acf_ntscf_hdr_s *packt_hdr =
            (FAR struct ieee1722acf_ntscf_hdr_s *)IOB_DATA(dev->d_iob);

          payload_len = packt_hdr->ntscf_data_length_l +
                        (packt_hdr->ntscf_data_length_h << 8);

          offset = sizeof(struct ieee1722acf_ntscf_hdr_s);

#ifdef CONFIG_NET_STATISTICS
          g_netstats.cangw.acf_ntscf_recv++;
#endif
        }
        break;

      case IEEE1722_SUBTYPE_TSCF:
        {
          FAR struct ieee1722acf_tscf_hdr_s *packt_hdr =
            (FAR struct ieee1722acf_tscf_hdr_s *)IOB_DATA(dev->d_iob);

          payload_len = HTONS(packt_hdr->stream_data_length);

          offset = sizeof(struct ieee1722acf_tscf_hdr_s);

#ifdef CONFIG_NET_STATISTICS
          g_netstats.cangw.acf_tscf_recv++;
#endif
        }
        break;

      default:
        {
          nwarn("WARNING: Not supported avtp subtype %02x\n", subtype);
          ret = -ENOTSUP;
          goto out;
        }
        break;
    }

  /* AVTP CRR Ethernet II payload length validation:
   *
   * Case 1: payload > (ETH_ZLEN - ETH_HLEN) (46 bytes)
   *   No padding exists, length field must match payload exactly.
   *
   * Case 2: payload <= (ETH_ZLEN - ETH_HLEN) (46 bytes)
   *   Padding may exist. If length field > payload, the frame is
   *   invalid and must be discarded. Otherwise strip padding and
   *   continue parsing.
   */

  if (dev->d_iob->io_pktlen > ETH_ZLEN - ETH_HLEN)
    {
      /* No padding, length must match payload exactly */

      if (dev->d_iob->io_pktlen != offset + payload_len)
        {
          nerr("ERROR: Length mismatch, pktlen %u, expected %zu\n",
               dev->d_iob->io_pktlen, offset + payload_len);
          ret = -EINVAL;
          goto out;
        }
    }
  else
    {
      /* Possible padding zone, length field must not exceed payload */

      if (dev->d_iob->io_pktlen < offset + payload_len)
        {
          nerr("ERROR: Length field %zu > payload %u, discard\n",
               (size_t)(offset + payload_len), dev->d_iob->io_pktlen);
          ret = -EINVAL;
          goto out;
        }

      /* Strip padding: adjust pktlen to the actual AVTP data length */

      dev->d_iob->io_pktlen = offset + payload_len;
    }

#ifdef CONFIG_NET_STATISTICS
  g_netstats.cangw.acf_recv++;
#endif

  while (dev->d_iob->io_pktlen - offset >
         sizeof(struct ieee1722acf_msg_hdr_s))
    {
      struct ieee1722acf_can_common_hdr_s can_hdr;
      int data_offset;
      int next;
      size_t data_len;

      ret = iob_copyout((uint8_t *)&msg_hdr, dev->d_iob,
                        sizeof(struct ieee1722acf_msg_hdr_s), offset);

      if (ret != sizeof(struct ieee1722acf_msg_hdr_s))
        {
          nerr("ERROR: Failed to copyout acf msg hdr\n");
          ret = ret < 0 ? ret : -EINVAL;
          goto out;
        }

      if (msg_hdr.acf_msg_type != IEEE1722ACF_TYPE_CAN &&
          msg_hdr.acf_msg_type != IEEE1722ACF_TYPE_CAN_BRIEF)
        {
          nwarn("WARNING: Not support acf msg type %d\n",
                msg_hdr.acf_msg_type);
          ret = -ENOTSUP;
          goto out;
        }

      /* Parse the ACF/CAN header once.  The pre-filter below only needs the
       * CAN id; the parsed offset/length are reused when building the CAN
       * frame, so the header is never read twice.
       */

      ret = ieee1722acf_parse_can_hdr(dev, offset, &msg_hdr, &can_hdr,
                                      &canid, &data_offset, &data_len);
      if (ret < 0)
        {
          nerr("ERROR: Failed to parse acf can hdr\n");
          goto out;
        }

      /* Offset of the next ACF message in the packet */

      next = data_offset + data_len + can_hdr.padding;

      /* Pre-filter: drop CAN messages that match no gateway rule before a
       * CAN IOB is ever allocated, so unwanted traffic costs nothing.
       */

      if (!can_forward_match(dev, canid))
        {
          offset = next;
#ifdef CONFIG_NET_STATISTICS
          g_netstats.cangw.acf_can_drop++;
#endif
          continue;
        }

      can_iob = can_iob_timedalloc(true, 0, NULL, NULL);
      if (can_iob == NULL)
        {
          nerr("ERROR: Failed to allocate CAN IOB\n");
          ret = -ENOMEM;
          goto out;
        }

      /* Reserve headroom equal to the source device's L2 header length so
       * that IOB_DATA points to the CAN frame start, without having to
       * pretend the source device has no L2 header.
       */

      can_iob->io_offset = NET_LL_HDRLEN(dev);

#ifdef CONFIG_NET_TIMESTAMP
      if ((dev->d_features & NETDEV_RX_STAMP) == 0)
        {
          clock_gettime(CLOCK_REALTIME, &can_iob->io_time);
        }
      else
        {
          can_iob->io_time = dev->d_iob->io_time;
        }
#endif

      ret = ieee1722acf_fill_can_frame(dev, can_iob, &can_hdr, canid,
                                       data_offset, data_len);
      if (ret < 0)
        {
          nerr("ERROR: Failed to build acf can frame\n");
          iob_free_chain(can_iob);
          goto out;
        }

      offset = next;
      ieee1722acf_canforward(dev, can_iob);
    }

out:
  dev->d_len = 0;
  return ret;
}
