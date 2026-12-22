/****************************************************************************
 * drivers/wireless/bluetooth/bt_null.c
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

/* NULL (do-nothing) Bluetooth driver */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/wireless/bluetooth/bt_driver.h>

#include <string.h>
#include <assert.h>
#include <errno.h>
#include <nuttx/debug.h>

#include <nuttx/mm/iob.h>
#include <nuttx/net/bluetooth.h>
#include <nuttx/wireless/bluetooth/bt_hci.h>
#include <nuttx/wireless/bluetooth/bt_null.h>

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* The return parameters of the commands that the stack reads.  Each one
 * starts with the status byte.
 */

union btnull_rsp_u
{
  uint8_t                                    status;
  struct bt_hci_rp_read_local_features_s     features;
  struct bt_hci_rp_le_read_local_features_s  le_features;
  struct bt_hci_rp_read_local_version_info_s version;
  struct bt_hci_rp_read_local_commands_s     commands;
  struct bt_hci_rp_read_bd_addr_s            bdaddr;
  struct bt_hci_rp_le_read_buffer_size_s     bufsize;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static void btnull_format_cmdcomplete(FAR struct bt_buf_s *buf,
                                      uint16_t opcode,
                                      FAR const void *rsp, size_t rsplen);

static int  btnull_open(FAR struct bt_driver_s *dev);
static int  btnull_send(FAR struct bt_driver_s *dev,
                        enum bt_buf_type_e type,
                        FAR void *data, size_t len);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct bt_driver_s g_bt_null =
{
  0,            /* head_reserve */
  btnull_open,  /* open */
  btnull_send   /* send */
};

static const bt_addr_t g_bt_addr =
{
  {0xfe, 0xed, 0xb0, 0x0b, 0xfa, 0xce}
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static void btnull_format_cmdcomplete(FAR struct bt_buf_s *buf,
                                      uint16_t opcode,
                                      FAR const void *rsp, size_t rsplen)
{
  struct bt_hci_evt_hdr_s evt;
  struct hci_evt_cmd_complete_s cmd;
  FAR uint8_t *data = buf->frame->io_data;
  int ndx;

  /* The length in the event header counts the bytes after the header */

  ndx        = 0;

  evt.evt    = BT_HCI_EVT_CMD_COMPLETE;
  evt.len    = sizeof(struct hci_evt_cmd_complete_s) + rsplen;
  memcpy(&data[ndx], &evt, sizeof(struct bt_hci_evt_hdr_s));
  ndx       += sizeof(struct bt_hci_evt_hdr_s);

  cmd.ncmd   = 1;
  cmd.opcode = opcode;
  memcpy(&data[ndx], &cmd, sizeof(struct hci_evt_cmd_complete_s));
  ndx       += sizeof(struct hci_evt_cmd_complete_s);

  memcpy(&data[ndx], rsp, rsplen);
  ndx       += rsplen;

  buf->frame->io_len = ndx;
  buf->len           = ndx;
}

static int btnull_send(FAR struct bt_driver_s *dev,
                       enum bt_buf_type_e type,
                       FAR void *data, size_t len)
{
  wlinfo("Bit bucket: length %zu\n", len);

  /* Is the Bluetooth stack waiting for an event? */

  if (type == BT_CMD)
    {
      FAR struct bt_hci_cmd_hdr_s *hdr = data;
      FAR struct bt_buf_s *outbuf;
      union btnull_rsp_u rsp;
      uint16_t opcode = hdr->opcode;
      size_t rsplen;

      wlinfo("CMD: %04x\n", opcode);

      outbuf = bt_buf_alloc(BT_EVT, NULL, 0);
      if (outbuf == NULL)
        {
          wlerr("ERROR: Failed to allocate buffer\n");
          return -ENOMEM;
        }

      /* Every command succeeds.  A command that is not in the list gives
       * only the status.  READ_LOCAL_VERSION_INFO and READ_LOCAL_COMMANDS
       * give zeros: no version information and no optional commands.
       */

      memset(&rsp, 0, sizeof(rsp));
      rsplen = sizeof(rsp.status);

      switch (opcode)
        {
          case BT_HCI_OP_READ_LOCAL_FEATURES:
            rsp.features.features[4] = BT_LMP_LE;
            rsplen = sizeof(rsp.features);
            break;

          case BT_HCI_OP_LE_READ_LOCAL_FEATURES:
            rsp.le_features.features[0] = BT_HCI_LE_ENCRYPTION;
            rsplen = sizeof(rsp.le_features);
            break;

          case BT_HCI_OP_READ_LOCAL_VERSION_INFO:
            rsplen = sizeof(rsp.version);
            break;

          case BT_HCI_OP_READ_LOCAL_COMMANDS:
            rsplen = sizeof(rsp.commands);
            break;

          case BT_HCI_OP_READ_BD_ADDR:
            BLUETOOTH_ADDRCOPY(rsp.bdaddr.bdaddr.val, g_bt_addr.val);
            rsplen = sizeof(rsp.bdaddr);
            break;

          case BT_HCI_OP_LE_READ_BUFFER_SIZE:
            rsp.bufsize.le_max_len = BLUETOOTH_MAX_FRAMELEN;
            rsp.bufsize.le_max_num = 1;
            rsplen = sizeof(rsp.bufsize);
            break;

          default:
            break;
        }

      btnull_format_cmdcomplete(outbuf, opcode, &rsp, rsplen);

      wlinfo("Send CMD complete event\n");

      bt_netdev_receive(dev, outbuf->type,
                        outbuf->data, outbuf->len);
      bt_buf_release(outbuf);
    }

  return len;
}

static int btnull_open(FAR struct bt_driver_s *dev)
{
  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: btnull_register
 *
 * Description:
 *   Register the NULL Bluetooth stack with the Bluetooth stack
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   Zero is returned on success; a negated errno value is returned on any
 *   failure.
 *
 ****************************************************************************/

int btnull_register(void)
{
  /* Register the driver with the Bluetooth stack */

  return bt_netdev_register(&g_bt_null);
}
