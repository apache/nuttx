/****************************************************************************
 * net/utils/net_cmsg.c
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

#include <string.h>
#include <sys/socket.h>

#include "socket/socket.h"
#include "utils/utils.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: cmsg_append
 *
 * Description:
 *   Append specified data into the control message, msg_control and
 *   msg_controllen will be changed to the appropriate value when success
 *
 * Input Parameters:
 *   msg       - Buffer to receive the message.
 *   level     - The level of control message.
 *   type      - The type of control message.
 *   value     - If the value is not NULL, this interface copies the data
 *               to the appropriate location in msg_control, and modify
 *               msg_control and msg_controllen.
 *               If the value is NULL, just modify the corresponding value
 *               of msg.
 *   value_len - The value length of control message.
 *
 * Returned Value:
 *   On success, a pointer to the start address of control message data,
 *               the caller can copy the data in.
 *   On failure, return NULL, because of msg_controllen is not enough
 *
 ****************************************************************************/

FAR void *cmsg_append(FAR struct msghdr *msg, int level, int type,
                      FAR const void *value, int value_len)
{
  FAR struct cmsghdr *cmsg;
  size_t cmsgspace;
  FAR void *cmsgdata;

  if (msg == NULL || value_len < 0)
    {
      return NULL;
    }

  cmsgspace = CMSG_SPACE((size_t)value_len);
  if (cmsgspace < (size_t)value_len ||
      msg->msg_control == NULL || msg->msg_controllen < cmsgspace)
    {
      msg->msg_flags |= MSG_CTRUNC;
      return NULL;
    }

  cmsg = CMSG_FIRSTHDR(msg);
  if (cmsg == NULL)
    {
      msg->msg_flags |= MSG_CTRUNC;
      return NULL;
    }

  memset(cmsg, 0, cmsgspace);
  cmsg->cmsg_level = level;
  cmsg->cmsg_type  = type;
  cmsg->cmsg_len   = CMSG_LEN((size_t)value_len);
  cmsgdata         = CMSG_DATA(cmsg);
  if (value != NULL && value_len > 0)
    {
      memcpy(cmsgdata, value, (size_t)value_len);
    }

  msg->msg_control     = (FAR char *)msg->msg_control + cmsgspace;
  msg->msg_controllen -= cmsgspace;

  return cmsgdata;
}

/****************************************************************************
 * Name: cmsg_store_timestamp
 *
 * Description:
 *   Store the timestamp in the cmsg
 *
 * Input Parameters:
 *   msg    - Pointer to the msghdr containing ancillary data (CMSG).
 *   tstamp - Timestamp information.
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

#ifdef CONFIG_NET_TIMESTAMP
void cmsg_store_timestamp(FAR struct msghdr *msg,
                          FAR const struct timespec *tstamp, sockopt_t opt)
{
  if (_SO_GETOPT(opt, SO_TIMESTAMP))
    {
      struct timeval tv;

      TIMESPEC_TO_TIMEVAL(&tv, tstamp);
      cmsg_append(msg, SOL_SOCKET, SO_TIMESTAMP, &tv,
                  sizeof(struct timeval));
    }
  else if (_SO_GETOPT(opt, SO_TIMESTAMPNS))
    {
      cmsg_append(msg, SOL_SOCKET, SO_TIMESTAMPNS, tstamp,
                  sizeof(struct timespec));
    }
}
#endif /* CONFIG_NET_TIMESTAMP */
