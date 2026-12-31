/****************************************************************************
 * arch/sim/src/sim/sim_rptun.c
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

#include <string.h>
#include <sys/endian.h>

#include <nuttx/drivers/addrenv.h>
#include <nuttx/nuttx.h>
#include <nuttx/rptun/rptun.h>
#include <nuttx/list.h>
#include <nuttx/wqueue.h>
#include <nuttx/spinlock.h>
#include <nuttx/virtio/virtio.h>
#include <nuttx/virtio/virtio-blk.h>
#include <nuttx/virtio/virtio-can.h>
#include <nuttx/virtio/virtio-ping.h>
#include <nuttx/virtio/virtio-gpio.h>
#include <nuttx/virtio/virtio-i2c.h>
#include <nuttx/virtio/virtio-serial.h>
#include <nuttx/virtio/virtio-spi.h>

#include "sim_internal.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define SIM_RPTUN_SHMEM_SIZE         0x10000
#define SIM_RPTUN_WORK_DELAY         MSEC2TICK(1)

/* Status byte for master/slave to report progress */

#define SIM_RPTUN_STATUS_BOOT        0x01
#define SIM_RPTUN_STATUS_OK          0x02
#define SIM_RPTUN_STATUS_NEED_RESET  0x04

/* Both cores map the same table, so its layout cannot depend on which
 * frontends this core builds.  Reserve a pair of entries for every vdev
 * the table can carry.
 */

#define SIM_RPTUN_VIRTIO_NUM         10

/* The gpio vdev is in the table even where no ioexpander frontend is
 * built, so it needs a pin count to name.
 */

#ifndef CONFIG_IOEXPANDER_NPINS
#  define CONFIG_IOEXPANDER_NPINS    16
#endif

/* RAM disk the remote core backs the blk vdev with, and its size */

#define SIM_RPTUN_BLK_PATH           "/dev/ram8"
#define SIM_RPTUN_BLK_NSECTORS       128

#define SIM_RPTUN_RSC_NUM            (2 * SIM_RPTUN_VIRTIO_NUM)

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* The resources are packed, so a vdev that follows an odd sized group
 * lands unaligned; libmetal then reads its notifyid and config fields
 * as plain integers.  Reserve the alignment on every vdev, and 16 bytes
 * for the vrings, as vring_desc_t requires.
 */

struct aligned_data(8) sim_rptun_rsc_s
{
  struct resource_table        hdr;
  uint32_t                     offset[SIM_RPTUN_RSC_NUM];
  struct fw_rsc_vdev           rng0 aligned_data(8);
  struct fw_rsc_vdev_vring     rng0_vring;
  struct fw_rsc_carveout       rng0_carveout;
  char                         rng0_shm[SIM_RPTUN_SHMEM_SIZE];
  struct fw_rsc_vdev           rng1 aligned_data(8);
  struct fw_rsc_vdev_vring     rng1_vring;
  struct fw_rsc_carveout       rng1_carveout;
  char                         rng1_shm[SIM_RPTUN_SHMEM_SIZE];
  struct fw_rsc_vdev           rpmsg0 aligned_data(8);
  struct fw_rsc_vdev_vring     rpmsg0_vring0;
  struct fw_rsc_vdev_vring     rpmsg0_vring1;
  struct fw_rsc_config         rpmsg0_config;
  struct fw_rsc_carveout       rpmsg0_carveout;
  char                         rpmsg0_shm[SIM_RPTUN_SHMEM_SIZE];
  struct fw_rsc_vdev           serial0 aligned_data(8);
  struct fw_rsc_vdev_vring     serial0_vring0;
  struct fw_rsc_vdev_vring     serial0_vring1;
  struct vhost_serial_config_s serial0_config;
  struct fw_rsc_carveout       serial0_carveout;
  char                         serial0_shm[SIM_RPTUN_SHMEM_SIZE];
  struct fw_rsc_vdev           ping0 aligned_data(8);
  struct fw_rsc_vdev_vring     ping0_vring0;
  struct fw_rsc_vdev_vring     ping0_vring1;
  struct virtio_ping_config_s  ping0_config;
  struct fw_rsc_carveout       ping0_carveout;
  char                         ping0_shm[SIM_RPTUN_SHMEM_SIZE];
  struct fw_rsc_vdev           blk0 aligned_data(8);
  struct fw_rsc_vdev_vring     blk0_vring;
  struct vhost_blk_config_s    blk0_config;
  struct fw_rsc_carveout       blk0_carveout;
  char                         blk0_shm[SIM_RPTUN_SHMEM_SIZE];
  struct fw_rsc_vdev           gpio0 aligned_data(8);
  struct fw_rsc_vdev_vring     gpio0_vring0;
  struct fw_rsc_vdev_vring     gpio0_vring1;
  struct vhost_gpio_config_s   gpio0_config;
  struct fw_rsc_carveout       gpio0_carveout;
  char                         gpio0_shm[SIM_RPTUN_SHMEM_SIZE];
  struct fw_rsc_vdev           i2c0 aligned_data(8);
  struct fw_rsc_vdev_vring     i2c0_vring;
  struct vhost_i2c_config_s    i2c0_config;
  struct fw_rsc_carveout       i2c0_carveout;
  char                         i2c0_shm[SIM_RPTUN_SHMEM_SIZE];
  struct fw_rsc_vdev           spi0 aligned_data(8);
  struct fw_rsc_vdev_vring     spi0_vring;
  struct vhost_spi_config_s    spi0_config;
  struct fw_rsc_carveout       spi0_carveout;
  char                         spi0_shm[SIM_RPTUN_SHMEM_SIZE];
  /* The packed resources ahead end at an odd offset, and the frontend
   * reads the config status as a uint16_t.
   */

  struct fw_rsc_vdev           can0 aligned_data(8);
  struct fw_rsc_vdev_vring     can0_vring0;
  struct fw_rsc_vdev_vring     can0_vring1;
  struct fw_rsc_vdev_vring     can0_vring2;
  struct vhost_can_config_s    can0_config;
  struct fw_rsc_carveout       can0_carveout;
  char                         can0_shm[SIM_RPTUN_SHMEM_SIZE];
};

struct sim_rptun_shmem_s
{
  volatile uint64_t         base;
  volatile uint32_t         seqs;
  volatile uint32_t         seqm;
  volatile uint32_t         boots;
  volatile uint32_t         bootm;
  struct sim_rptun_rsc_s    rsc;
};

struct sim_rptun_dev_s
{
  struct rptun_dev_s        rptun;
  rptun_callback_t          callback;
  void                     *arg;
  int                       master;
  uint32_t                  seq;
  struct sim_rptun_shmem_s *shmem;
  struct simple_addrenv_s   addrenv[2];
  struct rptun_addrenv_s    raddrenv[2];
  char                      cpuname[RPMSG_NAME_SIZE + 1];
  char                      shmemname[RPMSG_NAME_SIZE + 1];
  pid_t                     pid;

  /* Work for transmit */

  struct work_s             work;
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static const char *sim_rptun_get_cpuname(struct rptun_dev_s *dev)
{
  struct sim_rptun_dev_s *priv = container_of(dev,
                                 struct sim_rptun_dev_s, rptun);

  return priv->cpuname;
}

static const struct rptun_addrenv_s *
sim_rptun_get_addrenv(struct rptun_dev_s *dev)
{
  struct sim_rptun_dev_s *priv = container_of(dev,
                                 struct sim_rptun_dev_s, rptun);

  return &priv->raddrenv[0];
}

static struct resource_table *
sim_rptun_get_resource(struct rptun_dev_s *dev)
{
  struct sim_rptun_dev_s *priv = container_of(dev,
                                 struct sim_rptun_dev_s, rptun);

  priv->shmem = host_allocshmem(priv->shmemname,
                                sizeof(*priv->shmem));
  if (!priv->shmem)
    {
      return NULL;
    }

  if (priv->master)
    {
      struct sim_rptun_rsc_s *rsc = &priv->shmem->rsc;

      memset(rsc, 0, sizeof(struct sim_rptun_rsc_s));

      rsc->hdr.ver                    = 1;
      rsc->hdr.num                    = SIM_RPTUN_RSC_NUM;

      /* Virtio Driver 0, VIRTIO_ID_ENTROPY */

      rsc->offset[0]                  = offsetof(struct sim_rptun_rsc_s,
                                                 rng0);
      rsc->rng0.type                  = RSC_VDEV;
      rsc->rng0.id                    = VIRTIO_ID_ENTROPY;
      rsc->rng0.notifyid              = RSC_NOTIFY_ID_ANY;
      rsc->rng0.dfeatures             = 0;
      rsc->rng0.config_len            = 0;
      rsc->rng0.num_of_vrings         = 1;
      rsc->rng0.reserved[0]           = VIRTIO_DEV_DRIVER;
      rsc->rng0.reserved[1]           = 0;
      rsc->rng0_vring.align           = 16;
      rsc->rng0_vring.num             = 8;
      rsc->rng0_vring.notifyid        = RSC_NOTIFY_ID_ANY;
      rsc->rng0_vring.da              = 0;

      /* Virtio Rng0 share memory buffer */

      rsc->offset[1]                  = offsetof(struct sim_rptun_rsc_s,
                                                 rng0_carveout);
      rsc->rng0_carveout.type         = RSC_CARVEOUT;
      rsc->rng0_carveout.da           = offsetof(struct sim_rptun_shmem_s,
                                                 rsc.rng0_shm);
      rsc->rng0_carveout.pa           = FW_RSC_U32_ADDR_ANY;
      rsc->rng0_carveout.len          = sizeof(priv->shmem->rsc.rng0_shm);
      memcpy(rsc->rng0_carveout.name, "vdev0buffer", 12);

      /* Virtio Driver 1, VIRTIO_ID_ENTROPY */

      rsc->offset[2]                  = offsetof(struct sim_rptun_rsc_s,
                                                 rng1);
      rsc->rng1.type                  = RSC_VDEV;
      rsc->rng1.id                    = VIRTIO_ID_ENTROPY;
      rsc->rng1.notifyid              = RSC_NOTIFY_ID_ANY;
      rsc->rng1.dfeatures             = 0;
      rsc->rng1.config_len            = 0;
      rsc->rng1.num_of_vrings         = 1;
      rsc->rng1.reserved[0]           = VIRTIO_DEV_DRIVER;
      rsc->rng1.reserved[1]           = 0;
      rsc->rng1_vring.align           = 16;
      rsc->rng1_vring.num             = 8;
      rsc->rng1_vring.notifyid        = RSC_NOTIFY_ID_ANY;
      rsc->rng1_vring.da              = 0;

      /* Virtio Rng1 share memory buffer */

      rsc->offset[3]                  = offsetof(struct sim_rptun_rsc_s,
                                                 rng1_carveout);
      rsc->rng1_carveout.type         = RSC_CARVEOUT;
      rsc->rng1_carveout.da           = offsetof(struct sim_rptun_shmem_s,
                                                 rsc.rng1_shm);
      rsc->rng1_carveout.pa           = FW_RSC_U32_ADDR_ANY;
      rsc->rng1_carveout.len          = sizeof(priv->shmem->rsc.rng1_shm);
      memcpy(rsc->rng1_carveout.name, "vdev1buffer", 12);

      /* Virtio Driver 2, VIRTIO_ID_RPMSG */

      rsc->offset[4]                  = offsetof(struct sim_rptun_rsc_s,
                                                 rpmsg0);
      rsc->rpmsg0.type                = RSC_VDEV;
      rsc->rpmsg0.id                  = VIRTIO_ID_RPMSG;
      rsc->rpmsg0.notifyid            = RSC_NOTIFY_ID_ANY;
      rsc->rpmsg0.dfeatures           = (1 << VIRTIO_RPMSG_F_NS) |
                                        (1 << VIRTIO_RPMSG_F_ACK) |
                                        (1 << VIRTIO_RPMSG_F_BUFSZ) |
                                        (1 << VIRTIO_RPMSG_F_CPUNAME);
      rsc->rpmsg0.config_len          = sizeof(struct fw_rsc_config);
      rsc->rpmsg0.num_of_vrings       = 2;
      rsc->rpmsg0.reserved[0]         = VIRTIO_DEV_DRIVER;
      rsc->rpmsg0.reserved[1]         = 0;
      rsc->rpmsg0_vring0.align        = 16;
      rsc->rpmsg0_vring0.num          = 8;
      rsc->rpmsg0_vring0.notifyid     = RSC_NOTIFY_ID_ANY;
      rsc->rpmsg0_vring0.da           = 0;
      rsc->rpmsg0_vring1.align        = 16;
      rsc->rpmsg0_vring1.num          = 8;
      rsc->rpmsg0_vring1.notifyid     = RSC_NOTIFY_ID_ANY;
      rsc->rpmsg0_vring1.da           = 0;
      rsc->rpmsg0_config.h2r_buf_size = 0x600;
      rsc->rpmsg0_config.r2h_buf_size = 0x600;
      strlcpy((char *)rsc->rpmsg0_config.host_cpuname,
        CONFIG_RPMSG_LOCAL_CPUNAME, VIRTIO_RPMSG_CPUNAME_SIZE);
      strlcpy((char *)rsc->rpmsg0_config.remote_cpuname,
        priv->cpuname, VIRTIO_RPMSG_CPUNAME_SIZE);

      /* Virtio Rpmsg0 share memory buffer */

      rsc->offset[5]                  = offsetof(struct sim_rptun_rsc_s,
                                                 rpmsg0_carveout);
      rsc->rpmsg0_carveout.type       = RSC_CARVEOUT;
      rsc->rpmsg0_carveout.da         = offsetof(struct sim_rptun_shmem_s,
                                                 rsc.rpmsg0_shm);
      rsc->rpmsg0_carveout.pa         = FW_RSC_U32_ADDR_ANY;
      rsc->rpmsg0_carveout.len        = sizeof(priv->shmem->rsc.rpmsg0_shm);
      memcpy(rsc->rpmsg0_carveout.name, "vdev2buffer", 12);

      /* Virtio Driver 3, VIRTIO_ID_SERIAL */

      rsc->offset[6]               = offsetof(struct sim_rptun_rsc_s,
                                              serial0);
      rsc->serial0.type            = RSC_VDEV;
      rsc->serial0.id              = VIRTIO_ID_CONSOLE;
      rsc->serial0.notifyid        = RSC_NOTIFY_ID_ANY;
      rsc->serial0.dfeatures       = 0;
      rsc->serial0.config_len      = sizeof(struct vhost_serial_config_s);
      rsc->serial0.num_of_vrings   = 2;
      rsc->serial0.reserved[0]     = VIRTIO_DEV_DRIVER;
      rsc->serial0.reserved[1]     = 0;
      rsc->serial0_vring0.align    = 16;
      rsc->serial0_vring0.num      = 8;
      rsc->serial0_vring0.notifyid = RSC_NOTIFY_ID_ANY;
      rsc->serial0_vring0.da       = 0;
      rsc->serial0_vring1.align    = 16;
      rsc->serial0_vring1.num      = 8;
      rsc->serial0_vring1.notifyid = RSC_NOTIFY_ID_ANY;
      rsc->serial0_vring1.da       = 0;
      memcpy(rsc->serial0_config.path , "/dev/ttyVH0", 11);

      /* Virtio Serial0 share memory buffer */

      rsc->offset[7]              = offsetof(struct sim_rptun_rsc_s,
                                             serial0_carveout);
      rsc->serial0_carveout.type  = RSC_CARVEOUT;
      rsc->serial0_carveout.da    = offsetof(struct sim_rptun_shmem_s,
                                             rsc.serial0_shm);
      rsc->serial0_carveout.pa    = FW_RSC_U32_ADDR_ANY;
      rsc->serial0_carveout.len   = sizeof(priv->shmem->rsc.serial0_shm);
      memcpy(rsc->serial0_carveout.name, "vdev3buffer", 12);

      /* Virtio Driver 4, VIRTIO_ID_PING.  Two vrings so either side can
       * initiate, see include/nuttx/virtio/virtio-ping.h.
       */

      rsc->offset[8]                  = offsetof(struct sim_rptun_rsc_s,
                                                 ping0);
      rsc->ping0.type                 = RSC_VDEV;
      rsc->ping0.id                   = VIRTIO_ID_PING;
      rsc->ping0.notifyid             = RSC_NOTIFY_ID_ANY;
      rsc->ping0.dfeatures            = 0;
      rsc->ping0.config_len           = sizeof(struct virtio_ping_config_s);
      rsc->ping0.num_of_vrings        = VIRTIO_PING_VQ_NUM;
      rsc->ping0.reserved[0]          = VIRTIO_DEV_DRIVER;
      rsc->ping0.reserved[1]          = 0;
      rsc->ping0_vring0.align         = 16;
      rsc->ping0_vring0.num           = 8;
      rsc->ping0_vring0.notifyid      = RSC_NOTIFY_ID_ANY;
      rsc->ping0_vring0.da            = 0;
      rsc->ping0_vring1.align         = 16;
      rsc->ping0_vring1.num           = 8;
      rsc->ping0_vring1.notifyid      = RSC_NOTIFY_ID_ANY;
      rsc->ping0_vring1.da            = 0;

      /* The instance name the ping command takes to pick this device */

      strlcpy(rsc->ping0_config.name, "ping0", VIRTIO_PING_NAMELEN);

      /* Virtio Ping0 share memory buffer */

      rsc->offset[9]                  = offsetof(struct sim_rptun_rsc_s,
                                                 ping0_carveout);
      rsc->ping0_carveout.type        = RSC_CARVEOUT;
      rsc->ping0_carveout.da          = offsetof(struct sim_rptun_shmem_s,
                                                 rsc.ping0_shm);
      rsc->ping0_carveout.pa          = FW_RSC_U32_ADDR_ANY;
      rsc->ping0_carveout.len         = sizeof(priv->shmem->rsc.ping0_shm);
      memcpy(rsc->ping0_carveout.name, "vdev4buffer", 12);

      /* Virtio Driver 5, VIRTIO_ID_BLOCK */

      rsc->offset[10]                 = offsetof(struct sim_rptun_rsc_s,
                                                 blk0);
      rsc->blk0.type                  = RSC_VDEV;
      rsc->blk0.id                    = VIRTIO_ID_BLOCK;
      rsc->blk0.notifyid              = RSC_NOTIFY_ID_ANY;
      rsc->blk0.dfeatures             = (1 << VIRTIO_BLK_F_BLK_SIZE) |
                                        (1 << VIRTIO_BLK_F_FLUSH);
      rsc->blk0.config_len            = sizeof(struct vhost_blk_config_s);
      rsc->blk0.num_of_vrings         = 1;
      rsc->blk0.reserved[0]           = VIRTIO_DEV_DRIVER;
      rsc->blk0.reserved[1]           = 0;
      rsc->blk0_vring.align           = 16;
      rsc->blk0_vring.num             = 8;
      rsc->blk0_vring.notifyid        = RSC_NOTIFY_ID_ANY;
      rsc->blk0_vring.da              = 0;
      rsc->blk0_config.config.capacity = SIM_RPTUN_BLK_NSECTORS;
      rsc->blk0_config.config.blk_size = VIRTIO_BLK_SECTOR_SIZE;
      strlcpy(rsc->blk0_config.path, SIM_RPTUN_BLK_PATH,
              sizeof(rsc->blk0_config.path));

      /* Virtio Blk0 share memory buffer */

      rsc->offset[11]                 = offsetof(struct sim_rptun_rsc_s,
                                                 blk0_carveout);
      rsc->blk0_carveout.type         = RSC_CARVEOUT;
      rsc->blk0_carveout.da           = offsetof(struct sim_rptun_shmem_s,
                                                 rsc.blk0_shm);
      rsc->blk0_carveout.pa           = FW_RSC_U32_ADDR_ANY;
      rsc->blk0_carveout.len          = sizeof(priv->shmem->rsc.blk0_shm);
      memcpy(rsc->blk0_carveout.name, "vdev5buffer", 12);

      /* Virtio Driver 6, VIRTIO_ID_GPIO */

      rsc->offset[12]                 = offsetof(struct sim_rptun_rsc_s,
                                                 gpio0);
      rsc->gpio0.type                 = RSC_VDEV;
      rsc->gpio0.id                   = VIRTIO_ID_GPIO;
      rsc->gpio0.notifyid             = RSC_NOTIFY_ID_ANY;
      rsc->gpio0.config_len           =
                                        sizeof(struct vhost_gpio_config_s);
      rsc->gpio0.reserved[0]          = VIRTIO_DEV_DRIVER;
      rsc->gpio0.reserved[1]          = 0;
      rsc->gpio0_vring0.align         = 16;
      rsc->gpio0_vring0.num           = 8;
      rsc->gpio0_vring0.notifyid      = RSC_NOTIFY_ID_ANY;
      rsc->gpio0_vring0.da            = 0;
      /* The config is located after the vring array, so both rings have
       * to be spelled out in the table even when the eventq is declined.
       */

      rsc->gpio0.num_of_vrings        = 2;
      rsc->gpio0_vring1.align         = 16;
      rsc->gpio0_vring1.num           = 8;
      rsc->gpio0_vring1.notifyid      = RSC_NOTIFY_ID_ANY;
      rsc->gpio0_vring1.da            = 0;
#ifdef CONFIG_IOEXPANDER_INT_ENABLE
      rsc->gpio0.dfeatures            = 1 << VIRTIO_GPIO_F_IRQ;
#endif
      rsc->gpio0_config.config.ngpio  = htole16(CONFIG_IOEXPANDER_NPINS);
      rsc->gpio0_config.bus           = 0;

      /* Virtio Gpio0 share memory buffer */

      rsc->offset[13]                 = offsetof(struct sim_rptun_rsc_s,
                                                 gpio0_carveout);
      rsc->gpio0_carveout.type        = RSC_CARVEOUT;
      rsc->gpio0_carveout.da          = offsetof(struct sim_rptun_shmem_s,
                                                 rsc.gpio0_shm);
      rsc->gpio0_carveout.pa          = FW_RSC_U32_ADDR_ANY;
      rsc->gpio0_carveout.len         = sizeof(priv->shmem->rsc.gpio0_shm);
      memcpy(rsc->gpio0_carveout.name, "vdev6buffer", 12);

      /* Virtio Driver 7, VIRTIO_ID_I2C_ADAPTER */

      rsc->offset[14]                 = offsetof(struct sim_rptun_rsc_s,
                                                 i2c0);
      rsc->i2c0.type                  = RSC_VDEV;
      rsc->i2c0.id                    = VIRTIO_ID_I2C_ADAPTER;
      rsc->i2c0.notifyid              = RSC_NOTIFY_ID_ANY;
      rsc->i2c0.dfeatures             = 1UL <<
                                        VIRTIO_I2C_F_ZERO_LENGTH_REQUEST;
      rsc->i2c0.config_len            = sizeof(struct vhost_i2c_config_s);
      rsc->i2c0.num_of_vrings         = 1;
      rsc->i2c0.reserved[0]           = VIRTIO_DEV_DRIVER;
      rsc->i2c0.reserved[1]           = 0;
      rsc->i2c0_vring.align           = 16;
      rsc->i2c0_vring.num             = 8;
      rsc->i2c0_vring.notifyid        = RSC_NOTIFY_ID_ANY;
      rsc->i2c0_vring.da              = 0;
      strlcpy(rsc->i2c0_config.path, "/dev/i2c0",
              sizeof(rsc->i2c0_config.path));

      /* Virtio I2c0 share memory buffer */

      rsc->offset[15]                 = offsetof(struct sim_rptun_rsc_s,
                                                 i2c0_carveout);
      rsc->i2c0_carveout.type         = RSC_CARVEOUT;
      rsc->i2c0_carveout.da           = offsetof(struct sim_rptun_shmem_s,
                                                 rsc.i2c0_shm);
      rsc->i2c0_carveout.pa           = FW_RSC_U32_ADDR_ANY;
      rsc->i2c0_carveout.len          = sizeof(priv->shmem->rsc.i2c0_shm);
      memcpy(rsc->i2c0_carveout.name, "vdev7buffer", 12);

      /* Virtio Driver 8, VIRTIO_ID_SPI */

      rsc->offset[16]                 = offsetof(struct sim_rptun_rsc_s,
                                                 spi0);
      rsc->spi0.type                  = RSC_VDEV;
      rsc->spi0.id                    = VIRTIO_ID_SPI;
      rsc->spi0.notifyid              = RSC_NOTIFY_ID_ANY;
      rsc->spi0.config_len            = sizeof(struct vhost_spi_config_s);
      rsc->spi0.num_of_vrings         = 1;
      rsc->spi0.reserved[0]           = VIRTIO_DEV_DRIVER;
      rsc->spi0.reserved[1]           = 0;
      rsc->spi0_vring.align           = 16;
      rsc->spi0_vring.num             = 8;
      rsc->spi0_vring.notifyid        = RSC_NOTIFY_ID_ANY;
      rsc->spi0_vring.da              = 0;
      rsc->spi0_config.config.cs_max_number = 1;
      strlcpy(rsc->spi0_config.path, "/dev/spi0",
              sizeof(rsc->spi0_config.path));

      /* Virtio Spi0 share memory buffer */

      rsc->offset[17]                 = offsetof(struct sim_rptun_rsc_s,
                                                 spi0_carveout);
      rsc->spi0_carveout.type         = RSC_CARVEOUT;
      rsc->spi0_carveout.da           = offsetof(struct sim_rptun_shmem_s,
                                                 rsc.spi0_shm);
      rsc->spi0_carveout.pa           = FW_RSC_U32_ADDR_ANY;
      rsc->spi0_carveout.len          = sizeof(priv->shmem->rsc.spi0_shm);
      memcpy(rsc->spi0_carveout.name, "vdev8buffer", 12);

      /* Virtio Driver 9, VIRTIO_ID_CAN.  The interface name is what the
       * vhost backend on the peer opens, and it is also the name this end
       * registers its netdev under.
       */

      rsc->offset[18]                 = offsetof(struct sim_rptun_rsc_s,
                                                 can0);
      rsc->can0.type                  = RSC_VDEV;
      rsc->can0.id                    = VIRTIO_ID_CAN;
      rsc->can0.notifyid              = RSC_NOTIFY_ID_ANY;
      rsc->can0.dfeatures             = (1 << VIRTIO_CAN_F_CAN_CLASSIC) |
                                        (1 << VIRTIO_CAN_F_IFNAME);
      rsc->can0.config_len            = sizeof(struct vhost_can_config_s);
      rsc->can0.num_of_vrings         = 3;
      rsc->can0.reserved[0]           = VIRTIO_DEV_DRIVER;
      rsc->can0.reserved[1]           = 0;
      rsc->can0_vring0.align          = 16;
      rsc->can0_vring0.num            = 8;
      rsc->can0_vring0.notifyid       = RSC_NOTIFY_ID_ANY;
      rsc->can0_vring0.da             = 0;
      rsc->can0_vring1.align          = 16;
      rsc->can0_vring1.num            = 8;
      rsc->can0_vring1.notifyid       = RSC_NOTIFY_ID_ANY;
      rsc->can0_vring1.da             = 0;
      rsc->can0_vring2.align          = 16;
      rsc->can0_vring2.num            = 8;
      rsc->can0_vring2.notifyid       = RSC_NOTIFY_ID_ANY;
      rsc->can0_vring2.da             = 0;
      strlcpy(rsc->can0_config.ifname, "vcan0",
              sizeof(rsc->can0_config.ifname));

      /* Virtio Can0 share memory buffer */

      rsc->offset[19]                 = offsetof(struct sim_rptun_rsc_s,
                                                 can0_carveout);
      rsc->can0_carveout.type         = RSC_CARVEOUT;
      rsc->can0_carveout.da           = offsetof(struct sim_rptun_shmem_s,
                                                 rsc.can0_shm);
      rsc->can0_carveout.pa           = FW_RSC_U32_ADDR_ANY;
      rsc->can0_carveout.len          = sizeof(priv->shmem->rsc.can0_shm);
      memcpy(rsc->can0_carveout.name, "vdev9buffer", 12);

      priv->shmem->base           = (uintptr_t)priv->shmem;

      /* The master notifies its slave when it starts again */

      if (priv->shmem->boots & SIM_RPTUN_STATUS_OK)
        {
          priv->shmem->boots = SIM_RPTUN_STATUS_NEED_RESET;
        }

      priv->shmem->bootm = SIM_RPTUN_STATUS_BOOT;
    }
  else
    {
      /* The slave notifies its master when it starts again */

      if (priv->shmem->boots & SIM_RPTUN_STATUS_OK)
        {
          priv->shmem->bootm = SIM_RPTUN_STATUS_NEED_RESET;
        }

      priv->shmem->boots = SIM_RPTUN_STATUS_BOOT;

      /* Wait until master is ready */

      while (!(priv->shmem->bootm & SIM_RPTUN_STATUS_OK))
        {
          usleep(1000);
        }

      priv->shmem->boots    = SIM_RPTUN_STATUS_OK;

      priv->addrenv[0].va   = (uintptr_t)priv->shmem;
      priv->addrenv[0].pa   = priv->shmem->base;
      priv->addrenv[0].size = sizeof(*priv->shmem);

      simple_addrenv_initialize(&priv->addrenv[0]);
    }

  priv->raddrenv[0].pa   = priv->master ? (uintptr_t)priv->shmem :
                                          (uintptr_t)priv->shmem->base;
  priv->raddrenv[0].da   = 0;
  priv->raddrenv[0].size = sizeof(*priv->shmem);

  return &priv->shmem->rsc.hdr;
}

static bool sim_rptun_is_autostart(struct rptun_dev_s *dev)
{
  return true;
}

static bool sim_rptun_is_master(struct rptun_dev_s *dev)
{
  struct sim_rptun_dev_s *priv = container_of(dev,
                                 struct sim_rptun_dev_s, rptun);

  return priv->master;
}

static int sim_rptun_start(struct rptun_dev_s *dev)
{
  struct sim_rptun_dev_s *priv = container_of(dev,
                            struct sim_rptun_dev_s, rptun);
  pid_t pid;

  if (priv->master & SIM_RPTUN_BOOT)
    {
      pid = host_posix_spawn(sim_rptun_get_cpuname(dev), NULL, NULL);
      if (pid < 0)
        {
          return pid;
        }

      priv->pid = pid;
    }

  /* Wait until slave has started */

  while (!(priv->shmem->boots & SIM_RPTUN_STATUS_BOOT))
    {
      usleep(1000);
    }

  priv->shmem->bootm = SIM_RPTUN_STATUS_OK;
  return 0;
}

static int sim_rptun_stop(struct rptun_dev_s *dev)
{
  struct sim_rptun_dev_s *priv = container_of(dev,
                              struct sim_rptun_dev_s, rptun);

  if ((priv->master & SIM_RPTUN_BOOT) && priv->pid > 0)
    {
      host_kill(priv->pid, SIGKILL);
      host_waitpid(priv->pid);
    }

  /* Master cleans shmem when both sides are about to exit */

  if (priv->shmem && (priv->shmem->boots & SIM_RPTUN_STATUS_OK))
    {
      host_freeshmem(priv->shmem, sizeof(*priv->shmem));
      priv->shmem = NULL;
      host_unlinkshmem(priv->shmemname);
    }

  return 0;
}

static int sim_rptun_notify(struct rptun_dev_s *dev, uint32_t vqid)
{
  struct sim_rptun_dev_s *priv = container_of(dev,
                                 struct sim_rptun_dev_s, rptun);

  if (priv->master)
    {
      priv->shmem->seqm++;
    }
  else
    {
      priv->shmem->seqs++;
    }

  return 0;
}

static int sim_rptun_register_callback(struct rptun_dev_s *dev,
                                       rptun_callback_t callback,
                                       void *arg)
{
  struct sim_rptun_dev_s *priv = container_of(dev,
                                 struct sim_rptun_dev_s, rptun);

  priv->callback = callback;
  priv->arg      = arg;
  return 0;
}

static void sim_rptun_check_reset(struct sim_rptun_dev_s *priv)
{
  if (priv->master &&
      (priv->shmem->bootm & SIM_RPTUN_STATUS_NEED_RESET))
    {
      priv->shmem->bootm = 0;
      rptun_boot(priv->cpuname);
    }
  else if (!priv->master &&
           (priv->shmem->boots & SIM_RPTUN_STATUS_NEED_RESET))
    {
      priv->shmem->boots = 0;
      rptun_boot(priv->cpuname);
    }
}

static void sim_rptun_work(void *arg)
{
  struct sim_rptun_dev_s *dev = (struct sim_rptun_dev_s *)arg;
  irqstate_t flags = irq_save_nopreempt();

  if (dev->shmem != NULL)
    {
      bool should_notify = false;

      /* Check if master/slave need to reset */

      sim_rptun_check_reset(dev);

      if (dev->master && dev->seq != dev->shmem->seqs)
        {
          dev->seq = dev->shmem->seqs;
          should_notify = true;
        }
      else if (!dev->master && dev->seq != dev->shmem->seqm)
        {
          dev->seq = dev->shmem->seqm;
          should_notify = true;
        }

      if (should_notify && dev->callback != NULL)
        {
          dev->callback(dev->arg, RPTUN_NOTIFY_ALL);
        }
    }

  irq_restore_nopreempt(flags);
  work_queue_next_wq(g_work_queue, &dev->work, sim_rptun_work, dev,
                     SIM_RPTUN_WORK_DELAY);
}

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct rptun_ops_s g_sim_rptun_ops =
{
  .get_cpuname       = sim_rptun_get_cpuname,
  .get_addrenv       = sim_rptun_get_addrenv,
  .get_resource      = sim_rptun_get_resource,
  .is_autostart      = sim_rptun_is_autostart,
  .is_master         = sim_rptun_is_master,
  .start             = sim_rptun_start,
  .stop              = sim_rptun_stop,
  .notify            = sim_rptun_notify,
  .register_callback = sim_rptun_register_callback,
};

/****************************************************************************
 * Public Functions
 ****************************************************************************/

int sim_rptun_init(const char *shmemname, const char *cpuname, int master)
{
  struct sim_rptun_dev_s *dev;
  int ret;

  dev = kmm_zalloc(sizeof(*dev));
  if (dev == NULL)
    {
      return -ENOMEM;
    }

  dev->master = master;
  dev->rptun.ops = &g_sim_rptun_ops;
  strlcpy(dev->cpuname, cpuname, RPMSG_NAME_SIZE);
  strlcpy(dev->shmemname, shmemname, RPMSG_NAME_SIZE);

  ret = rptun_initialize(&dev->rptun);
  if (ret < 0)
    {
      kmm_free(dev);
      return ret;
    }

  return work_queue_wq(g_work_queue, &dev->work, sim_rptun_work, dev, 0);
}
