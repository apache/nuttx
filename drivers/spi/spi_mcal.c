/****************************************************************************
 * drivers/spi/spi_mcal.c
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

#include <debug.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#include <nuttx/arch.h>
#include <nuttx/kmalloc.h>
#include <nuttx/mutex.h>
#include <nuttx/nuttx.h>
#include <nuttx/spi/spi.h>
#include <nuttx/spi/spi_mcal.h>
#include <nuttx/spi/spi_transfer.h>

#include "Spi.h"

#if SPI_DEV_ERR_REPORTING == STD_ON || \
    SPI_RUNTIME_ERR_REPORTING == STD_ON
#  include "Det.h"
#endif

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Keep adapter SIDs outside the MCAL SPI SID range. */

#define MCAL_SPI_SID_INITIALIZE (0x80u)
#define MCAL_SPI_SID_SELECT     (0x81u)
#define MCAL_SPI_SID_EXCHANGE   (0x82u)

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct mcal_spi_priv_s
{
  struct spi_dev_s dev;
  FAR const struct mcal_spi_config_s *cfg;
  mutex_t lock;
  FAR const struct mcal_spi_device_s *device;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int mcal_spi_lock(FAR struct spi_dev_s *dev, bool lock);
static void mcal_spi_select(FAR struct spi_dev_s *dev, uint32_t devid,
                            bool selected);
static uint32_t mcal_spi_setfrequency(FAR struct spi_dev_s *dev,
                                      uint32_t frequency);
#ifdef CONFIG_SPI_DELAY_CONTROL
static int mcal_spi_setdelay(FAR struct spi_dev_s *dev, uint32_t a,
                             uint32_t b, uint32_t c, uint32_t i);
#endif
static void mcal_spi_setmode(FAR struct spi_dev_s *dev, enum spi_mode_e mode);
#ifdef CONFIG_SPI_HWFEATURES
static int mcal_spi_hwfeatures(FAR struct spi_dev_s *dev,
                               spi_hwfeatures_t features);
#endif
static uint32_t mcal_spi_send(FAR struct spi_dev_s *dev, uint32_t wd);
static int mcal_spi_transfer(FAR struct mcal_spi_priv_s *priv,
                             FAR const void *txbuffer, FAR void *rxbuffer,
                             size_t nwords);
static int mcal_spi_exchange(FAR struct spi_dev_s *dev,
                             FAR const void *txbuffer, FAR void *rxbuffer,
                             size_t nwords);
static FAR const struct mcal_spi_device_s *
mcal_spi_find_device(FAR const struct mcal_spi_priv_s *priv, uint32_t devid);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct spi_ops_s g_mcal_spi_ops =
{
  .lock = mcal_spi_lock,
  .select = mcal_spi_select,
  .setfrequency = mcal_spi_setfrequency,
#ifdef CONFIG_SPI_DELAY_CONTROL
  .setdelay = mcal_spi_setdelay,
#endif
  .setmode = mcal_spi_setmode,
#ifdef CONFIG_SPI_HWFEATURES
  .hwfeatures = mcal_spi_hwfeatures,
#endif
  .send = mcal_spi_send,
  .exchange = mcal_spi_exchange,
};

/****************************************************************************
 * Private Helpers
 ****************************************************************************/

static FAR const struct mcal_spi_device_s *
mcal_spi_find_device(FAR const struct mcal_spi_priv_s *priv, uint32_t devid)
{
  size_t dev_idx;

  for (dev_idx = 0; dev_idx < priv->cfg->num_devices; dev_idx++)
    {
      if (priv->cfg->devices[dev_idx].devid == devid)
        {
          return &priv->cfg->devices[dev_idx];
        }
    }
  return NULL;
}

/****************************************************************************
 * SPI Ops Implementations
 ****************************************************************************/

static int mcal_spi_lock(FAR struct spi_dev_s *dev, bool lock)
{
  FAR struct mcal_spi_priv_s *priv = (FAR struct mcal_spi_priv_s *)dev;
  int ret;

  if (up_interrupt_context())
    {
      return OK;
    }

  if (!lock)
    {
      return nxmutex_unlock(&priv->lock);
    }

  ret = nxmutex_lock(&priv->lock);

  if (ret < 0)
    {
      return ret;
    }

  priv->device = NULL;
  return OK;
}

static void mcal_spi_select(FAR struct spi_dev_s *dev, uint32_t devid,
                            bool selected)
{
  FAR struct mcal_spi_priv_s *priv = (FAR struct mcal_spi_priv_s *)dev;
  FAR const struct mcal_spi_device_s *device;

  if (!selected)
    {
      priv->device = NULL;
      return;
    }

  device = mcal_spi_find_device(priv, devid);
  if (device == NULL)
    {
#if SPI_DEV_ERR_REPORTING == STD_ON
      Det_ReportError(SPI_MODULE_ID, SPI_MODULE_INSTANCE,
                     MCAL_SPI_SID_SELECT, SPI_E_PARAM_CHANNEL);
#endif
      return;
    }

  priv->device = device;
}

static uint32_t mcal_spi_setfrequency(FAR struct spi_dev_s *dev,
                                      uint32_t frequency)
{
  UNUSED(dev);
  return -ENOSYS;
}

#ifdef CONFIG_SPI_DELAY_CONTROL
static int mcal_spi_setdelay(FAR struct spi_dev_s *dev, uint32_t a,
                             uint32_t b, uint32_t c, uint32_t i)
{
  UNUSED(dev);
  UNUSED(a);
  UNUSED(b);
  UNUSED(c);
  UNUSED(i);
  return OK;
}
#endif

static void mcal_spi_setmode(FAR struct spi_dev_s *dev, enum spi_mode_e mode)
{
  UNUSED(dev);
  UNUSED(mode);
}

#ifdef CONFIG_SPI_HWFEATURES
static int mcal_spi_hwfeatures(FAR struct spi_dev_s *dev,
                               spi_hwfeatures_t features)
{
  UNUSED(dev);
  return (features == 0) ? OK : -ENOSYS;
}
#endif

static uint32_t mcal_spi_send(FAR struct spi_dev_s *dev, uint32_t wd)
{
  uint32_t rxword = 0;
  int ret;

  ret = mcal_spi_exchange(dev, &wd, &rxword, 1);
  if (ret != OK)
    {
      return (uint32_t)ret;
    }

  return rxword;
}

static int mcal_spi_transfer(FAR struct mcal_spi_priv_s *priv,
                             FAR const void *txbuffer, FAR void *rxbuffer,
                             size_t nwords)
{
  FAR const struct mcal_spi_device_s *device = priv->device;
  Spi_NumberOfDataType length;
  Spi_NumberOfDataType max_length;

  if (device == NULL)
    {
#if SPI_DEV_ERR_REPORTING == STD_ON
      Det_ReportError(SPI_MODULE_ID, SPI_MODULE_INSTANCE,
                     MCAL_SPI_SID_EXCHANGE, SPI_E_PARAM_CHANNEL);
#endif
      return -EINVAL;
    }

  /* Spi_SetupEB() length is in data elements. */

  max_length = (Spi_NumberOfDataType)-1;
  if (nwords == 0 || nwords > (size_t)max_length)
    {
#if SPI_DEV_ERR_REPORTING == STD_ON
      Det_ReportError(SPI_MODULE_ID, SPI_MODULE_INSTANCE,
                     MCAL_SPI_SID_EXCHANGE, SPI_E_PARAM_LENGTH);
#endif
      return -EINVAL;
    }

  length = (Spi_NumberOfDataType)nwords;
  if (Spi_SetupEB(device->sync_ch_id, txbuffer, rxbuffer, length) != E_OK)
    {
      return -EIO;
    }

  if (Spi_SyncTransmit(device->sync_seq_id) != E_OK)
    {
      return -EIO;
    }

  return (Spi_GetSequenceResult(device->sync_seq_id) == SPI_SEQ_OK) ?
         OK : -EIO;
}

static int mcal_spi_exchange(FAR struct spi_dev_s *dev,
                             FAR const void *txbuffer, FAR void *rxbuffer,
                             size_t nwords)
{
  FAR struct mcal_spi_priv_s *priv = (FAR struct mcal_spi_priv_s *)dev;
  int ret;

  if (up_interrupt_context() &&
      Spi_GetHWUnitStatus(priv->cfg->hwunit) != SPI_IDLE)
    {
      return -EBUSY;
    }

  ret = mcal_spi_transfer(priv, txbuffer, rxbuffer, nwords);
  return ret;
}

/****************************************************************************
 * Initialization
 ****************************************************************************/

int mcal_spi_initialize(FAR const Spi_ConfigType *config,
                        FAR const struct mcal_spi_config_s *devinfos,
                        size_t ndevinfos)
{
  FAR struct mcal_spi_priv_s *priv;
  size_t bus_idx;
  Spi_StatusType status;
  int ret;

  if (config == NULL || (devinfos == NULL && ndevinfos != 0))
    {
#if SPI_DEV_ERR_REPORTING == STD_ON
      Det_ReportError(SPI_MODULE_ID, SPI_MODULE_INSTANCE,
                     MCAL_SPI_SID_INITIALIZE, SPI_E_PARAM_POINTER);
#endif
      return -EINVAL;
    }

  for (bus_idx = 0; bus_idx < ndevinfos; bus_idx++)
    {
      FAR const struct mcal_spi_config_s *cfg = &devinfos[bus_idx];

      if (cfg->num_devices == 0 || cfg->devices == NULL)
        {
#if SPI_DEV_ERR_REPORTING == STD_ON
          Det_ReportError(SPI_MODULE_ID, SPI_MODULE_INSTANCE,
                         MCAL_SPI_SID_INITIALIZE,
                         SPI_E_PARAM_POINTER);
#endif
          return -EINVAL;
        }
    }

  Spi_Init(config);
  status = Spi_GetStatus();
  if (status == SPI_UNINIT)
    {
#if SPI_RUNTIME_ERR_REPORTING == STD_ON
      Det_ReportRuntimeError(SPI_MODULE_ID, SPI_MODULE_INSTANCE,
                             MCAL_SPI_SID_INITIALIZE, SPI_E_UNINIT);
#endif
      return -EIO;
    }

  for (bus_idx = 0; bus_idx < ndevinfos; bus_idx++)
    {
      FAR const struct mcal_spi_config_s *cfg = &devinfos[bus_idx];

      priv = kmm_zalloc(sizeof(*priv));
      if (priv == NULL)
        {
#if SPI_RUNTIME_ERR_REPORTING == STD_ON
          Det_ReportRuntimeError(SPI_MODULE_ID, SPI_MODULE_INSTANCE,
                                 MCAL_SPI_SID_INITIALIZE,
                                 SPI_E_UNINIT);
#endif
          return -ENOMEM;
        }

      priv->dev.ops = &g_mcal_spi_ops;
      priv->cfg = cfg;
      priv->device = NULL;
      nxmutex_init(&priv->lock);

      ret = spi_register(&priv->dev, (int)cfg->hwunit);
      if (ret < 0)
        {
#if SPI_RUNTIME_ERR_REPORTING == STD_ON
          Det_ReportRuntimeError(SPI_MODULE_ID, SPI_MODULE_INSTANCE,
                                 MCAL_SPI_SID_INITIALIZE,
                                 SPI_E_UNINIT);
#endif
          nxmutex_destroy(&priv->lock);
          kmm_free(priv);
          return ret;
        }
    }
  return OK;
}
