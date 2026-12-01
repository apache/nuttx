/****************************************************************************
 * drivers/power/battery/pf1550.c
 *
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

/* Lower half of the battery charger driver for the NXP PF1550 PMIC.  The
 * regulators are left as programmed by the OTP or the bootloader.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/param.h>
#include <stdbool.h>
#include <stdint.h>
#include <errno.h>
#include <assert.h>

#include <nuttx/debug.h>

#include <nuttx/kmalloc.h>
#include <nuttx/i2c/i2c_master.h>
#include <nuttx/power/battery_charger.h>
#include <nuttx/power/battery_ioctl.h>
#include <nuttx/power/pf1550.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Registers */

#define PF1550_DEVICE_ID        0x00
#define PF1550_VBUS_SNS         0x86
#define PF1550_CHG_SNS          0x87
#define PF1550_BATT_SNS         0x88
#define PF1550_CHG_OPER         0x89
#define PF1550_CHG_CURR_CNFG    0x8e
#define PF1550_BATT_REG         0x8f
#define PF1550_VBUS_INLIM_CNFG  0x94

#define DEVICE_ID_MASK          0x07
#define DEVICE_ID_PF1550        0x04

#define VBUS_VALID              (1 << 5)

/* CHG_OPER[1:0] */

#define CHG_OPER_MASK           0x03
#define CHG_OPER_LINEAR_ON      0x01  /* Charger off, linear on */
#define CHG_OPER_CHARGER_ON     0x02  /* Charger on, linear on */

/* CHG_SNS[3:0] */

#define CHG_SNS_MASK            0x0f
#define CHG_SNS_PRECHARGE       0x00
#define CHG_SNS_FAST_CC         0x01
#define CHG_SNS_FAST_CV         0x02
#define CHG_SNS_EOC             0x03
#define CHG_SNS_DONE            0x04
#define CHG_SNS_TIMER_FAULT     0x06
#define CHG_SNS_THM_SUSPEND     0x07
#define CHG_SNS_OFF             0x08
#define CHG_SNS_BATT_OV         0x09
#define CHG_SNS_TSHDN           0x0a
#define CHG_SNS_LINEAR_ONLY     0x0c
#define CHG_SNS_WDT             (1 << 5)

/* BATT_SNS[2:0] */

#define BATT_SNS_MASK           0x07
#define BATT_SNS_NO_VBUS        0x00
#define BATT_SNS_TIMER_FAULT    0x02
#define BATT_SNS_OV             0x05
#define BATT_SNS_NO_BATT        0x06

/* CHG_CC[4:0]: 100 mA + 50 mA steps, up to 1000 mA */

#define CHG_CC_MASK             0x1f
#define CHG_CC_MIN              100
#define CHG_CC_MAX              1000
#define CHG_CC_STEP             50

/* CHGCV[5:0]: 3.50 V (8) + 20 mV steps, up to 4.44 V (55) */

#define CHGCV_MASK              0x3f
#define CHGCV_MIN               3500
#define CHGCV_MAX               4440
#define CHGCV_STEP              20
#define CHGCV_OFFSET            8

#define VBUS_LIN_ILIM_SHIFT     3
#define VBUS_LIN_ILIM_MASK      (0x1f << VBUS_LIN_ILIM_SHIFT)

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct pf1550_dev_s
{
  struct battery_charger_dev_s dev;   /* Must be first */
  FAR struct i2c_master_s     *i2c;   /* I2C interface */
  uint8_t                      addr;  /* I2C address */
  uint32_t                     frequency;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int pf1550_state(FAR struct battery_charger_dev_s *dev,
                        FAR int *status);
static int pf1550_health(FAR struct battery_charger_dev_s *dev,
                         FAR int *health);
static int pf1550_online(FAR struct battery_charger_dev_s *dev,
                         FAR bool *status);
static int pf1550_voltage(FAR struct battery_charger_dev_s *dev,
                          int value);
static int pf1550_current(FAR struct battery_charger_dev_s *dev,
                          int value);
static int pf1550_input_current(FAR struct battery_charger_dev_s *dev,
                                int value);
static int pf1550_operate(FAR struct battery_charger_dev_s *dev,
                          uintptr_t param);
static int pf1550_chipid(FAR struct battery_charger_dev_s *dev,
                         FAR unsigned int *value);
static int pf1550_get_voltage(FAR struct battery_charger_dev_s *dev,
                              FAR int *value);
static int pf1550_voltage_info(FAR struct battery_charger_dev_s *dev,
                               FAR int *value);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct battery_charger_operations_s g_pf1550ops =
{
  pf1550_state,
  pf1550_health,
  pf1550_online,
  pf1550_voltage,
  pf1550_current,
  pf1550_input_current,
  pf1550_operate,
  pf1550_chipid,
  pf1550_get_voltage,
  pf1550_voltage_info,
  NULL                    /* get_protocol */
};

/* VBUS input current limit steps in mA, index is the register value */

static const uint16_t g_pf1550_ilim[] =
{
  10, 15, 20, 25, 30, 35, 40, 45, 50, 100, 150, 200, 300, 400, 500, 600,
  700, 800, 900, 1000, 1500
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pf1550_getreg
 *
 * Description:
 *   Read an 8-bit register.
 *
 ****************************************************************************/

static int pf1550_getreg(FAR struct pf1550_dev_s *priv, uint8_t regaddr,
                         FAR uint8_t *regval)
{
  struct i2c_config_s config;
  int ret;

  config.frequency = priv->frequency;
  config.address   = priv->addr;
  config.addrlen   = 7;

  ret = i2c_writeread(priv->i2c, &config, &regaddr, 1, regval, 1);
  if (ret < 0)
    {
      baterr("ERROR: read of reg 0x%02x failed: %d\n", regaddr, ret);
      return ret;
    }

  return OK;
}

/****************************************************************************
 * Name: pf1550_putreg
 *
 * Description:
 *   Write an 8-bit register.
 *
 ****************************************************************************/

static int pf1550_putreg(FAR struct pf1550_dev_s *priv, uint8_t regaddr,
                         uint8_t regval)
{
  struct i2c_config_s config;
  uint8_t buffer[2];
  int ret;

  config.frequency = priv->frequency;
  config.address   = priv->addr;
  config.addrlen   = 7;

  buffer[0] = regaddr;
  buffer[1] = regval;

  ret = i2c_write(priv->i2c, &config, buffer, sizeof(buffer));
  if (ret < 0)
    {
      baterr("ERROR: write of reg 0x%02x failed: %d\n", regaddr, ret);
      return ret;
    }

  return OK;
}

/****************************************************************************
 * Name: pf1550_modifyreg
 *
 * Description:
 *   Read, modify and write back an 8-bit register.
 *
 ****************************************************************************/

static int pf1550_modifyreg(FAR struct pf1550_dev_s *priv, uint8_t regaddr,
                            uint8_t clearbits, uint8_t setbits)
{
  uint8_t regval;
  int ret;

  ret = pf1550_getreg(priv, regaddr, &regval);
  if (ret < 0)
    {
      return ret;
    }

  regval &= ~clearbits;
  regval |= setbits;

  return pf1550_putreg(priv, regaddr, regval);
}

/****************************************************************************
 * Name: pf1550_state
 ****************************************************************************/

static int pf1550_state(FAR struct battery_charger_dev_s *dev,
                        FAR int *status)
{
  FAR struct pf1550_dev_s *priv = (FAR struct pf1550_dev_s *)dev;
  uint8_t chg;
  uint8_t batt;
  int ret;

  ret = pf1550_getreg(priv, PF1550_CHG_SNS, &chg);
  if (ret < 0)
    {
      return ret;
    }

  ret = pf1550_getreg(priv, PF1550_BATT_SNS, &batt);
  if (ret < 0)
    {
      return ret;
    }

  switch (chg & CHG_SNS_MASK)
    {
      case CHG_SNS_PRECHARGE:
      case CHG_SNS_FAST_CC:
      case CHG_SNS_FAST_CV:
        *status = BATTERY_CHARGING;
        break;

      case CHG_SNS_EOC:
      case CHG_SNS_DONE:
        *status = BATTERY_FULL;
        break;

      case CHG_SNS_TIMER_FAULT:
      case CHG_SNS_BATT_OV:
      case CHG_SNS_TSHDN:
        *status = BATTERY_FAULT;
        break;

      default:

        /* Not charging: the battery supplies the system without input */

        batt &= BATT_SNS_MASK;
        *status = batt == BATT_SNS_NO_VBUS ? BATTERY_DISCHARGING :
                                              BATTERY_IDLE;
        break;
    }

  return OK;
}

/****************************************************************************
 * Name: pf1550_health
 ****************************************************************************/

static int pf1550_health(FAR struct battery_charger_dev_s *dev,
                         FAR int *health)
{
  FAR struct pf1550_dev_s *priv = (FAR struct pf1550_dev_s *)dev;
  uint8_t chg;
  uint8_t batt;
  int ret;

  ret = pf1550_getreg(priv, PF1550_CHG_SNS, &chg);
  if (ret < 0)
    {
      return ret;
    }

  ret = pf1550_getreg(priv, PF1550_BATT_SNS, &batt);
  if (ret < 0)
    {
      return ret;
    }

  batt &= BATT_SNS_MASK;

  if (batt == BATT_SNS_NO_BATT)
    {
      *health = BATTERY_HEALTH_DISCONNECTED;
    }
  else if (batt == BATT_SNS_OV || (chg & CHG_SNS_MASK) == CHG_SNS_BATT_OV)
    {
      *health = BATTERY_HEALTH_OVERVOLTAGE;
    }
  else if (batt == BATT_SNS_TIMER_FAULT ||
           (chg & CHG_SNS_MASK) == CHG_SNS_TIMER_FAULT)
    {
      *health = BATTERY_HEALTH_SAFE_TMR_EXP;
    }
  else if ((chg & CHG_SNS_WDT) != 0)
    {
      *health = BATTERY_HEALTH_WD_TMR_EXP;
    }
  else if ((chg & CHG_SNS_MASK) == CHG_SNS_TSHDN)
    {
      *health = BATTERY_HEALTH_OVERHEAT;
    }
  else if ((chg & CHG_SNS_MASK) == CHG_SNS_THM_SUSPEND)
    {
      *health = BATTERY_HEALTH_UNSPEC_FAIL;
    }
  else
    {
      *health = BATTERY_HEALTH_GOOD;
    }

  return OK;
}

/****************************************************************************
 * Name: pf1550_online
 ****************************************************************************/

static int pf1550_online(FAR struct battery_charger_dev_s *dev,
                         FAR bool *status)
{
  FAR struct pf1550_dev_s *priv = (FAR struct pf1550_dev_s *)dev;
  uint8_t regval;
  int ret;

  ret = pf1550_getreg(priv, PF1550_VBUS_SNS, &regval);
  if (ret < 0)
    {
      return ret;
    }

  *status = (regval & VBUS_VALID) != 0;
  return OK;
}

/****************************************************************************
 * Name: pf1550_voltage
 *
 * Description:
 *   Set the charge voltage in mV, from 3500 to 4440 in steps of 20 mV.
 *
 ****************************************************************************/

static int pf1550_voltage(FAR struct battery_charger_dev_s *dev,
                          int value)
{
  FAR struct pf1550_dev_s *priv = (FAR struct pf1550_dev_s *)dev;

  if (value < CHGCV_MIN || value > CHGCV_MAX)
    {
      return -EINVAL;
    }

  return pf1550_modifyreg(priv, PF1550_BATT_REG, CHGCV_MASK,
                          (value - CHGCV_MIN) / CHGCV_STEP + CHGCV_OFFSET);
}

/****************************************************************************
 * Name: pf1550_current
 *
 * Description:
 *   Set the fast charge current in mA, from 100 to 1000.  The value is
 *   rounded down to a step of 50 mA.
 *
 ****************************************************************************/

static int pf1550_current(FAR struct battery_charger_dev_s *dev,
                          int value)
{
  FAR struct pf1550_dev_s *priv = (FAR struct pf1550_dev_s *)dev;

  if (value < CHG_CC_MIN || value > CHG_CC_MAX)
    {
      return -EINVAL;
    }

  return pf1550_modifyreg(priv, PF1550_CHG_CURR_CNFG, CHG_CC_MASK,
                          (value - CHG_CC_MIN) / CHG_CC_STEP);
}

/****************************************************************************
 * Name: pf1550_input_current
 *
 * Description:
 *   Set the VBUS input current limit in mA, rounded down to a supported
 *   step from 10 to 1500.
 *
 ****************************************************************************/

static int pf1550_input_current(FAR struct battery_charger_dev_s *dev,
                                int value)
{
  FAR struct pf1550_dev_s *priv = (FAR struct pf1550_dev_s *)dev;
  int i;

  if (value < g_pf1550_ilim[0])
    {
      return -EINVAL;
    }

  for (i = nitems(g_pf1550_ilim) - 1; i > 0; i--)
    {
      if (g_pf1550_ilim[i] <= value)
        {
          break;
        }
    }

  return pf1550_modifyreg(priv, PF1550_VBUS_INLIM_CNFG, VBUS_LIN_ILIM_MASK,
                          i << VBUS_LIN_ILIM_SHIFT);
}

/****************************************************************************
 * Name: pf1550_operate
 *
 * Description:
 *   BATIO_OPRTN_CHARGE: u8[0] not zero enables the charger, zero turns it
 *   off and keeps the linear regulator on.
 *
 ****************************************************************************/

static int pf1550_operate(FAR struct battery_charger_dev_s *dev,
                          uintptr_t param)
{
  FAR struct pf1550_dev_s *priv = (FAR struct pf1550_dev_s *)dev;
  FAR struct batio_operate_msg_s *msg =
    (FAR struct batio_operate_msg_s *)param;

  if (msg->operate_type != BATIO_OPRTN_CHARGE)
    {
      return -ENOSYS;
    }

  return pf1550_modifyreg(priv, PF1550_CHG_OPER, CHG_OPER_MASK,
                          msg->u8[0] != 0 ? CHG_OPER_CHARGER_ON :
                                            CHG_OPER_LINEAR_ON);
}

/****************************************************************************
 * Name: pf1550_chipid
 ****************************************************************************/

static int pf1550_chipid(FAR struct battery_charger_dev_s *dev,
                         FAR unsigned int *value)
{
  FAR struct pf1550_dev_s *priv = (FAR struct pf1550_dev_s *)dev;
  uint8_t regval;
  int ret;

  ret = pf1550_getreg(priv, PF1550_DEVICE_ID, &regval);
  if (ret < 0)
    {
      return ret;
    }

  *value = regval;
  return OK;
}

/****************************************************************************
 * Name: pf1550_get_voltage
 ****************************************************************************/

static int pf1550_get_voltage(FAR struct battery_charger_dev_s *dev,
                              FAR int *value)
{
  /* The PF1550 cannot measure the battery voltage */

  return -ENOSYS;
}

/****************************************************************************
 * Name: pf1550_voltage_info
 ****************************************************************************/

static int pf1550_voltage_info(FAR struct battery_charger_dev_s *dev,
                               FAR int *value)
{
  /* The PF1550 cannot measure the input voltage */

  return -ENOSYS;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pf1550_initialize
 *
 * Description:
 *   Initialize the PF1550 battery charger lower half.
 *
 ****************************************************************************/

FAR struct battery_charger_dev_s *
pf1550_initialize(FAR struct i2c_master_s *i2c, uint8_t addr,
                  uint32_t frequency)
{
  FAR struct pf1550_dev_s *priv;
  uint8_t regval;

  DEBUGASSERT(i2c != NULL);

  priv = kmm_zalloc(sizeof(struct pf1550_dev_s));
  if (priv == NULL)
    {
      return NULL;
    }

  priv->dev.ops   = &g_pf1550ops;
  priv->i2c       = i2c;
  priv->addr      = addr;
  priv->frequency = frequency;

  if (pf1550_getreg(priv, PF1550_DEVICE_ID, &regval) < 0 ||
      (regval & DEVICE_ID_MASK) != DEVICE_ID_PF1550)
    {
      baterr("ERROR: PF1550 not found\n");
      kmm_free(priv);
      return NULL;
    }

  return &priv->dev;
}
