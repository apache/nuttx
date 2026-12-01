/****************************************************************************
 * boards/arm/stm32h7/portenta-h7/src/portenta-h7.h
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

#ifndef __BOARDS_ARM_STM32H7_PORTENTA_H7_SRC_PORTENTA_H7_H
#define __BOARDS_ARM_STM32H7_PORTENTA_H7_SRC_PORTENTA_H7_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/compiler.h>

#include <stdbool.h>
#include <stdint.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Configuration ************************************************************/

/* procfs File System */

#ifdef CONFIG_FS_PROCFS
#  ifdef CONFIG_NSH_PROC_MOUNTPOINT
#    define STM32_PROCFS_MOUNTPOINT CONFIG_NSH_PROC_MOUNTPOINT
#  else
#    define STM32_PROCFS_MOUNTPOINT "/proc"
#  endif
#endif

/* LED */

#define GPIO_LD1       (GPIO_OUTPUT | GPIO_PUSHPULL | GPIO_SPEED_50MHz | \
                        GPIO_OUTPUT_CLEAR | GPIO_PORTK | GPIO_PIN5)
#define GPIO_LD2       (GPIO_OUTPUT | GPIO_PUSHPULL | GPIO_SPEED_50MHz | \
                        GPIO_OUTPUT_CLEAR | GPIO_PORTK | GPIO_PIN6)
#define GPIO_LD3       (GPIO_OUTPUT | GPIO_PUSHPULL | GPIO_SPEED_50MHz | \
                        GPIO_OUTPUT_CLEAR | GPIO_PORTK | GPIO_PIN7)

#define GPIO_LED_RED   GPIO_LD1
#define GPIO_LED_GREEN GPIO_LD2
#define GPIO_LED_BLUE  GPIO_LD3

/* PMIC - MC34PF1550A4EP */

#define GPIO_PF1550_STBNY  (GPIO_OUTPUT | GPIO_PUSHPULL | GPIO_SPEED_50MHz | \
                            GPIO_OUTPUT_CLEAR | GPIO_PORTJ | GPIO_PIN0)
#define GPIO_PF1550_INT    (GPIO_INPUT | GPIO_FLOAT | GPIO_EXTI | \
                            GPIO_PORTK | GPIO_PIN0)

/* ULPI PHY reset, active low */

#define GPIO_ULPI_RESET    (GPIO_OUTPUT | GPIO_PUSHPULL | GPIO_SPEED_50MHz | \
                            GPIO_OUTPUT_SET | GPIO_PORTJ | GPIO_PIN4)

/* Ethernet PHY reset, active low */

#define GPIO_ETH_RESET     (GPIO_OUTPUT | GPIO_PUSHPULL | GPIO_SPEED_50MHz | \
                            GPIO_OUTPUT_SET | GPIO_PORTJ | GPIO_PIN15)

/* Murata 1DX (CYW4343W) WLAN, WL_REG_ON high = on */

#define GPIO_WLAN_REG_ON   (GPIO_OUTPUT | GPIO_PUSHPULL | GPIO_SPEED_2MHz | \
                            GPIO_OUTPUT_CLEAR | GPIO_PORTJ | GPIO_PIN1)

/* MX25L12833F QSPI NOR flash MTD device */

#define PORTENTAH7_MX25_PATH  "/dev/mx25"

/* Murata 1DX (CYW4343W) Bluetooth, BT_REG_ON high = on */

#define GPIO_BT_REG_ON     (GPIO_OUTPUT | GPIO_PUSHPULL | GPIO_SPEED_2MHz | \
                            GPIO_OUTPUT_CLEAR | GPIO_PORTJ | GPIO_PIN12)
#define GPIO_BT_DEV_WAKE   (GPIO_OUTPUT | GPIO_PUSHPULL | GPIO_SPEED_2MHz | \
                            GPIO_OUTPUT_CLEAR | GPIO_PORTJ | GPIO_PIN14)
#define GPIO_BT_HOST_WAKE  (GPIO_INPUT | GPIO_FLOAT | GPIO_PORTJ | GPIO_PIN13)

#define SDIO_WLAN0_SLOTNO  0  /* SDMMC1 */
#define SDIO_WLAN0_MINOR   0

#ifdef CONFIG_PORTENTAH7_MACHINE_CONTROL

/* Portenta Machine Control carrier *****************************************/

/* Digital outputs (TPS4H160), high = on */

#define GPIO_PMC_DOUT(port, pin) (GPIO_OUTPUT | GPIO_PUSHPULL |       \
                                  GPIO_SPEED_2MHz | GPIO_OUTPUT_CLEAR | \
                                  (port) | (pin))

#define GPIO_PMC_DOUT0     GPIO_PMC_DOUT(GPIO_PORTI, GPIO_PIN6)
#define GPIO_PMC_DOUT1     GPIO_PMC_DOUT(GPIO_PORTH, GPIO_PIN9)
#define GPIO_PMC_DOUT2     GPIO_PMC_DOUT(GPIO_PORTJ, GPIO_PIN9)
#define GPIO_PMC_DOUT3     GPIO_PMC_DOUT(GPIO_PORTE, GPIO_PIN2)
#define GPIO_PMC_DOUT4     GPIO_PMC_DOUT(GPIO_PORTI, GPIO_PIN3)
#define GPIO_PMC_DOUT5     GPIO_PMC_DOUT(GPIO_PORTI, GPIO_PIN2)
#define GPIO_PMC_DOUT6     GPIO_PMC_DOUT(GPIO_PORTD, GPIO_PIN3)
#define GPIO_PMC_DOUT7     GPIO_PMC_DOUT(GPIO_PORTA, GPIO_PIN14) /* SWCLK */

/* TPS4H160 thermal fault mode, high = latch off, low = auto-retry */

#define GPIO_PMC_DOUT_LATCH   GPIO_PMC_DOUT(GPIO_PORTB, GPIO_PIN2)
#define GPIO_PMC_PDOUT_LATCH  GPIO_PMC_DOUT(GPIO_PORTH, GPIO_PIN14)

/* TCA6424A interrupts, active low, open-drain */

#define GPIO_PMC_DIN_INT   (GPIO_INPUT | GPIO_PULLUP | GPIO_EXTI | \
                            GPIO_PORTB | GPIO_PIN4)
#define GPIO_PMC_PDIO_INT  (GPIO_INPUT | GPIO_PULLUP | GPIO_EXTI | \
                            GPIO_PORTI | GPIO_PIN5)

/* SP335 serial transceiver on UART4 */

#define GPIO_PMC_SP335(port, pin, set) (GPIO_OUTPUT | GPIO_PUSHPULL |     \
                                        GPIO_SPEED_2MHz | (port) | (pin) | \
                                        ((set) ? GPIO_OUTPUT_SET :        \
                                                 GPIO_OUTPUT_CLEAR))

#define GPIO_PMC_SP335_SHDN(on)   GPIO_PMC_SP335(GPIO_PORTG, GPIO_PIN9, on)
#define GPIO_PMC_SP335_485(on)    GPIO_PMC_SP335(GPIO_PORTA, GPIO_PIN10, on)
#define GPIO_PMC_SP335_HALF(on)   GPIO_PMC_SP335(GPIO_PORTA, GPIO_PIN9, on)
#define GPIO_PMC_SP335_TERM(on)   GPIO_PMC_SP335(GPIO_PORTI, GPIO_PIN14, on)
#define GPIO_PMC_SP335_TXTERM(on) GPIO_PMC_SP335(GPIO_PORTI, GPIO_PIN15, on)
#define GPIO_PMC_SP335_SLEW(on)   GPIO_PMC_SP335(GPIO_PORTG, GPIO_PIN14, on)
#define GPIO_PMC_SP335_DE(on)     GPIO_PMC_SP335(GPIO_PORTI, GPIO_PIN13, on)
#define GPIO_PMC_SP335_RE(on)     GPIO_PMC_SP335(GPIO_PORTI, GPIO_PIN10, on)

/* Temperature probes: MAX31855 (thermocouple) and MAX31865 (RTD) on SPI2,
 * one multiplexer connects the probe channel to one of them.  Only the RTD
 * converter is used.
 */

#define GPIO_PMC_OUT(port, pin)   (GPIO_OUTPUT | GPIO_PUSHPULL |        \
                                   GPIO_SPEED_2MHz | GPIO_OUTPUT_CLEAR | \
                                   (port) | (pin))
#define GPIO_PMC_CS(port, pin)    (GPIO_OUTPUT | GPIO_PUSHPULL |        \
                                   GPIO_SPEED_50MHz | GPIO_OUTPUT_SET |  \
                                   (port) | (pin))

#define GPIO_PMC_TC_CS            GPIO_PMC_CS(GPIO_PORTI, GPIO_PIN0)
#define GPIO_PMC_RTD_CS           GPIO_PMC_CS(GPIO_PORTA, GPIO_PIN6)
#define GPIO_PMC_TEMP_RTD         GPIO_PMC_OUT(GPIO_PORTC, GPIO_PIN15)
#define GPIO_PMC_TEMP_CH0         GPIO_PMC_OUT(GPIO_PORTD, GPIO_PIN6)
#define GPIO_PMC_TEMP_CH1         GPIO_PMC_OUT(GPIO_PORTI, GPIO_PIN4)
#define GPIO_PMC_TEMP_CH2         GPIO_PMC_OUT(GPIO_PORTG, GPIO_PIN10)

#define PMC_TEMP_NCHANNELS        3       /* SPIDEV_TEMPERATURE(0-2) */

/* Analog input mode switches (TS12A44514): IN1-IN4 of each channel.
 * 0-10 V = 1101, 4-20 mA = 1010, NTC = 0011 (IN1..IN4).
 */

#define GPIO_PMC_AI(port, pin, set) (GPIO_OUTPUT | GPIO_PUSHPULL |       \
                                     GPIO_SPEED_2MHz | (port) | (pin) |  \
                                     ((set) ? GPIO_OUTPUT_SET :          \
                                              GPIO_OUTPUT_CLEAR))

#define PMC_AI_0_10V   0xd
#define PMC_AI_4_20MA  0xa
#define PMC_AI_NTC     0x3

/* CAN transceiver (TJA1049) standby, high = standby.  PA13 is SWDIO. */

#define GPIO_PMC_CAN_STB          GPIO_PMC_OUT(GPIO_PORTA, GPIO_PIN13)

/* I2C devices */

#define PMC_TCA6424_I2CBUS     3
#define PMC_TCA6424_FREQUENCY  400000
#define PMC_TCA6424_PDIO_ADDR  0x22  /* Programmable DIO */
#define PMC_TCA6424_DIN_ADDR   0x23  /* Digital inputs */

#define PMC_PCF8563_I2CBUS     1

#endif /* CONFIG_PORTENTAH7_MACHINE_CONTROL */

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_bringup
 *
 * Description:
 *   Perform architecture-specific initialization
 *
 *   CONFIG_BOARD_LATE_INITIALIZE=y :
 *     Called from board_late_initialize().
 *
 ****************************************************************************/

int stm32_bringup(void);

/****************************************************************************
 * Name: stm32_wlan_initialize
 *
 * Description:
 *   Initialize the Murata 1DX WLAN on SDMMC1.
 *
 ****************************************************************************/

#ifdef CONFIG_IEEE80211_BROADCOM_FULLMAC_SDIO
int stm32_wlan_initialize(void);
#endif

/****************************************************************************
 * Name: stm32_mx25_initialize
 *
 * Description:
 *   Register the QSPI NOR flash as an MTD device.
 *
 ****************************************************************************/

#if defined(CONFIG_STM32_QSPI) && defined(CONFIG_MTD_MX25RXX)
int stm32_mx25_initialize(void);
#endif

/****************************************************************************
 * Name: stm32_battery_initialize
 *
 * Description:
 *   Register the PF1550 charger and the MAX17262 fuel gauge.
 *
 ****************************************************************************/

#if defined(CONFIG_STM32_I2C1) && \
    (defined(CONFIG_MAX1726X) || defined(CONFIG_PF1550))
int stm32_battery_initialize(void);
#endif

/****************************************************************************
 * Name: stm32_atecc608_initialize
 *
 * Description:
 *   Register the ATECC608 secure element.
 *
 ****************************************************************************/

#if defined(CONFIG_STM32_I2C1) && defined(CONFIG_DEV_ATECC608)
int stm32_atecc608_initialize(void);
#endif

/****************************************************************************
 * Name: stm32_bluetooth_initialize
 *
 * Description:
 *   Power on the Murata 1DX Bluetooth and register the HCI UART.
 *
 ****************************************************************************/

#ifdef CONFIG_BLUETOOTH_BCM4343X
int stm32_bluetooth_initialize(void);
#endif

/****************************************************************************
 * Name: stm32_gpio_initialize
 *
 * Description:
 *   Register the Machine Control digital outputs as GPIO devices.
 *
 ****************************************************************************/

#if defined(CONFIG_DEV_GPIO) && defined(CONFIG_PORTENTAH7_MACHINE_CONTROL)
int stm32_gpio_initialize(void);
#endif

/****************************************************************************
 * Name: stm32_tca64xx_initialize
 *
 * Description:
 *   Register the Machine Control I/O expander pins as GPIO devices.
 *
 ****************************************************************************/

#if defined(CONFIG_PORTENTAH7_MACHINE_CONTROL) && \
    defined(CONFIG_IOEXPANDER_TCA64XX) && defined(CONFIG_GPIO_LOWER_HALF)
int stm32_tca64xx_initialize(void);
#endif

/****************************************************************************
 * Name: stm32_pcf8563_initialize
 *
 * Description:
 *   Bind the Machine Control PCF8563 as the system RTC.
 *
 ****************************************************************************/

#if defined(CONFIG_PORTENTAH7_MACHINE_CONTROL) && defined(CONFIG_RTC_PCF8563)
int stm32_pcf8563_initialize(void);
#endif

/****************************************************************************
 * Name: stm32_spidev_initialize
 *
 * Description:
 *   Configure the SPI chip select pins.
 *
 ****************************************************************************/

#ifdef CONFIG_STM32_SPI
void stm32_spidev_initialize(void);
#endif

/****************************************************************************
 * Name: stm32_adc_setup
 *
 * Description:
 *   Register the Machine Control analog inputs.
 *
 ****************************************************************************/

#ifdef CONFIG_ADC
int stm32_adc_setup(void);
#endif

/****************************************************************************
 * Name: stm32_can_setup
 *
 * Description:
 *   Initialize FDCAN port and register it as /dev/can<port - 1>
 *
 ****************************************************************************/

#ifdef CONFIG_STM32_FDCAN_CHARDRIVER
int stm32_can_setup(uint8_t port);
#endif

/****************************************************************************
 * Name: stm32_qencoder_initialize
 *
 * Description:
 *   Register the Machine Control encoders as /dev/qe0 and /dev/qe1.
 *
 ****************************************************************************/

#if defined(CONFIG_SENSORS_QENCODER) && \
    defined(CONFIG_PORTENTAH7_MACHINE_CONTROL)
int stm32_qencoder_initialize(void);
#endif

/****************************************************************************
 * Name: stm32_pwm_setup
 *
 * Description:
 *   Register the Machine Control analog outputs.
 *
 ****************************************************************************/

#ifdef CONFIG_PWM
int stm32_pwm_setup(void);
#endif

/****************************************************************************
 * Name: stm32_temp_initialize
 *
 * Description:
 *   Register the Machine Control temperature probe sensors.
 *
 ****************************************************************************/

#ifdef CONFIG_PORTENTAH7_PMC_TEMP_RTD
int stm32_temp_initialize(void);
#endif

/****************************************************************************
 * Name: stm32_temp_select
 *
 * Description:
 *   Select or deselect the converter for the temperature probe channel.
 *
 ****************************************************************************/

#ifdef CONFIG_PORTENTAH7_PMC_TEMP_RTD
void stm32_temp_select(int channel, bool selected);
#endif

#endif /* __BOARDS_ARM_STM32H7_PORTENTA_H7_SRC_PORTENTA_H7_H */
