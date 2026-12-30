/****************************************************************************
 * boards/risc-v/esp32p4/esp32p4-tab5/src/pxsd_p4_nuttx_platform.c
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
 * ESP32-P4 rev1.x / NuttX adaptation of pxsd_p4_host.c.
 *
 * Native mode is explicitly selected by CONFIG_PXSD_P4_NATIVE in the
 * Tab5 board Kconfig. SPI card host must be disabled, LDO4 powered on,
 * and the mount performed by tab5_native_sd.c after registration.
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#if defined(CONFIG_ARCH_CHIP_ESP32P4)
#  include <errno.h>
#  include <stdint.h>
#  include <stdbool.h>
#  include <stddef.h>
#  include <time.h>
#  include <unistd.h>
#  include <string.h>
#  include <syslog.h>
#  include <nuttx/arch.h>
#  include <nuttx/irq.h>
#  include <nuttx/kmalloc.h>
#  include <nuttx/mutex.h>
#  include <nuttx/fs/fs.h>
#  include "espressif/esp_gpio.h"
#  include <arch/chip/gpio_sig_map.h>
extern int ets_printf(const char *fmt, ...);

/* Normal boot is quiet. Enable only for development builds. */
#  ifndef PXSD_BOOT_VERBOSE
#    define PXSD_BOOT_VERBOSE 0
#  endif
#  define PXSD_TRACE(...)     \
    do                             \
      {                            \
        if (PXSD_BOOT_VERBOSE)     \
          ets_printf(__VA_ARGS__); \
      }                            \
    while (0)

#  include "esp_cache.h"
#  include "hal/ldo_ll.h"
#  include "esp_memory_utils.h"
#  include "esp_clk_tree.h"
#  include "esp_private/esp_clk_tree_common.h"
#  include "soc/clk_tree_defs.h"
#  include "soc/io_mux_reg.h"
#  include "soc/gpio_reg.h"
#  include "pxsd_p4_host.h"

/* ESP-IDF 5.5.4 ESP32-P4 HW_VER1 register header definitions, abbreviated.
 * HP_SYS_CLKRST: base 0x500E6000, LP_CLKRST: base 0x50111000.
 * P4 rev >=3 has a different clock domain and MUST NOT use this port.
 */
#  define HP_SYS_SOC_CLK_CTRL1 UINT32_C(0x500E6018)
#  define HP_SYS_PERI_CLK_CTRL01 UINT32_C(0x500E6034)
#  define HP_SYS_PERI_CLK_CTRL02 UINT32_C(0x500E6038)
#  define LP_HP_SDMMC_EMAC_RST UINT32_C(0x5011104c)
#  define SDMMC_CLK_GATE_MASK (UINT32_C(1) << 14)
/* HW_VER1 HP_SYSTEM GPIO16..47 hold control. Restrict to SD pins. */
#  define PXSD_PAD_HOLD_REG UINT32_C(0x500e5074)
#  define PXSD_PAD_HOLD_MASK (UINT32_C(0x3f) << 23)
#  define PXSD_OEN_SEL (UINT32_C(1) << 10)
#  define PXSD_OUT_INV (UINT32_C(1) << 9)
#  define PXSD_OEN_INV (UINT32_C(1) << 11)
#  define SDIO_LS_SRC_SEL_MASK (UINT32_C(1) << 23)
#  define SDIO_LS_CLK_EN_MASK (UINT32_C(1) << 24)
#  define SDIO_EDGE_H_SHIFT 13u
#  define SDIO_EDGE_N_SHIFT 17u
#  define SDIO_EDGE_L_SHIFT 9u
#  define SDIO_EDGE_CFG_UPDATE (UINT32_C(1) << 8)
#  define SDIO_RST_MASK (UINT32_C(1) << 28)
#  define SDIO_LS_SLF_CLK_EN_MASK (UINT32_C(1) << 27)
#  define SDIO_LS_DRV_CLK_EN_MASK (UINT32_C(1) << 28)
#  define SDIO_LS_SAM_CLK_EN_MASK (UINT32_C(1) << 29)
#  define SDIO_DRV_PHASE_SHIFT 23u
#  define SDIO_SAM_PHASE_SHIFT 25u
#  define SDIO_SLF_PHASE_SHIFT 21u

struct pxsd_nuttx_s
{
  mutex_t lock;
  struct pxsd_p4_host_s hw;
  struct pxsd_transport_s transport;
  bool registered;
};
static struct pxsd_nuttx_s g_pxsd;
static bool g_lock_initialized;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: p4_get
 *
 * Description:
 *   Read one memory-mapped controller register.
 *
 * Input Parameters:
 *   arg - Callback context
 *   addr - Register address
 *
 * Returned Value:
 *   Register value.
 ****************************************************************************/

static uint32_t p4_get(void *arg, uintptr_t addr)
{
  (void)arg;
  return *(volatile uint32_t *)addr;
}

/****************************************************************************
 * Name: p4_put
 *
 * Description:
 *   Write one memory-mapped controller register.
 *
 * Input Parameters:
 *   arg - Callback context
 *   addr - Register address
 *   v - Register value
 *
 * Returned Value:
 *   None.
 ****************************************************************************/

static void p4_put(void *arg, uintptr_t addr, uint32_t v)
{
  (void)arg;
  *(volatile uint32_t *)addr = v;
}

/****************************************************************************
 * Name: p4_time
 *
 * Description:
 *   Read monotonic time for command deadlines.
 *
 * Input Parameters:
 *   arg - Callback context
 *
 * Returned Value:
 *   Microseconds or zero on failure.
 ****************************************************************************/

static uint64_t p4_time(void *arg)
{
  struct timespec ts;

  (void)arg;
  if (clock_gettime(CLOCK_MONOTONIC, &ts) < 0)
    {
      return 0;
    }

  return (uint64_t)ts.tv_sec * UINT64_C(1000000) +
         (uint64_t)ts.tv_nsec / 1000u;
}

/****************************************************************************
 * Name: p4_delay
 *
 * Description:
 *   Delay the calling thread during controller setup or polling.
 *
 * Input Parameters:
 *   arg - Callback context
 *   us - Interval in microseconds
 *
 * Returned Value:
 *   None.
 ****************************************************************************/

static void p4_delay(void *arg, unsigned int us)
{
  (void)arg;
  if (us < 10000u)
    {
      up_udelay(us);
      return;
    }

  /* Boot runs in a schedulable thread. Sleep for protocol/power waits;
   * complete any remaining time if interrupted.
   */

  uint64_t begin = p4_time(NULL);

  if (!begin)
    {
      up_udelay(us);
      return;
    }

  unsigned remain = us;

  while (remain)
    {
      unsigned slice = remain > 100000u ? 100000u : remain;
      int rc = usleep(slice);

      if (rc < 0 && errno != EINTR)
        {
          up_udelay(slice);
        }

      uint64_t now = p4_time(NULL);

      if (now <= begin)
        {
          up_udelay(remain);
          break;
        }

      if (now - begin >= us)
        {
          break;
        }

      remain = us - (unsigned)(now - begin);
    }
}

/****************************************************************************
 * Name: p4_setbits
 *
 * Description:
 *   Apply a masked read-modify-write to a platform register.
 *
 * Input Parameters:
 *   a - Register address
 *   set - Bits to set
 *   clear - Bits to clear
 *
 * Returned Value:
 *   None.
 ****************************************************************************/

static void p4_setbits(uintptr_t a, uint32_t set, uint32_t clear)
{
  irqstate_t f = enter_critical_section();
  uint32_t v = p4_get(NULL, a);

  p4_put(NULL, a, (v & ~clear) | set);
  leave_critical_section(f);
}

/* Only SD pins: no global hold or sleep policy changes. */

/****************************************************************************
 * Name: p4_release_sd_hold
 *
 * Description:
 *   Release the pad hold bits for the six SD pins.
 *
 * Input Parameters:
 *   None.
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EIO, -ENOTSUP.
 ****************************************************************************/

static int p4_release_sd_hold(void)
{
#  ifndef CONFIG_ESP32P4_SELECTS_REV_LESS_V3
  return -ENOTSUP;
#  else
  uint32_t old = p4_get(NULL, PXSD_PAD_HOLD_REG);

  p4_setbits(PXSD_PAD_HOLD_REG, 0, PXSD_PAD_HOLD_MASK);
  uint32_t now = p4_get(NULL, PXSD_PAD_HOLD_REG);

  PXSD_TRACE(
      "[NATIVE SD R1 FIX4] SD_PAD_HOLD before=%08x after=%08x mask=%08x\n",
      old, now, PXSD_PAD_HOLD_MASK);
  if (now & PXSD_PAD_HOLD_MASK)
    {
      PXSD_TRACE(
          "[NATIVE SD R1 FIX11] SD_PAD_HOLD_FAIL before=%08x after=%08x\n",
          old, now);
      return -EIO;
    }

  return 0;
#  endif
}

/****************************************************************************
 * Name: p4_root_div
 *
 * Description:
 *   Configure the controller clock divider.
 *
 * Input Parameters:
 *   arg - Callback context
 *   div - Clock divider
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EINVAL.
 ****************************************************************************/

static int p4_root_div(void *arg, unsigned div)
{
  uint32_t val;

  (void)arg;
  if (div != 2u && div != 8u && div != 10u)
    {
      return -EINVAL;
    }

  irqstate_t f = enter_critical_section();

  val = p4_get(NULL, HP_SYS_PERI_CLK_CTRL02);
  val &= ~((15u << SDIO_EDGE_H_SHIFT) | (15u << SDIO_EDGE_N_SHIFT) |
           (15u << SDIO_EDGE_L_SHIFT) | SDIO_EDGE_CFG_UPDATE);
  val |= (((div / 2u) - 1u) << SDIO_EDGE_H_SHIFT) |
         ((div - 1u) << SDIO_EDGE_N_SHIFT) |
         ((div - 1u) << SDIO_EDGE_L_SHIFT);

  /* Stage divider fields before raising the update strobe. */

  p4_put(NULL, HP_SYS_PERI_CLK_CTRL02, val);
  p4_put(NULL, HP_SYS_PERI_CLK_CTRL02, val | SDIO_EDGE_CFG_UPDATE);
  p4_put(NULL, HP_SYS_PERI_CLK_CTRL02, val);

  /* Explicitly select PLL160M; enable SDIO LS source. */

  p4_setbits(HP_SYS_PERI_CLK_CTRL01, SDIO_LS_CLK_EN_MASK,
             SDIO_LS_SRC_SEL_MASK);
  /* ESP-IDF 5.5.4 P4 SDMMC LL init_phase_delay(): the SDIO
   * drive, sample and slave clocks must actually run. Merely
   * enabling the 160 MHz clock source is insufficient.
   * CLK uses drive phase 1; CMD/DAT sampling uses phase 0.
   */

  {
    uint32_t ph = p4_get(NULL, HP_SYS_PERI_CLK_CTRL02);

    ph &= ~((3u << SDIO_DRV_PHASE_SHIFT) | (3u << SDIO_SAM_PHASE_SHIFT) |
            (3u << SDIO_SLF_PHASE_SHIFT) | SDIO_EDGE_CFG_UPDATE);
    ph |= SDIO_LS_DRV_CLK_EN_MASK | SDIO_LS_SAM_CLK_EN_MASK |
          SDIO_LS_SLF_CLK_EN_MASK | (1u << SDIO_DRV_PHASE_SHIFT);
    p4_put(NULL, HP_SYS_PERI_CLK_CTRL02, ph);
    p4_put(NULL, HP_SYS_PERI_CLK_CTRL02, ph | SDIO_EDGE_CFG_UPDATE);
    p4_put(NULL, HP_SYS_PERI_CLK_CTRL02, ph);
  }

  leave_critical_section(f);
  up_udelay(10);
  return 0;
}

/* Tab5 SD power is acquired by board bring-up before this backend runs.
 * Do not acquire a second reference or override the regulator's voltage.
 * VO4 corresponds to LL unit 3 and PMU external LDO register bank 4.
 * Board bring-up has already waited 30 ms after power-on. The temporary
 * inrush limiter, if still active, can now be released for native SD.
 * Restore its entry setting on native failure / shutdown before SPI reuse.
 */

static bool g_native_limit_changed;

/****************************************************************************
 * Name: p4_native_power_ready
 *
 * Description:
 *   Verify the SD rail state and record its limiter setting.
 *
 * Input Parameters:
 *   None.
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EIO.
 ****************************************************************************/

static int p4_native_power_ready(void)
{
  unsigned rail = PMU.ext_ldo[4].pmu_ext_ldo.tieh;
  unsigned owner = PMU.ext_ldo[4].pmu_ext_ldo.force_tieh_sel;
  unsigned select = PMU.ext_ldo[4].pmu_ext_ldo.tieh_sel;
  unsigned enabled = PMU.ext_ldo[4].pmu_ext_ldo.xpd;
  unsigned ripple = PMU.ext_ldo[4].pmu_ext_ldo_ana.en_vdet;
  unsigned limited = PMU.ext_ldo[4].pmu_ext_ldo_ana.en_cur_lim;

  PXSD_TRACE("[NATIVE SD R1] LDO4_CONFIG rail=%u sw=%u sel=%u on=%u "
                  "ripple=%u inrush=%u\n",
                  rail, owner, select, enabled, ripple, limited);

  /* This is a register check, not a measurement of the physical rail. */

  if (!rail || !owner || select != 0u || !enabled || !ripple)
    {
      PXSD_TRACE("[NATIVE SD R1 FIX11] LDO4_CONFIG_FAIL rail=%u sw=%u "
                 "sel=%u on=%u ripple=%u inrush=%u\n",
                 rail, owner, select, enabled, ripple, limited);
      return -EIO;
    }

  if (limited)
    {
      g_native_limit_changed = true;
      ldo_ll_enable_current_limit(3, false);
      up_udelay(100u);
      if (PMU.ext_ldo[4].pmu_ext_ldo_ana.en_cur_lim)
        {
          return -EIO;
        }
    }

  PXSD_TRACE("[NATIVE SD R1] LDO4_NATIVE_READY inrush=%u changed=%u\n",
                  (unsigned)PMU.ext_ldo[4].pmu_ext_ldo_ana.en_cur_lim,
                  (unsigned)g_native_limit_changed);
  return 0;
}

/****************************************************************************
 * Name: p4_native_power_restore
 *
 * Description:
 *   Restore the original limiter setting if it was changed.
 *
 * Input Parameters:
 *   None.
 *
 * Returned Value:
 *   None.
 ****************************************************************************/

static void p4_native_power_restore(void)
{
  if (g_native_limit_changed)
    {
      ldo_ll_enable_current_limit(3, true);
      g_native_limit_changed = false;
      PXSD_TRACE("[NATIVE SD R1] LDO4_INRUSH_RESTORED\n");
    }
}

/****************************************************************************
 * Name: p4_prepare
 *
 * Description:
 *   Check ownership and initialize clocks for the pre-v3 controller.
 *
 * Input Parameters:
 *   arg - Callback context
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EBUSY, -EIO, -ENODEV, -ENOTSUP.
 ****************************************************************************/

static int p4_prepare(void *arg)
{
  int ret;

  (void)arg;

  /* The native host requires exclusive access to slot 0. */
#  ifndef CONFIG_ESP32P4_SELECTS_REV_LESS_V3
  return -ENOTSUP; /* register map is verified for rev1.x only */
#  endif
/* SPI may be compiled but must remain uninitialized until fallback.
 * Both host drivers never own GPIO39..44 at the same time.
 */
#  if defined(CONFIG_MMCSD_SPI) && !defined(CONFIG_PXSD_P4_SPI_FALLBACK)
  return -EBUSY;
#  endif
  /* Intentionally require the board to have enabled SD card power first.
   * In R5 the power driver is compiled only in SPI mode; integration should
   * add board power code before installing this driver.
   */
#  ifndef CONFIG_PXSD_P4_NATIVE
  return -ENODEV;
#  endif
  /* R12 waited two seconds before host setup. The board already owns
   * LDO4; this is an added stabilization wait, not a second acquire.
   */

  p4_delay(NULL, 2000000u);
  ret = p4_native_power_ready();
  if (ret < 0)
    {
      return ret;
    }

  PXSD_TRACE("[NATIVE SD R1 FIX3] POWER_SETTLED\n");

  /* Acquire the PLL source before the internal controller reset. */

  /* SDMMC peripheral bus clock, then reset (ESP-IDF 5.5.4 P4 v1.x) */

  p4_setbits(HP_SYS_SOC_CLK_CTRL1, SDMMC_CLK_GATE_MASK, 0);
  irqstate_t reset_flags = enter_critical_section();

  p4_setbits(LP_HP_SDMMC_EMAC_RST, SDIO_RST_MASK, 0);
  p4_setbits(LP_HP_SDMMC_EMAC_RST, 0, SDIO_RST_MASK);
  leave_critical_section(reset_flags);
  /* IDF resets the peripheral register bank before configuring its root
   * clock.
   */

  if (esp_clk_tree_enable_src((soc_module_clk_t)SDMMC_CLK_SRC_DEFAULT,
                              true) != ESP_OK)
    {
      return -EIO;
    }

  ret = p4_root_div(NULL, 2u);
  if (ret < 0)
    {
      return ret;
    }

  return 0;
}

/****************************************************************************
 * Name: p4_configure_slot
 *
 * Description:
 *   Route the SD slot pins for identification.
 *
 * Input Parameters:
 *   arg - Callback context
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EIO.
 ****************************************************************************/

static int p4_configure_slot(void *arg)
{
  static const int pins[] =
  {
    43, 44, 39, 40, 41, 42
  };

  static const uintptr_t mux[] =
  {
    IO_MUX_GPIO43_REG, IO_MUX_GPIO44_REG,
                                   IO_MUX_GPIO39_REG, IO_MUX_GPIO40_REG,
                                   IO_MUX_GPIO41_REG, IO_MUX_GPIO42_REG
  };

  static const uintptr_t pad[] =
  {
    GPIO_PIN43_REG, GPIO_PIN44_REG,
                                   GPIO_PIN39_REG, GPIO_PIN40_REG,
                                   GPIO_PIN41_REG, GPIO_PIN42_REG
  };

  int ret;

  (void)arg;
  /* Native Slot0 uses fixed IO_MUX, not matrix CLK/CMD/DAT routing.
   * Set pad normal push-pull mode explicitly (no stale SPI open drain).
   * DAT3 stays GPIO high until card ACMD6 completes.
   */

  ret = p4_release_sd_hold();
  if (ret < 0)
    {
      return ret;
    }

  for (unsigned i = 0; i < 6; i++)
    {
      if (i == 5)
        {
          continue;
        }

      ret = esp_configgpio(pins[i],
                           INPUT_FUNCTION_1 | DRIVE_3 | (i ? PULLUP : 0));
      if (ret < 0)
        {
          return ret;
        }

      p4_setbits(pad[i], 0, 1u << 2);
      p4_setbits(mux[i], 0, SLP_SEL);
      uint32_t v = p4_get(NULL, mux[i]);
      uint32_t mask =
          MCU_SEL_M | FUN_IE | FUN_PU | FUN_PD | FUN_DRV_M | SLP_SEL;
      uint32_t expect = FUN_IE | (3u << FUN_DRV_S) | (i ? FUN_PU : 0u);

      if ((v & mask) != expect || (p4_get(NULL, pad[i]) & (1u << 2)))
        {
          PXSD_TRACE(
              "[NATIVE SD R1] PAD_CONTRACT_FAIL pin=%d mux=%08x pad=%08x\n",
              pins[i], v, p4_get(NULL, pad[i]));
          return -EIO;
        }
    }

  ret = esp_configgpio(42, INPUT | PULLUP | DRIVE_3);
  if (ret < 0)
    {
      return ret;
    }

  esp_gpiowrite(42, true);
  esp_gpio_matrix_out(42, SIG_GPIO_OUT_IDX, false, false);
  ret = esp_configgpio(42, INPUT | OUTPUT | PULLUP | DRIVE_3);
  if (ret < 0)
    {
      return ret;
    }

  p4_setbits(GPIO_PIN42_REG, 0, 1u << 2);
  p4_setbits(IO_MUX_GPIO42_REG, 0, SLP_SEL);
  /* DAT3 is the one pin still in GPIO-matrix mode: select software OE,
   * never rely on ROM matrix-out's side effects. GPIO_OUT=1 was preloaded.
   */

  p4_setbits(GPIO_FUNC42_OUT_SEL_CFG_REG, PXSD_OEN_SEL,
             PXSD_OUT_INV | PXSD_OEN_INV);
  uint32_t d3out = p4_get(NULL, GPIO_FUNC42_OUT_SEL_CFG_REG);

  if ((d3out & 0xfffu) != (SIG_GPIO_OUT_IDX | PXSD_OEN_SEL) ||
      !(p4_get(NULL, GPIO_ENABLE1_REG) & (1u << (42 - 32))) ||
      !(p4_get(NULL, GPIO_OUT1_REG) & (1u << (42 - 32))) ||
      !esp_gpioread(42))
    {
      return -EIO;
    }

  PXSD_TRACE(
      "[NATIVE SD R1 FIX4] DAT3_GPIO_HIGH outsel=%08x oe=%08x\n", d3out,
      p4_get(NULL, GPIO_ENABLE1_REG));
  /* Slot0 auxiliary inputs. SD_CARD_DETECT_N_1=126,
   * SD_CARD_INT_N_1=128, SD_CARD_WRITE_PRT_1=130. The socket has no
   * WP switch. Keep the synthetic WP input asserted in the RO build.
   */

  esp_gpio_matrix_in(0x3eu, 126u, false);
  esp_gpio_matrix_in(0x3fu, 128u, false);
#ifdef CONFIG_PXSD_P4_WRITE
  const uint32_t wp = 0x3eu;
#else
  const uint32_t wp = 0x3fu;
#endif

  esp_gpio_matrix_in(wp, 130u, false);
  if ((p4_get(NULL, GPIO_FUNC126_IN_SEL_CFG_REG) & 0xffu) != 0xbeu ||
      (p4_get(NULL, GPIO_FUNC128_IN_SEL_CFG_REG) & 0xffu) != 0xbfu ||
      (p4_get(NULL, GPIO_FUNC130_IN_SEL_CFG_REG) & 0xffu) != (0x80u | wp))
    {
      PXSD_TRACE("[NATIVE SD R1] AUX_CONTRACT_FAIL\n");
      return -EIO;
    }

  /* Revalidate the board-owned rail at the card-init boundary. Do not
   * rewrite a live rail voltage or claim a physical power cycle.
   */

  ret = p4_native_power_ready();
  if (ret < 0)
    {
      return ret;
    }

  PXSD_TRACE(
      "[NATIVE SD R1] SLOT_CONFIGURED CMD=%08x CLK=%08x AUX=PASS\n",
      p4_get(NULL, IO_MUX_GPIO44_REG), p4_get(NULL, IO_MUX_GPIO43_REG));
  return 0;
}

/* Called only after card-side ACMD6 and host CTYPE=4bit.
 * Keep this transition inside the native owner (SPI fallback does not use
 * it).
 */

/****************************************************************************
 * Name: p4_connect_dat3
 *
 * Description:
 *   Connect DAT3 after initialization.
 *
 * Input Parameters:
 *   arg - Callback context
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EIO.
 ****************************************************************************/

static int p4_connect_dat3(void *arg)
{
  (void)arg;

  /* Only after ACMD6: switch DAT3 from GPIO HIGH to peripheral OE. */

  int ret = esp_configgpio(42, INPUT_FUNCTION_1 | PULLUP | DRIVE_3);

  if (ret < 0)
    {
      return ret;
    }

  p4_setbits(GPIO_PIN42_REG, 0, 1u << 2);
  p4_setbits(IO_MUX_GPIO42_REG, 0, SLP_SEL);
  /* Native function owns OE. Clear the old GPIO-matrix override for hygiene
   * after selecting native IOMUX; this bit is not a native OE gate.
   */

  p4_setbits(GPIO_FUNC42_OUT_SEL_CFG_REG, 0,
             PXSD_OEN_SEL | PXSD_OEN_INV | PXSD_OUT_INV);
  uint32_t v = p4_get(NULL, IO_MUX_GPIO42_REG);

  if ((v & (MCU_SEL_M | FUN_IE | FUN_PU | FUN_PD | SLP_SEL)) !=
      (FUN_IE | FUN_PU))
    {
      return -EIO;
    }

  return 0;
}

/* R1 SRAM optimization freed 100 KiB in SRAM Low. Use distinct,
 * cache-line isolated slots, with no heap dependency. ELF verifies address.
 */

static uint8_t g_native_r1_dma[8384]
    __attribute__((section(".dram0.data"), aligned(64))) =
    {
      1
    };

static unsigned g_dma_slots;

/****************************************************************************
 * Name: p4_dma_alloc
 *
 * Description:
 *   Allocate one aligned slot from the internal DMA pool.
 *
 * Input Parameters:
 *   arg - Callback context
 *   align - Required alignment
 *   bytes - Region length in bytes
 *
 * Returned Value:
 *   Buffer address on success or NULL on failure.
 ****************************************************************************/

static void *p4_dma_alloc(void *arg, size_t align, size_t bytes)
{
  (void)arg;
  unsigned slot;
  unsigned offset;

  if (align != 64)
    {
      return NULL;
    }

  if (bytes == 128)
    {
      slot = 1;
      offset = 0;
    }
  else if (bytes == 64)
    {
      slot = 2;
      offset = 128;
    }
  else if (bytes >= 512 && bytes <= 8192)
    {
      slot = 4;
      offset = 192;
    }
  else
    {
      return NULL;
    }

  uint8_t *p = g_native_r1_dma + offset;

  if ((g_dma_slots & slot) || !esp_ptr_dma_capable(p) ||
      !esp_ptr_dma_capable(p + bytes - 1))
    {
      return NULL;
    }

  g_dma_slots |= slot;
  memset(p, 0, bytes);
  return p;
}

/****************************************************************************
 * Name: p4_dma_free
 *
 * Description:
 *   Release an internal DMA pool slot.
 *
 * Input Parameters:
 *   arg - Callback context
 *   buf - Transfer buffer
 *
 * Returned Value:
 *   None.
 ****************************************************************************/

static void p4_dma_free(void *arg, void *buf)
{
  (void)arg;
  if (buf == g_native_r1_dma)
    {
      g_dma_slots &= ~1u;
    }
  else if (buf == g_native_r1_dma + 128)
    {
      g_dma_slots &= ~2u;
    }
  else if (buf == g_native_r1_dma + 192)
    {
      g_dma_slots &= ~4u;
    }
}

/****************************************************************************
 * Name: p4_dma_ok
 *
 * Description:
 *   Validate both ends of the requested DMA region.
 *
 * Input Parameters:
 *   arg - Callback context
 *   ptr - Memory region
 *   n - Buffer length in bytes
 *
 * Returned Value:
 *   True if the check succeeds, otherwise false.
 ****************************************************************************/

static bool p4_dma_ok(void *arg, const void *ptr, size_t n)
{
  (void)arg;
  return ptr && n && (((uintptr_t)ptr & 63u) == 0u) &&
         (uintptr_t)ptr + n > (uintptr_t)ptr && esp_ptr_dma_capable(ptr) &&
         esp_ptr_dma_capable((const uint8_t *)ptr + n - 1u);
}

/* All native SD buffers occupy complete, isolated 64-byte lines.
 * ESP-IDF 5.5.4 esp_cache_msync rejects M2C with UNALIGNED, even
 * when the address and length actually are aligned. Do not request
 * partial-line handling in either direction. Never skip invalidation.
 */

/****************************************************************************
 * Name: p4_dma_to_device
 *
 * Description:
 *   Clean cache lines before handing storage to IDMAC.
 *
 * Input Parameters:
 *   arg - Callback context
 *   ptr - Memory region
 *   bytes - Region length in bytes
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EINVAL, -EIO, -ENOTSUP.
 ****************************************************************************/

static int p4_dma_to_device(void *arg, void *ptr, size_t bytes)
{
  (void)arg;
  if (!p4_dma_ok(NULL, ptr, bytes) || (bytes & 63u))
    {
      return -EINVAL;
    }
#  if SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE

  /* Only the isolated descriptor array: clean and invalidate. */

  uint32_t flags = ESP_CACHE_MSYNC_FLAG_DIR_C2M;

  if (ptr == g_native_r1_dma && bytes == 128)
    {
      flags |= ESP_CACHE_MSYNC_FLAG_INVALIDATE;
    }

  int err = esp_cache_msync(ptr, bytes, flags);

  if (err)
    {
      PXSD_TRACE("[NATIVE SD R1 FIX7] CACHE_C2M_FAIL addr=%08x bytes=%u "
                 "esp_err=%08x\n",
                 (unsigned)(uintptr_t)ptr, (unsigned)bytes, (unsigned)err);
    }

  return err == 0 ? 0 : -EIO;
#  else
  return -ENOTSUP;
#  endif
}

/****************************************************************************
 * Name: p4_dma_from_device
 *
 * Description:
 *   Synchronize completed DMA writes for the CPU.
 *
 * Input Parameters:
 *   arg - Callback context
 *   ptr - Memory region
 *   bytes - Region length in bytes
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EINVAL, -EIO, -ENOTSUP.
 ****************************************************************************/

static int p4_dma_from_device(void *arg, void *ptr, size_t bytes)
{
  (void)arg;
  if (!p4_dma_ok(NULL, ptr, bytes) || (bytes & 63u))
    {
      return -EINVAL;
    }
#  if SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE

  int err = esp_cache_msync(ptr, bytes, ESP_CACHE_MSYNC_FLAG_DIR_M2C);

  if (err)
    {
      PXSD_TRACE("[NATIVE SD R1 FIX7] CACHE_M2C_FAIL addr=%08x bytes=%u "
                 "esp_err=%08x\n",
                 (unsigned)(uintptr_t)ptr, (unsigned)bytes, (unsigned)err);
      return -EIO;
    }

  /* Once per boot; never log each filesystem read. */

  static bool reported;

  if (!reported)
    {
      reported = true;
      PXSD_TRACE(
          "[NATIVE SD R1 FIX7] CACHE_M2C_ALIGNED_PASS addr=%08x bytes=%u\n",
          (unsigned)(uintptr_t)ptr, (unsigned)bytes);
    }

  return 0;
#  else
  return -ENOTSUP;
#  endif
}

/* ESP32-P4 rev1.3 datasheet, HP L2MEM address mapping:
 * 0x4ff00000..0x4ffbffff cached, 0x8ff00000..0x8ffbffff direct.
 * Never use this alias for DMA bus addresses or the payload.
 */

/****************************************************************************
 * Name: p4_desc_cpu_view
 *
 * Description:
 *   Resolve the direct CPU mapping for the descriptor region.
 *
 * Input Parameters:
 *   arg - Callback context
 *   ptr - Memory region
 *   bytes - Region length in bytes
 *
 * Returned Value:
 *   Buffer address on success or NULL on failure.
 ****************************************************************************/

static volatile void *p4_desc_cpu_view(void *arg, void *ptr, size_t bytes)
{
  uintptr_t addr = (uintptr_t)ptr;

  (void)arg;
  if (ptr != g_native_r1_dma || bytes != 128 || addr < 0x4ff00000u ||
      addr > 0x4ffc0000u - 128u || (addr & 63u) != 0)
    {
      return NULL;
    }

  return (volatile void *)(addr + 0x40000000u);
}

/****************************************************************************
 * Name: p4_lock
 *
 * Description:
 *   Lock the board controller context.
 *
 * Input Parameters:
 *   arg - Callback context
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure.
 ****************************************************************************/

static int p4_lock(void *arg)
{
  struct pxsd_nuttx_s *p = arg;

  return nxmutex_lock(&p->lock);
}

/****************************************************************************
 * Name: p4_unlock
 *
 * Description:
 *   Unlock the board controller context.
 *
 * Input Parameters:
 *   arg - Callback context
 *
 * Returned Value:
 *   None.
 ****************************************************************************/

static void p4_unlock(void *arg)
{
  struct pxsd_nuttx_s *p = arg;

  (void)nxmutex_unlock(&p->lock);
}

/* Native bring-up is serialized before any SPI SD initialization.
 * SPI fallback may be compiled but must not own the pins until native
 * shutdown and the existing board fallback sequence have completed.
 * The LDO cycle does not prove physical microSD VDD removal.
 */

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pxsd_p4_nuttx_register_isolated
 *
 * Description:
 *   Attach the card before registering the block driver.
 *
 * Input Parameters:
 *   None.
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EINVAL.
 ****************************************************************************/

int pxsd_p4_nuttx_register_isolated(void)
{
  struct pxsd_p4_platform_s ops =
  {
    .reg_read = p4_get,
    .reg_write = p4_put,
    .time_us = p4_time,
    .delay_us = p4_delay,
    .prepare_p4_slot0 = p4_prepare,
    .configure_slot0 = p4_configure_slot,
    .set_root_divider = p4_root_div,
    .connect_dat3_native = p4_connect_dat3,
    .dma_alloc = p4_dma_alloc,
    .dma_free = p4_dma_free,
    .dma_capable = p4_dma_ok,
    .dma_sync_for_device = p4_dma_to_device,
    .dma_sync_from_device = p4_dma_from_device,
    .desc_cpu_view = p4_desc_cpu_view,
    .lock = p4_lock,
    .unlock = p4_unlock,
  };

  int ret;

  if (g_pxsd.registered || g_pxsd.hw.fault_locked)
    {
      return -EBUSY;
    }

  if (!g_lock_initialized)
    {
      ret = nxmutex_init(&g_pxsd.lock);
      if (ret < 0)
        {
          return ret;
        }

      g_lock_initialized = true;
    }

  ret = pxsd_p4_host_start(&g_pxsd.hw, &ops, &g_pxsd);
  if (ret == -ETIMEDOUT && !g_pxsd.hw.active &&
      !g_pxsd.hw.fault_locked)
    {
      /* One offline restart before any slot or user I/O exists. */

      p4_native_power_restore();
      ret = pxsd_p4_host_start(&g_pxsd.hw, &ops, &g_pxsd);
    }

  if (ret < 0)
    {
      if (!g_pxsd.hw.fault_locked)
        {
          p4_native_power_restore();
        }

      return ret;
    }

  /* The upper half can retain the slot even after a probe failure. */

  g_pxsd.registered = true;
  return tab5_sdio_register(&g_pxsd.hw, &g_pxsd.transport);
}

/****************************************************************************
 * Name: pxsd_p4_nuttx_shutdown_isolated
 *
 * Description:
 *   Keep the host powered while the upper half may own the slot.
 ****************************************************************************/

int pxsd_p4_nuttx_shutdown_isolated(void)
{
  return g_pxsd.registered || g_pxsd.hw.fault_locked ? -EBUSY : 0;
}

/* Release native IOMUX, output enables and pull-ups before LDO4 power-off.
 * After the rail is restored, esp_spibus_initialize(SPI3) configures all
 * SPI pins from the established R5 board Kconfig pin settings.
 */

/****************************************************************************
 * Name: pxsd_p4_nuttx_tristate_pins
 *
 * Description:
 *   Return the SD pins to the input state.
 *
 * Input Parameters:
 *   None.
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure.
 ****************************************************************************/

int pxsd_p4_nuttx_tristate_pins(void)
{
  static const int pins[] =
  {
    43, 44, 39, 40, 41, 42
  };

  size_t i;
  int ret;
  static const uintptr_t mux[] =
  {
    IO_MUX_GPIO43_REG, IO_MUX_GPIO44_REG,
                                   IO_MUX_GPIO39_REG, IO_MUX_GPIO40_REG,
                                   IO_MUX_GPIO41_REG, IO_MUX_GPIO42_REG
  };

  for (i = 0; i < sizeof(pins) / sizeof(pins[0]); i++)
    {
      ret = esp_configgpio(pins[i], INPUT);
      if (ret < 0)
        {
          return ret;
        }

      p4_setbits(mux[i], 0, SLP_SEL);
    }

  /* Preconfigure the input-only state before releasing any held pad. */

  return p4_release_sd_hold();
}

#endif /* CONFIG_ARCH_CHIP_ESP32P4 */
