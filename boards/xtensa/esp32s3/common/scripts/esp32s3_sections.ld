/****************************************************************************
 * boards/xtensa/esp32s3/common/scripts/esp32s3_sections.ld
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

#include <nuttx/config.h>

/* A kernel build archives the architecture objects into libkarch.a rather
 * than libarch.a, so the placement rules below have to name the right one.
 * Getting this wrong is silent and fatal: the octal-flash bring-up functions
 * stay in mapped flash and are called while that mapping is being
 * reconfigured.
 */

#ifdef CONFIG_BUILD_KERNEL
#  define ARCHLIB *libkarch.a
#else
#  define ARCHLIB *libarch.a
#endif

/* Default entry point: */

ENTRY(__start);

_diram_i_start = 0x40378000;

SECTIONS
{
#ifdef CONFIG_ESP32S3_APP_FORMAT_MCUBOOT
  .metadata :
  {
    /* The following metadata refers to the to MCUboot's struct
     * esp_image_load_header defined at the following commit:
     * https://github.com/mcu-tools/mcuboot/blob/cd22b693da426826e0255f8ee5b18d7360d9bc8f/boot/espressif/hal/include/esp_mcuboot_image.h
     */

    /* Magic for load header */

    LONG(0xace637d3)

    /* Application entry point address */

    KEEP(*(.entry_addr))

    /* IRAM metadata:
     * - Destination address (VMA) for IRAM region
     * - Flash offset (LMA) for start of IRAM region
     * - Size of IRAM region
     */

    LONG(ADDR(.iram0.vectors))
    LONG(LOADADDR(.iram0.vectors))
    LONG(LOADADDR(.iram0.text) + SIZEOF(.iram0.text) - LOADADDR(.iram0.vectors))

    /* DRAM metadata:
     * - Destination address (VMA) for DRAM region
     * - Flash offset (LMA) for start of DRAM region
     * - Size of DRAM region
     */

    LONG(ADDR(.dram0.data))
    LONG(LOADADDR(.dram0.data))
    LONG(SIZEOF(.dram0.data))

    /* RTC_IRAM metadata:
     * - Destination address (VMA) for RTC_IRAM region
     * - Flash offset (LMA) for start of RTC_IRAM region
     * - Size of RTC_IRAM region
     */

    LONG(ADDR(.rtc.text))
    LONG(LOADADDR(.rtc.text))
    LONG(SIZEOF(.rtc.text))

    /* RTC_DRAM metadata:
     * - Destination address (VMA) for RTC_DRAM region
     * - Flash offset (LMA) for start of RTC_DRAM region
     * - Size of RTC_DRAM region
     */

    LONG(ADDR(.rtc.data))
    LONG(LOADADDR(.rtc.data))
    LONG(SIZEOF(.rtc.data))

    /* IROM metadata:
     * - Destination address (VMA) for IROM region
     * - Flash offset (LMA) for start of IROM region
     * - Size of IROM region
     */

    LONG(ADDR(.flash.text))
    LONG(LOADADDR(.flash.text))
    LONG(SIZEOF(.flash.text))

    /* DROM metadata:
     * - Destination address (VMA) for DROM region
     * - Flash offset (LMA) for start of DROM region
     * - Size of DROM region
     */

    LONG(ADDR(.flash.rodata))
    LONG(LOADADDR(.flash.rodata))
    LONG(LOADADDR(.flash.rodata) + SIZEOF(.flash.rodata) - LOADADDR(.flash.rodata))
  } >metadata
#endif /* CONFIG_ESP32S3_APP_FORMAT_MCUBOOT */

  /* Send .iram0 code to iram */

  .iram0.vectors : ALIGN(4)
  {
    _iram_start = ABSOLUTE(.);

    /* Vectors go to IRAM. */

    _init_start = ABSOLUTE(.);

    /* Vectors according to builds/RF-2015.2-win32/esp108_v1_2_s5_512int_2/config.html */

    . = 0x0;
    KEEP (*(.window_vectors.text));
    . = 0x180;
    KEEP (*(.xtensa_level2_vector.text));
    . = 0x1c0;
    KEEP (*(.xtensa_level3_vector.text));
    . = 0x200;
    KEEP (*(.xtensa_level4_vector.text));
    . = 0x240;
    KEEP (*(.xtensa_level5_vector.text));
    . = 0x280;
    KEEP (*(.debug_exception_vector.text));
    . = 0x2c0;
    KEEP (*(.nmi_vector.text));
    . = 0x300;
    KEEP (*(.kernel_exception_vector.text));
    . = 0x340;
    KEEP (*(.user_exception_vector.text));
    . = 0x3c0;
    KEEP (*(.double_exception_vector.text));
    . = 0x400;
    *(.*_vector.literal)

    . = ALIGN(16);

    *(.entry.text)
    *(.init.literal)
    *(.init)
    _init_end = ABSOLUTE(.);
  } >iram0_0_seg AT>ROM

  .iram0.text : ALIGN(4)
  {
    /* Code marked as running out of IRAM */

    *(.iram1 .iram1.*)
    *(.ramfunc .ramfunc.*)
    esp32s3_start.*(.literal .text .literal.* .text.*)
    esp32s3_region.*(.literal .text .literal.* .text.*)
    *libcoexist.a:(.coexiram .coexiram.*)
    *libpp.a:wifi_iram.*(.literal .text .literal.* .text.*)
    *libpp.a:wifi_rx_iram.*(.literal .text .literal.* .text.*)
    *libpp.a:wifi_extra_iram.*(.literal .text .literal.* .text.*)
    *libpp.a:wifi_slp_iram.*(.literal .text .literal.* .text.*)
    *libpp.a:wifi_or_slp_iram.*(.literal .text .literal.* .text.*)
    *libpp.a:wifi_slp_rx_iram.*(.literal .text .literal.* .text.*)
    ARCHLIB:*esp_loader.*(.literal .text .literal.* .text.*)
    ARCHLIB:esp32s3_cpuindex.*(.literal .text .literal.* .text.*)
    ARCHLIB:esp32s3_user.*(.literal .text .literal.* .text.*)
    ARCHLIB:esp32s3_spiflash.*(.literal .text .literal.* .text.*)
    ARCHLIB:xtensa_assert.*(.literal .text .literal.* .text.*)
    ARCHLIB:xtensa_cpuint.*(.literal .text .literal.* .text.*)
    ARCHLIB:xtensa_cpupause.*(.literal .text .literal.* .text.*)
    ARCHLIB:xtensa_irqdispatch.*(.literal .text .literal.* .text.*)
    ARCHLIB:xtensa_modifyreg32.*(.literal .text .literal.* .text.*)
    ARCHLIB:xtensa_testset.*(.literal .text .literal.* .text.*)
    ARCHLIB:esp_app_desc.*(.literal .text .literal.* .text.*)
    ARCHLIB:intr_alloc.*(.literal.esp_intr_get_intno .text.esp_intr_get_intno)
    ARCHLIB:xtensa_intr.*(.literal.xt_get_interrupt_handler .text.xt_get_interrupt_handler)
    ARCHLIB:xtensa_intr.*(.literal.xt_get_interrupt_handler_arg .text.xt_get_interrupt_handler_arg)

    *libc.a:sq_remlast.*(.literal .text .literal.* .text.*)

    *libdrivers.a:syslog_flush.*(.literal .text .literal.* .text.*)

    *libsched.a:assert.*(.literal .text .literal.* .text.*)
    *libsched.a:irq_csection.*(.literal .text .literal.* .text.*)
    *libsched.a:irq_dispatch.*(.literal .text .literal.* .text.*)
    *libsched.a:irq_spinlock.*(.literal .text .literal.* .text.*)
    *libsched.a:sched_lock.*(.literal .text .literal.* .text.*)
    *libsched.a:sched_note.*(.literal .text .literal.* .text.*)
    *libsched.a:sched_suspendscheduler.*(.literal .text .literal.* .text.*)
    *libsched.a:sched_thistask.*(.literal .text .literal.* .text.*)
    *libsched.a:sched_unlock.*(.literal .text .literal.* .text.*)
    *libsched.a:spinlock.*(.literal .text .literal.* .text.*)
    *libsched.a:*sched_get_stackinfo.*(.literal .text .literal.* .text.*)
    *libsched.a:stack_record.*(.literal .text .literal.* .text.*)
    *libsched.a:stack_monitor.*(.literal .text .literal.* .text.*)

#ifdef CONFIG_ESP32S3_SPEED_UP_ISR
    ARCHLIB:xtensa_switchcontext.*(.literal.up_switch_context .text.up_switch_context)

    ARCHLIB:esp32s3_timerisr.*(.literal.systimer_isr .text.systimer_isr)
    ARCHLIB:esp32s3_idle.*(.literal.up_idle .text.up_idle)
    ARCHLIB:esp32s3_dma.*(.literal.esp32s3_dma_load .text.esp32s3_dma_load \
                             .literal.esp32s3_dma_enable .text.esp32s3_dma_enable)

    *libsched.a:sched_processtimer.*(.literal.nxsched_process_timer .text.nxsched_process_timer)
    *libsched.a:clock_initialize.*(.literal.clock_timer .text.clock_timer)
    *libsched.a:wd_start.*(.literal.wd_timer .text.wd_timer)
    *libsched.a:sched_roundrobin.*(.literal.nxsched_process_roundrobin .text.nxsched_process_roundrobin)
    *libsched.a:sched_reprioritizertr.*(.literal.nxsched_reprioritize_rtr .text.nxsched_reprioritize_rtr)
    *libsched.a:sched_removereadytorun.*(.literal.nxsched_remove_readytorun .text.nxsched_remove_readytorun)
    *libsched.a:sched_addreadytorun.*(.literal.nxsched_add_readytorun .text.nxsched_add_readytorun)
    *libsched.a:sched_addprioritized.*(.literal.nxsched_add_prioritized .text.nxsched_add_prioritized)
    *libsched.a:sched_mergepending.*(.literal.nxsched_merge_pending .text.nxsched_merge_pending)

    *libc.a:sq_remfirst.*(.literal.sq_remfirst .text.sq_remfirst)
#endif

    ARCHLIB:esp32s3_spi_timing.*(.literal .text .literal.* .text.*)
#ifdef CONFIG_ESP32S3_SPIRAM_MODE_QUAD
    ARCHLIB:esp32s3_psram_quad.*(.literal .text .literal.* .text.*)
#endif
#ifdef CONFIG_ESP32S3_SPIRAM_MODE_OCT
    ARCHLIB:esp32s3_psram_octal.*(.literal .text .literal.* .text.*)
#endif
#if defined(CONFIG_STACK_CANARIES) && \
    (defined(CONFIG_ESP32S3_SPIFLASH) || \
     defined(CONFIG_ESP32S3_SPIRAM))
    *libc.a:lib_stackchk.*(.literal .text .literal.* .text.*)
#endif

    ARCHLIB:*brownout_hal.*(.text .text.* .literal .literal.*)
    ARCHLIB:*cpu.*(.text .text.* .literal .literal.*)
    ARCHLIB:*gpio_hal.*(.text .text.* .literal .literal.*)
    ARCHLIB:*periph_ctrl.*(.text .text.* .literal .literal.*)
    ARCHLIB:*clk.*(.text .text.* .literal .literal.*)
    ARCHLIB:*efuse_hal.*(.literal.is_eco0 .text.is_eco0)
    ARCHLIB:*efuse_utility.*(.text .text.* .literal .literal.*)
    ARCHLIB:*esp_clk.*(.text .text.* .literal .literal.*)
    ARCHLIB:*esp_clk_tree.*(.text .text.* .literal .literal.*)
    ARCHLIB:*esp_clk_tree_common.*(.text .text.* .literal .literal.*)
    ARCHLIB:*clk_tree_hal.*(.text .text.* .literal .literal.*)
    ARCHLIB:*rtc_init.*(.text .text.* .literal .literal.*)
    ARCHLIB:*rtc_clk.*(.text .text.* .literal .literal.*)
    ARCHLIB:*rtc_clk_init.*(.text .text.* .literal .literal.*)
    ARCHLIB:*rtc_sleep.*(.text .text.* .literal .literal.*)
    ARCHLIB:*rtc_time.*(.text .text.* .literal .literal.*)
    ARCHLIB:*regi2c_ctrl.*(.text .text.* .literal .literal.*)
    ARCHLIB:*uart_hal_iram.*(.text .text.* .literal .literal.*)
    ARCHLIB:*wdt_hal_iram.*(.text .text.* .literal .literal.*)
    ARCHLIB:*bootloader_banner_wrap.*(.text .text.* .literal .literal.*)
    ARCHLIB:*bootloader_init.*(.text .text.* .literal .literal.*)
    ARCHLIB:*bootloader_common.*(.text .text.* .literal .literal.*)
    ARCHLIB:*bootloader_common_loader.*(.text .text.* .literal .literal.*)
    ARCHLIB:*bootloader_console.*(.text .text.* .literal .literal.*)
    ARCHLIB:*bootloader_console_loader.*(.text .text.* .literal .literal.*)
    ARCHLIB:*bootloader_esp32s3.*(.text .text.* .literal .literal.*)
    ARCHLIB:*bootloader_flash.*(.text .text.* .literal .literal.*)
    ARCHLIB:*bootloader_flash_config_esp32s3.*(.text .text.* .literal .literal.*)
    ARCHLIB:*bootloader_clock_init.*(.text .text.* .literal .literal.*)
    ARCHLIB:*bootloader_clock_loader.*(.text .text.* .literal .literal.*)
    ARCHLIB:*bootloader_efuse.*(.text .text.* .literal .literal.*)
    ARCHLIB:*bootloader_panic.*(.text .text.* .literal .literal.*)
    ARCHLIB:*bootloader_mem.*(.text .text.* .literal .literal.*)
    ARCHLIB:*bootloader_random.*(.text .text.* .literal .literal.*)
    ARCHLIB:*bootloader_random*.*(.literal.bootloader_random_disable .text.bootloader_random_disable)
    ARCHLIB:*bootloader_random*.*(.literal.bootloader_random_enable .text.bootloader_random_enable)
    ARCHLIB:*bootloader_random_esp32s3.*(.text .text.* .literal .literal.*)
    ARCHLIB:*esp_image_format.*(.text .text.* .literal .literal.*)
    ARCHLIB:*bootloader_soc.*(.text .text.* .literal .literal.*)
    ARCHLIB:*bootloader_sha.*(.text .text.* .literal .literal.*)
    ARCHLIB:*flash_encrypt.*(.text .text.* .literal .literal.*)
    ARCHLIB:*cache_hal.*(.text .text.* .literal .literal.*)
    ARCHLIB:*uart_hal.*(.text .text.* .literal .literal.*)
    ARCHLIB:*mpu_hal.*(.text .text.* .literal .literal.*)
    ARCHLIB:*mmu_hal.*(.text .text.* .literal .literal.*)
    ARCHLIB:*efuse_hal.*(.text .text.* .literal .literal.*)
    ARCHLIB:*uart_periph.*(.text .text.* .literal .literal.*)
    ARCHLIB:*esp_rom_uart.*(.text .text.* .literal .literal.*)
    ARCHLIB:*esp_rom_sys.*(.text .text.* .literal .literal.*)
    ARCHLIB:*esp_rom_spiflash.*(.text .text.* .literal .literal.*)
    ARCHLIB:*esp_rom_cache_esp32s2_esp32s3.*(.text .text.* .literal .literal.*)
    ARCHLIB:*esp_rom_wdt.*(.text .text.* .literal .literal.*)
    ARCHLIB:*log.*(.text .text.* .literal .literal.*)
    ARCHLIB:*log_lock.*(.literal .literal.* .text .text.*)
    ARCHLIB:*log_print.*(.literal .literal.* .text .text.*)
    ARCHLIB:*log_timestamp.*(.literal.esp_log_early_timestamp .text.esp_log_early_timestamp)
    ARCHLIB:*log_timestamp.*(.literal.esp_log_timestamp .text.esp_log_timestamp)
    ARCHLIB:*log_timestamp_common.*(.literal .literal.* .text .text.*)
    ARCHLIB:*log_write.*(.literal.esp_log_write .text.esp_log_write)
    ARCHLIB:*log_write.*(.literal.esp_log_writev .text.esp_log_writev)
    ARCHLIB:*cpu_region_protect.*(.text .text.* .literal .literal.*)
    ARCHLIB:*mspi_timing_tuning.*(.text .text.* .literal .literal.*)
    ARCHLIB:*mspi_timing_config.*(.text .text.* .literal .literal.*)
    ARCHLIB:*esp_rom_cache_esp32s2_esp32s3.*(.literal .text .literal.* .text.*)
    ARCHLIB:*flash_qio_mode.*(.text .text.* .literal .literal.*)
    ARCHLIB:*spi_flash_wrap.*(.text .text.* .literal .literal.*)
    ARCHLIB:*spi_flash_oct_flash_init.*(.text .text.* .literal .literal.*)
    ARCHLIB:*spi_flash_hpm_enable.*(.text .text.* .literal .literal.*)
    ARCHLIB:esp_spiflash.*(.literal .text .literal.* .text.*)
    ARCHLIB:esp_flash_api.*(.text .text.* .literal .literal.*)
    ARCHLIB:esp_flash_spi_init.*(.text .text.* .literal .literal.*)
    ARCHLIB:spi_flash_hal_iram.*(.literal .literal.* .text .text.*)
    ARCHLIB:spi_flash_encrypt_hal_iram.*(.text .text.* .literal .literal.*)
    ARCHLIB:spi_flash_hal_gpspi.*(.literal .literal.* .text .text.*)
    ARCHLIB:spi_flash_chip*.*(.literal .literal.* .text .text.*)
    ARCHLIB:spi_flash_wrap.*(.literal .literal.* .text .text.*)
    ARCHLIB:spi_flash_os_func_noos.*(.literal .literal.* .text .text.*)
    ARCHLIB:spi_flash_os_func_app.*(.literal .literal.* .text .text.*)
    ARCHLIB:flash_brownout_hook.*(.literal .literal.* .text .text.*)
    ARCHLIB:esp_cache_utils.*(.literal .literal.* .text .text.*)
    ARCHLIB:cache_utils.*(.literal .literal.* .text .text.*)
    ARCHLIB:memspi_host_driver.*(.literal .literal.* .text .text.*)
    ARCHLIB:critical_section.*(.literal .literal.* .text .text.*)
    ARCHLIB:os.*(.literal.nuttx_enter_critical .text.nuttx_enter_critical)
    ARCHLIB:os.*(.literal.nuttx_exit_critical .text.nuttx_exit_critical)
    ARCHLIB:*sleep_modes.*(.literal.esp_sleep_sub_mode_force_disable* .text.esp_sleep_sub_mode_force_disable*)
    ARCHLIB:intr_alloc.*(.literal.esp_intr_get_intno .text.esp_intr_get_intno)
    ARCHLIB:intr_alloc.*(.literal.esp_intr_get_cpu .text.esp_intr_get_cpu)
    ARCHLIB:interrupt.*(.literal.intr_handler_get .text.intr_handler_get)
    ARCHLIB:interrupt.*(.literal.intr_handler_get_arg .text.intr_handler_get_arg)
    ARCHLIB:interrupt.*(.literal.intr_get_item .text.intr_get_item)
    ARCHLIB:interrupt.*(.literal.intr_handler_get_arg .text.intr_handler_get_arg)

    *libc.a:*lib_instrument.*(.text .text.* .literal .literal.*)
    *libc.a:arch_atomic.*(.text .text.* .literal .literal.*)
    *libc.a:arch_atomic_spinlock.*(.text .text.* .literal .literal.*)
    *libc.a:arch_atomic_lock.*(.text .text.* .literal .literal.*)

    *(.wifirxiram .wifirxiram.*)
    *(.wifi0iram  .wifi0iram.*)
    *(.wifiorslpiram .wifiorslpiram.*)
    *(.wifislpiram .wifislpiram.*)
    *(.wifislprxiram .wifislprxiram.*)
    *(.phyiram .phyiram.*)

    /* align + add 16B for CPU dummy speculative instr. fetch */

    . = ALIGN(4) + 16;

    _iram_text = ABSOLUTE(.);
  } >iram0_0_seg

  #ifdef CONFIG_BUILD_KERNEL
  /* The vector table the World Controller gives to WORLD1, the unprivileged
   * world.  It needs the 1 KB alignment a vector base requires, and it is
   * kept in a region of its own so that the permission control can make it
   * the only instruction memory a user task may fetch.
   *
   * It has to land in Internal SRAM1, past 0x40378000: the permission control
   * splits SRAM0 into two 16 KB blocks and can say nothing finer, while SRAM1
   * is divided by split lines at 256-byte granularity.  Following the IRAM
   * code puts it there; esp32s3_isolation_permissions() checks that it did.
   */

  .world1.vectors : ALIGN(1024)
  {
    KEEP (*(.world1_vectors.text));
  } >iram0_0_seg AT>ROM
#endif

  /* Marks the end of IRAM code segment */

  .iram0.text_end (NOLOAD) :
  {
    /* ESP32-S3 memprot requires 16B padding for possible CPU prefetch and
     * 256B alignment for PMS split lines.
     */

    . += 16;
    . = ALIGN(256);
    _iram_end = ABSOLUTE(.);
  } >iram0_0_seg

  .iram0.data :
  {
    . = ALIGN(4);

    *(.iram.data)
    *(.iram.data.*)
  } >iram0_0_seg

  .iram0.bss (NOLOAD) :
  {
    . = ALIGN(4);

    *(.iram.bss)
    *(.iram.bss.*)

    . = ALIGN(4);
    _iram_end = ABSOLUTE(.);
  } >iram0_0_seg

  .dram0.dummy (NOLOAD) :
  {
    /* This section is required to skip .iram0.text area because iram0_0_seg
     * and dram0_0_seg reflect the same address space on different buses.
     */

    . = ORIGIN(dram0_0_seg) + MAX(_iram_end, _diram_i_start) - _diram_i_start;
  } >dram0_0_seg

  /* Shared RAM */

  .dram0.bss (NOLOAD) :
  {
    /* .bss initialized on power-up */

    . = ALIGN(8);
    _bss_start = ABSOLUTE(.);
    _sbss = ABSOLUTE(.);
#ifdef CONFIG_XTENSA_EXTMEM_BSS
    *(EXCLUDE_FILE(*libnet80211.a *libpp.a *libpython3.13.a) .bss EXCLUDE_FILE(*libnet80211.a *libpp.a *libpython3.13.a) .bss.*)
    *(EXCLUDE_FILE(*libnet80211.a *libpp.a *libpython3.13.a) .bss EXCLUDE_FILE(*libnet80211.a *libpp.a *libpython3.13.a) COMMON)
#else
    *(.bss .bss.*)
#endif
    *(COMMON)
    *(.dynsbss)
    *(.sbss)
    *(.sbss.*)
    *(.gnu.linkonce.sb.*)
    *(.scommon)
    *(.sbss2)
    *(.sbss2.*)
    *(.gnu.linkonce.sb2.*)
    *(.dynbss)
    *(.share.mem)
    *(.gnu.linkonce.b.*)

    . = ALIGN(8);
    _ebss = ABSOLUTE(.);
    _bss_end = ABSOLUTE(.);
  } >dram0_0_seg

  .noinit (NOLOAD) :
  {
    /* This section contains data that is not initialized during load,
     * or during the application's initialization sequence.
     */

    . = ALIGN(4);

    *(.noinit .noinit.*)

    . = ALIGN(4);
  } >dram0_0_seg

  .dram0.data : ALIGN(4)
  {
    /* .data initialized on power-up in ROMed configurations. */

    . = ALIGN (16);
    _data_start = ABSOLUTE(.);
    _sdata = ABSOLUTE(.);
    KEEP (*(.data))
    KEEP (*(.data.*))
    KEEP (*(.gnu.linkonce.d.*))
    KEEP (*(.data1))
    KEEP (*(.sdata))
    KEEP (*(.sdata.*))
    KEEP (*(.gnu.linkonce.s.*))
    KEEP (*(.sdata2))
    KEEP (*(.sdata2.*))
    KEEP (*(.gnu.linkonce.s2.*))
    KEEP (*(.jcr))
    *(.dram1 .dram1.*)
    esp32s3_start.*(.rodata .rodata.*)
    esp32s3_region.*(.rodata .rodata.*)

    *libphy.a:(.rodata  .rodata.*)
    ARCHLIB:xtensa_context.*(.rodata  .rodata.*)
#if defined(CONFIG_STACK_CANARIES) && \
    (defined(CONFIG_ESP32S3_SPIFLASH) || \
     defined(CONFIG_ESP32S3_SPIRAM))
    *libc.a:lib_stackchk.*(.rodata  .rodata.*)
#endif

    *libsched.a:*sched_get_stackinfo.*(.rodata .rodata.*)
    ARCHLIB:*esp_loader.*(.rodata .rodata.*)
    ARCHLIB:esp32s3_spiflash.*(.rodata .rodata.*)
    ARCHLIB:esp_spiflash.*(.rodata .rodata.*)
    ARCHLIB:*efuse_utility.*(.rodata .rodata.*)
    ARCHLIB:*brownout.*(.rodata .rodata.*)
    ARCHLIB:*cpu.*(.rodata .rodata.*)
    ARCHLIB:*gpio_hal.*(.rodata .rodata.*)
    ARCHLIB:*periph_ctrl.*(.rodata .rodata.*)
    ARCHLIB:*clk.*(.rodata .rodata.*)
    ARCHLIB:*esp_clk.*(.rodata .rodata.*)
    ARCHLIB:*esp_clk_tree.*(.rodata .rodata.*)
    ARCHLIB:*esp_clk_tree_common.*(.rodata .rodata.*)
    ARCHLIB:*clk_tree_hal.*(.rodata .rodata.*)
    ARCHLIB:*rtc_init.*(.rodata .rodata.*)
    ARCHLIB:*rtc_clk.*(.rodata .rodata.*)
    ARCHLIB:*rtc_clk_init.*(.rodata .rodata.*)
    ARCHLIB:*rtc_sleep.*(.rodata .rodata.*)
    ARCHLIB:*rtc_time.*(.rodata .rodata.*)
    ARCHLIB:*regi2c_ctrl.*(.rodata .rodata.*)
    ARCHLIB:*uart_hal_iram.*(.rodata .rodata.*)
    ARCHLIB:*wdt_hal_iram.*(.rodata .rodata.*)
    ARCHLIB:*bootloader_banner_wrap.*(.rodata .rodata.*)
    ARCHLIB:*bootloader_init.*(.rodata .rodata.*)
    ARCHLIB:*bootloader_common.*(.rodata .rodata.*)
    ARCHLIB:*bootloader_common_loader.*(.rodata .rodata.*)
    ARCHLIB:*bootloader_console.*(.rodata .rodata.*)
    ARCHLIB:*bootloader_console_loader.*(.rodata .rodata.*)
    ARCHLIB:*bootloader_esp32s3.*(.rodata .rodata.*)
    ARCHLIB:*bootloader_flash.*(.rodata .rodata.*)
    ARCHLIB:*bootloader_flash_config_esp32s3.*(.rodata .rodata.*)
    ARCHLIB:*bootloader_clock_init.*(.rodata .rodata.*)
    ARCHLIB:*bootloader_clock_loader.*(.rodata .rodata.*)
    ARCHLIB:*bootloader_efuse.*(.rodata .rodata.*)
    ARCHLIB:*bootloader_panic.*(.rodata .rodata.*)
    ARCHLIB:*bootloader_mem.*(.rodata .rodata.*)
    ARCHLIB:*bootloader_random.*(.rodata .rodata.*)
    ARCHLIB:*bootloader_random_esp32s3.*(.rodata .rodata.*)
    ARCHLIB:*esp_image_format.*(.rodata .rodata.*)
    ARCHLIB:*bootloader_soc.*(.rodata .rodata.*)
    ARCHLIB:*bootloader_sha.*(.rodata .rodata.*)
    ARCHLIB:*flash_encrypt.*(.rodata .rodata.*)
    ARCHLIB:*cache_hal.*(.rodata .rodata.*)
    ARCHLIB:*uart_hal.*(.rodata .rodata.*)
    ARCHLIB:*mpu_hal.*(.rodata .rodata.*)
    ARCHLIB:*mmu_hal.*(.rodata .rodata.*)
    ARCHLIB:*uart_periph.*(.rodata .rodata.*)
    ARCHLIB:*esp_rom_uart.*(.rodata .rodata.*)
    ARCHLIB:*esp_rom_sys.*(.rodata .rodata.*)
    ARCHLIB:*esp_rom_spiflash.*(.rodata .rodata.*)
    ARCHLIB:*esp_rom_cache_esp32s2_esp32s3.*(.rodata .rodata.*)
    ARCHLIB:*esp_rom_wdt.*(.rodata .rodata.*)
    ARCHLIB:*efuse_hal.*(.rodata .rodata.*)
    ARCHLIB:*log.*(.rodata .rodata.*)
    ARCHLIB:*log_noos.*(.rodata .rodata.*)
    ARCHLIB:*cpu_region_protect.*(.rodata .rodata.*)
    ARCHLIB:*mspi_timing_tuning.*(.rodata .rodata.*)
    ARCHLIB:*mspi_timing_config.*(.rodata .rodata.*)
#ifdef CONFIG_ESP32S3_SPIRAM_MODE_QUAD
    ARCHLIB:esp32s3_psram_quad.*(.rodata .rodata.*)
#endif
#ifdef CONFIG_ESP32S3_SPIRAM_MODE_OCT
    ARCHLIB:esp32s3_psram_octal.*(.rodata .rodata.*)
#endif
    ARCHLIB:*flash_qio_mode.*(.rodata .rodata.*)
    ARCHLIB:*spi_flash_wrap.*(.rodata .rodata.*)
    ARCHLIB:*spi_flash_oct_flash_init.*(.rodata .rodata.*)
    ARCHLIB:*spi_flash_hpm_enable.*(.rodata .rodata.*)
    ARCHLIB:esp_flash_api.*(.rodata .rodata.*)
    ARCHLIB:esp_flash_spi_init.*(.rodata .rodata.*)
    ARCHLIB:spi_flash_hal_iram.*(.rodata .rodata.*)
    ARCHLIB:spi_flash_encrypt_hal_iram.*(.rodata .rodata.*)
    ARCHLIB:spi_flash_hal_gpspi.*(.rodata .rodata.*)
    ARCHLIB:spi_flash_chip*.*(.rodata .rodata.*)
    ARCHLIB:spi_flash_wrap.*(.rodata .rodata.*)
    ARCHLIB:spi_flash_os_func_noos.*(.rodata .rodata.*)
    ARCHLIB:spi_flash_os_func_app.*(.rodata .rodata.*)
    ARCHLIB:flash_brownout_hook.*(.rodata .rodata.*)
    ARCHLIB:esp_cache_utils.*(.rodata .rodata.*)
    ARCHLIB:cache_utils.*(.rodata .rodata.*)
    ARCHLIB:memspi_host_driver.*(.rodata .rodata.*)
    ARCHLIB:critical_section.*(.rodata .rodata.*)
    ARCHLIB:os.*(.rodata.g_int_flags_count .rodata.g_int_flags)
    ARCHLIB:*sleep_modes.*(.rodata.esp_sleep_sub_mode_force_disable*)

    *libc.a:arch_atomic.*(.rodata .rodata.*)

    . = ALIGN(4);
    _edata = ABSOLUTE(.);
    _data_end = ABSOLUTE(.);

    /* Heap starts at the end of .data */

    _sheap = ABSOLUTE(.);
  } >dram0_0_seg AT>ROM

  /* This section will be used by the debugger and disassembler to get more
   * information about raw data present in the code.
   * Indeed, it may be required to add some padding at some points in the
   * code in order to align a branch/jump destination on a particular bound.
   * Padding these instructions will generate null bytes that shall be
   * interpreted as data, and not code by the debugger or disassembler.
   * This section will only be present in the ELF file, not in the final
   * binary.
   */

  .xt.prop 0 :
  {
    KEEP (*(.xt.prop .gnu.linkonce.prop.*))
  }

  .xt.lit 0 :
  {
    KEEP (*(.xt.lit .gnu.linkonce.p.*))
  }

  /* The alignment of the ".flash.text" output section is forced to
   * 0x00010000 (64KB) to ensure that it will be allocated at the beginning
   * of the next available Flash block.
   * This is required to meet the following constraint from the external
   * flash MMU:
   *    VMA % 64KB == LMA % 64KB
   * i.e. the lower 16 bits of both the virtual address (address seen by the
   * CPU) and the load address (physical address of the external flash) must
   * be equal.
   */

  .flash.text : ALIGN(0x00010000)
  {
    _stext = .;
    _instruction_reserved_start = ABSOLUTE(.);

    *(.literal .text .literal.* .text.* .stub .gnu.warning .gnu.linkonce.literal.* .gnu.linkonce.t.*.literal .gnu.linkonce.t.*)
    *(.irom0.text) /* catch stray ICACHE_RODATA_ATTR */
    *(.fini.literal)
    *(.fini)
    *(.gnu.version)

    *(EXCLUDE_FILE(*libnet80211.a *libpp.a) .wifi0iram EXCLUDE_FILE(*libnet80211.a *libpp.a) .wifi0iram.*)
    *(.wifiextrairam .wifiextrairam.*)
    *(EXCLUDE_FILE(*libpp.a) .wifiorslpiram EXCLUDE_FILE(*libpp.a) .wifiorslpiram.*)
    *(EXCLUDE_FILE(*libnet80211.a *libpp.a) .wifirxiram EXCLUDE_FILE(*libnet80211.a *libpp.a) .wifirxiram.*)
    *(.wifislpiram .wifislpiram.*)
    *(EXCLUDE_FILE(*libnet80211.a *libpp.a) .wifislprxiram EXCLUDE_FILE(*libnet80211.a *libpp.a) .wifislprxiram.*)

    /* CPU will try to prefetch up to 16 bytes of instructions.
     * This means that any configuration (e.g. MMU, PMS) must allow
     * safe access to up to 16 bytes after the last real instruction, add
     * dummy bytes to ensure this
     */

    . += 16;

    _instruction_reserved_end = ABSOLUTE(.);
    _etext = .;
  } >irom0_0_seg AT>ROM

  _image_irom_vma = ADDR(.flash.text);
  _image_irom_lma = LOADADDR(.flash.text);
  _image_irom_size = LOADADDR(.flash.text) + SIZEOF(.flash.text) - _image_irom_lma;

  /* Dummy section represents the .flash.text section but in drom0_0_seg.
   * Thus, it must have its alignment and (at least) its size.
   */

  .flash.rodata_dummy (NOLOAD) :
  {
    _flash_rodata_dummy_start = ABSOLUTE(.);
    . = ALIGN(ALIGNOF(.flash.text)) + SIZEOF(.flash.text);

    /* Add alignment of MMU page size + 0x20 bytes for the mapping header. */

    . = ALIGN(0x10000) + 0x20;
  } > drom0_0_seg

  /* The alignment of the ".flash.rodata" output section is forced to
   * 0x00010000 (64KB) to ensure that it will be allocated at the beginning
   * of the next available Flash block.
   * This is required to meet the following constraint from the external
   * flash MMU:
   *    VMA % 64KB == LMA % 64KB
   * i.e. the lower 16 bits of both the virtual address (address seen by the
   * CPU) and the load address (physical address of the external flash) must
   * be equal.
   */

  .flash.rodata : ALIGN(0x10000)
  {
    _rodata_reserved_start = ABSOLUTE(.);

    /* !DO NOT PUT ANYTHING BEFORE THIS! */
    /* Should be the first.  App version info. */
    *(.rodata_desc .rodata_desc.*)

    _srodata = ABSOLUTE(.);
    *(EXCLUDE_FILE (esp32s3_start.* esp32s3_region.*
                    ARCHLIB:*esp_loader.*
                    ARCHLIB:esp32s3_spiflash.*
                    ARCHLIB:*cache_hal.* ARCHLIB:*mmu_hal.*
                    ARCHLIB:*mpu_hal.*) .rodata)
    *(EXCLUDE_FILE (esp32s3_start.* esp32s3_region.*
                    ARCHLIB:*esp_loader.*
                    ARCHLIB:esp32s3_spiflash.*
                    ARCHLIB:*cache_hal.* ARCHLIB:*mmu_hal.*
                    ARCHLIB:*mpu_hal.*) .rodata.*)

#ifdef CONFIG_ESPRESSIF_WIRELESS
    *(.rodata_wlog_verbose.*)
    *(.rodata_wlog_debug.*)
    *(.rodata_wlog_info.*)
    *(.rodata_wlog_warning.*)
    *(.rodata_wlog_error.*)
#endif
    *(.irom1.text) /* catch stray ICACHE_RODATA_ATTR */
    *(.gnu.linkonce.r.*)
    *(.rodata1)
    __XT_EXCEPTION_TABLE_ = ABSOLUTE(.);
    *(.xt_except_table)
    *(.gcc_except_table)
    *(.gcc_except_table.*)
    *(.gnu.linkonce.e.*)
    *(.gnu.version_r)
    *(.eh_frame)

    . = ALIGN(4);

    /* C++ exception handlers table: */

    __XT_EXCEPTION_DESCS_ = ABSOLUTE(.);
    *(.xt_except_desc)
    *(.gnu.linkonce.h.*)
    __XT_EXCEPTION_DESCS_END__ = ABSOLUTE(.);
    *(.xt_except_desc_end)
    *(.dynamic)
    *(.gnu.version_d)
    _erodata = ABSOLUTE(.);

    /* Literals are also RO data. */

    _lit4_start = ABSOLUTE(.);
    *(*.lit4)
    *(.lit4.*)
    *(.gnu.linkonce.lit4.*)
    _lit4_end = ABSOLUTE(.);

    /* C++ constructor tables. Those are initialized by lib_cxx_initialize
     * which calls constructor functions that may be on common source code.
     */

    . = ALIGN(4);
    _sinit = ABSOLUTE(.);
    KEEP (*(EXCLUDE_FILE (*crtend.* *crtbegin.*) .ctors SORT(.ctors.*)))
    _einit = ABSOLUTE(.);

    /* Addresses of memory regions reserved via SOC_RESERVE_MEMORY_REGION() */

    . = ALIGN(4);
    soc_reserved_memory_region_start = ABSOLUTE(.);
    KEEP (*(.reserved_memory_address))
    soc_reserved_memory_region_end = ABSOLUTE(.);

    /* System init functions registered via ESP_SYSTEM_INIT_FN */

    . = ALIGN(4);
    _esp_system_init_fn_array_start = ABSOLUTE(.);
    KEEP (*(SORT_BY_INIT_PRIORITY(.esp_system_init_fn.*)))
    _esp_system_init_fn_array_end = ABSOLUTE(.);

    /* TLS data. */

    . = ALIGN(4);
    _thread_local_start = ABSOLUTE(.);

    _stdata = ABSOLUTE(.);
    *(.tdata .tdata.* .gnu.linkonce.td.*);
    _etdata = ABSOLUTE(.);
    _ertonly = LOADADDR(.flash.rodata) + (_stdata - ADDR(.flash.rodata));
    _stbss = ABSOLUTE(.);
    *(.tbss .tbss.* .gnu.linkonce.tb.* .tcommon);
    _etbss = ABSOLUTE(.);

    _thread_local_end = ABSOLUTE(.);

    _rodata_reserved_end = ABSOLUTE(.);
  } >drom0_0_seg AT>ROM
  _rodata_reserved_align = ALIGNOF(.flash.rodata);

  _image_drom_vma = ADDR(.flash.rodata);
  _image_drom_lma = LOADADDR(.flash.rodata);
  _image_drom_size = LOADADDR(.flash.rodata) + SIZEOF(.flash.rodata) - _image_drom_lma;

  /* Dummy section to skip flash rodata sections.
   * Because to `extern_ram_seg` and `drom0_0_seg` are on the same bus
   */

#ifdef CONFIG_XTENSA_EXTMEM_BSS
  .ext_ram.dummy (NOLOAD):
  {
    . = ORIGIN(extern_ram_seg);
    . = . + (_rodata_reserved_end - _flash_rodata_dummy_start);
    . = ALIGN (0x10000);
  } > extern_ram_seg

  /* This section holds .ext_ram.bss data, and will be put in PSRAM */

  .ext_ram.bss (NOLOAD) :
  {
    _ext_ram_bss_start = ABSOLUTE(.);

    *(.extmem.bss .extmem.bss.*)
    *(.ext_ram.bss .ext_ram.bss.*)
    *libpp.a:(.bss .bss.*)
    *libpp.a:(COMMON)
    *libnet80211.a:(.bss .bss.*)
    *libnet80211.a:(COMMON)
    *libpython3.13.a:(*.PyRuntime)
    *libpython3.13.a:(.bss .bss.*)
    . = ALIGN(4);
    _ext_ram_bss_end = ABSOLUTE(.);
  } > extern_ram_seg
#endif

  .rtc.text :
  {
    . = ALIGN(4);
    _rtc_fast_start = ABSOLUTE(.);
    _rtc_text_start = ABSOLUTE(.);
    *(.rtc.literal .rtc.text)
    _rtc_text_end = ABSOLUTE(.);
  } >rtc_iram_seg AT>ROM

  .rtc.dummy (NOLOAD) :
  {
    /* This section is required to skip .rtc.text area because the text and
     * data segments reflect the same address space on different buses.
     */

    . = SIZEOF(.rtc.text);
  } >rtc_slow_seg

  /* RTC BSS section. */

  .rtc.bss (NOLOAD) :
  {
    *(.rtc.bss)
  } >rtc_slow_seg


  /* This section located in RTC FAST Memory area.
   * It holds data marked with RTC_FAST_ATTR attribute.
   * See the file "esp_attr.h" for more information.
   */
  .rtc.force_fast :
  {
    . = ALIGN(4);
    _rtc_force_fast_start = ABSOLUTE(.);
    *(.rtc.force_fast .rtc.force_fast.*)
    . = ALIGN(4);
    _rtc_force_fast_end = ABSOLUTE(.);
  } >rtc_slow_seg AT>ROM


  .rtc.data :
  {
    . = ALIGN(4);
    *(.rtc.force_slow .rtc.force_slow.*)
    *(.rtc.data)
    *(.rtc.data.*)
    *(.rtc.rodata)
    *(.rtc.rodata.*)

   /* Whatever is left from the RTC memory is used as a special heap. */

    . = ALIGN (4);
  } >rtc_slow_seg AT>ROM

  .rtc.heap : ALIGN(4)
  {
    /* RTC heap is placed at the slow RTC memory. */

    _srtcheap = ABSOLUTE(.);
  } >rtc_slow_seg

  /*
   * This section holds RTC data that should have fixed addresses.
   * The data are not initialized at power-up and are retained during deep sleep.
   */
  .rtc_reserved (NOLOAD):
  {
    . = ALIGN(4);
    _rtc_reserved_start = ABSOLUTE(.);
    /* New data can only be added here to ensure existing data are not moved.
       Because data have adhered to the end of the segment and code is relied on it.
       >> put new data here << */

    *(.rtc_timer_data_in_rtc_mem .rtc_timer_data_in_rtc_mem.*)
    KEEP(*(.bootloader_data_rtc_mem .bootloader_data_rtc_mem.*))
    _rtc_reserved_end = ABSOLUTE(.);
  } > rtc_reserved_seg

}
