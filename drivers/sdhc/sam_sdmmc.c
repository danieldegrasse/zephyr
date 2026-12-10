/*
 * Copyright (C) 2025 Microchip Technology Inc. and its subsidiaries
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 */

#define DT_DRV_COMPAT microchip_sama7g5_sdmmc

#include <zephyr/kernel.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/atmel_sam_pmc.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/sdhc.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>
#include <soc.h>

#include "sdhc_standard_core.h"

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(sdmmc, CONFIG_SDHC_LOG_LEVEL);

/* Timeout of a software reset, in milliseconds */
#define SAM_SDMMC_RESET_TIMEOUT_MS 100U
/* Timeout of the card detect debounce, in milliseconds */
#define SAM_SDMMC_CARD_STABLE_TIMEOUT_MS 100U
/* Number of ADMA2 descriptor lines, each describes at most 64 KiB of data */
#define SAM_SDMMC_ADMA2_LINES 64U
/* Max current advertised when the devicetree does not provide one, in mA */
#define SAM_SDMMC_DEFAULT_MAX_CURRENT 200U

struct sam_sdmmc_config {
	/* Must be first */
	struct sdhc_standard_host_common_config host;
	const struct atmel_sam_pmc_config clock_cfg;
	const struct pinctrl_dev_config *pincfg;
	uint32_t base_clk;
	uint32_t non_removable: 1;
	uint32_t no_18v: 1;
	uint32_t rstn_power_en: 1;
	void (*irq_config_func)(const struct device *dev);
};

struct sam_sdmmc_data {
	/* Must be first */
	struct sdhc_standard_host_common_data host;
	struct sdhc_adma2_desc adma2_table[SAM_SDMMC_ADMA2_LINES] __aligned(4);
};

/* Change bits of the e.MMC Control 1 Register, which is not a standard register */
static void sam_sdmmc_mc1r_update(const struct device *dev, uint8_t mask, uint8_t value)
{
	mem_addr_t reg = SDHC_STANDARD_DEV_MMIO_GET(dev) + SDMMC_MC1R_REG_OFST;

	sys_write8((sys_read8(reg) & ~mask) | value, reg);
}

static void sam_sdmmc_write8(const struct device *dev, uint32_t reg, uint8_t value)
{
	mem_addr_t base = SDHC_STANDARD_DEV_MMIO_GET(dev);
	uint16_t clock;

	if (reg != SDHC_REG_SW_RESET) {
		sys_write8(value, base + reg);
		return;
	}

	/* SDCLK must be disabled while resetting the HW block */
	clock = sys_read16(base + SDHC_REG_CLOCK_CTRL);
	if ((clock & SDHC_CLOCK_CONTROL_CARD) != 0U) {
		sys_write16(clock & ~SDHC_CLOCK_CONTROL_CARD, base + SDHC_REG_CLOCK_CTRL);
	}

	sys_write8(value, base + reg);

	/* Software Reset For All clears the Clock Control register: nothing to reenable */
	if (((clock & SDHC_CLOCK_CONTROL_CARD) == 0U) || ((value & SDHC_SW_RESET_ALL) != 0U)) {
		return;
	}

	/* Reenable SDCLK once the reset completes; the caller reports a reset that does not */
	(void)WAIT_FOR((sys_read8(base + reg) & value) == 0U,
		       SAM_SDMMC_RESET_TIMEOUT_MS * USEC_PER_MSEC, k_busy_wait(10U));
	sys_write16(sys_read16(base + SDHC_REG_CLOCK_CTRL) | SDHC_CLOCK_CONTROL_CARD,
		    base + SDHC_REG_CLOCK_CTRL);
}

static struct sdhc_standard_host_ops sam_sdmmc_ops = {
	.write8 = sam_sdmmc_write8,
};

static int sam_sdmmc_set_io(const struct device *dev, struct sdhc_io *ios)
{
	const struct sam_sdmmc_config *config = dev->config;
	struct sdhc_io std_ios = *ios;
	int ret;

	/* The standard controller has no open drain mode: e.MMC Control 1 selects it */
	if (ios->bus_mode == SDHC_BUSMODE_OPENDRAIN) {
		std_ios.bus_mode = SDHC_BUSMODE_PUSHPULL;
	}

	/* The SDMMC_RSTN signal is released before the bus is powered on */
	if ((config->rstn_power_en != 0U) && (ios->power_mode == SDHC_POWER_ON)) {
		sam_sdmmc_mc1r_update(dev, SDMMC_MC1R_RSTN_Msk, 0U);
	}

	ret = sdhc_standard_set_io(dev, &std_ios);
	if (ret != 0) {
		return ret;
	}

	if ((config->rstn_power_en != 0U) && (ios->power_mode == SDHC_POWER_OFF)) {
		sam_sdmmc_mc1r_update(dev, SDMMC_MC1R_RSTN_Msk, SDMMC_MC1R_RSTN_Msk);
	}

	if (ios->bus_mode == SDHC_BUSMODE_OPENDRAIN) {
		sam_sdmmc_mc1r_update(dev, SDMMC_MC1R_OPD_Msk, SDMMC_MC1R_OPD_Msk);
	} else if (ios->bus_mode == SDHC_BUSMODE_PUSHPULL) {
		sam_sdmmc_mc1r_update(dev, SDMMC_MC1R_OPD_Msk, 0U);
	} else {
		/* Bus mode not set: keep the CMD line mode */
	}

	return 0;
}

static int sam_sdmmc_get_card_present(const struct device *dev)
{
	const struct sam_sdmmc_config *config = dev->config;

	if (config->non_removable != 0U) {
		return 1;
	}

	/* The SDMMC_CD signal is debounced: Card Inserted is valid once the card state is stable */
	if (!WAIT_FOR((sdhc_standard_read32(dev, SDHC_REG_PRESENT_STATE) &
		       SDHC_PRESENT_STATE_CARD_STABLE) != 0U,
		      SAM_SDMMC_CARD_STABLE_TIMEOUT_MS * USEC_PER_MSEC, k_msleep(1))) {
		LOG_ERR("Card detect state is not stable");
		return 0;
	}

	return sdhc_standard_get_card_present(dev);
}

/* Apply the devicetree restrictions and defaults of this controller to the host properties */
static void sam_sdmmc_props_init(const struct device *dev)
{
	const struct sam_sdmmc_config *config = dev->config;
	struct sdhc_host_props *props = &DEV_DATA(dev)->props;
	struct sdhc_host_caps *caps = &props->host_caps;

	/* The base clock is derived from GCLK, not from the capability value */
	caps->sd_base_clk = config->base_clk / MHZ(1);
	/* The Power Control register has no voltage selection: the bus is powered with 3.3V */
	caps->vol_300_support = 0U;

	if (config->host.common.bus_width != 8U) {
		caps->bus_8_bit_support = 0U;
	}

	/* An HS400 capable slot supports HS200 as well */
	props->hs200_support = props->hs200_support || props->hs400_support;
	/* HS400 has no encoding in the standard UHS Mode Select field and is not implemented */
	props->hs400_support = false;
	props->hs400_enhanced_strobe_support = false;

	/* Without a 1.8V bus speed mode the core does not report 1.8V support either */
	if (config->no_18v != 0U) {
		caps->sdr50_support = 0U;
		caps->sdr104_support = 0U;
		caps->ddr50_support = 0U;
		caps->drv_type_a_support = 0U;
		caps->drv_type_c_support = 0U;
		caps->drv_type_d_support = 0U;
		caps->retune_timer_count = 0U;
		caps->sdr50_needs_tuning = 0U;
		caps->retuning_mode = 0U;
		props->hs200_support = false;
	}

	if (props->max_current_330 == 0U) {
		props->max_current_330 = SAM_SDMMC_DEFAULT_MAX_CURRENT;
	}
	if (props->max_current_180 == 0U) {
		props->max_current_180 = SAM_SDMMC_DEFAULT_MAX_CURRENT;
	}
}

static int sam_sdmmc_init(const struct device *dev)
{
	const struct sam_sdmmc_config *config = dev->config;
	struct sam_sdmmc_data *data = dev->data;
	int ret;

	/* Connect pins to the peripheral */
	ret = pinctrl_apply_state(config->pincfg, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		LOG_ERR("%s: pinctrl_apply_state() => %d", __func__, ret);
		return ret;
	}
	/* Enable module's clock */
	(void)clock_control_on(SAM_DT_PMC_CONTROLLER, (clock_control_subsys_t)&config->clock_cfg);

	sdhc_standard_host_init(dev);

	/* BASECLK is GCLK / 2. Prefer the multiplied clock of the Programmable Clock Mode. */
	data->host.base_clock_hz = config->base_clk;
	data->host.programmable_clock = true;
	data->host.adma2_table = (uint8_t *)data->adma2_table;
	data->host.adma2_table_size = sizeof(data->adma2_table);

	ret = sdhc_standard_init(dev);
	if (ret != 0) {
		return ret;
	}

	sam_sdmmc_props_init(dev);

	/* The SDMMC_CD signal is not used with a non-removable card: force the card detect */
	if (config->non_removable != 0U) {
		sam_sdmmc_mc1r_update(dev, SDMMC_MC1R_FCD_Msk, SDMMC_MC1R_FCD_ENABLED);
	}

	config->irq_config_func(dev);

	return 0;
}

static DEVICE_API(sdhc, sdmmc_api) = {
	.reset = sdhc_standard_reset,
	.request = sdhc_standard_request,
	.set_io = sam_sdmmc_set_io,
	.get_card_present = sam_sdmmc_get_card_present,
	.execute_tuning = sdhc_standard_execute_tuning,
	.card_busy = sdhc_standard_card_busy,
	.get_host_props = sdhc_standard_get_host_props,
	.enable_interrupt = sdhc_standard_enable_interrupt,
	.disable_interrupt = sdhc_standard_disable_interrupt,
};

#define SAM_SDMMC_INIT(N)									\
	static void sdmmc_##N##_irq_config_func(const struct device *dev);			\
												\
	PINCTRL_DT_INST_DEFINE(N);								\
												\
	static const struct sam_sdmmc_config sdmmc_##N##_config = {				\
		.host            = SDHC_STANDARD_COMMON_CONFIG_DT_INST_INIT(N, &sam_sdmmc_ops),	\
		.pincfg          = PINCTRL_DT_INST_DEV_CONFIG_GET(N),				\
		.clock_cfg       = SAM_DT_INST_CLOCK_PMC_CFG(N),				\
		.base_clk        = DT_INST_PROP(N, assigned_clock_rates) / 2,			\
		.non_removable   = DT_INST_PROP(N, non_removable),				\
		.no_18v          = DT_INST_PROP(N, no_1_8_v),					\
		.rstn_power_en   = DT_INST_PROP(N, rstn_power_en),				\
		.irq_config_func = sdmmc_##N##_irq_config_func					\
	};											\
												\
	static struct sam_sdmmc_data sdmmc_##N##_data = {};					\
												\
	DEVICE_DT_INST_DEFINE(N, &sam_sdmmc_init, NULL, &sdmmc_##N##_data, &sdmmc_##N##_config,	\
			      POST_KERNEL, CONFIG_SDHC_INIT_PRIORITY, &sdmmc_api);		\
												\
	static void sdmmc_##N##_irq_config_func(const struct device *dev)			\
	{											\
		IRQ_CONNECT(DT_INST_IRQN(N), DT_INST_IRQ(N, priority),				\
			sdhc_standard_isr, DEVICE_DT_INST_GET(N), 0);				\
		irq_enable(DT_INST_IRQN(N));							\
	}											\

DT_INST_FOREACH_STATUS_OKAY(SAM_SDMMC_INIT)
