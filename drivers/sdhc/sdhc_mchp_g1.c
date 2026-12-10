/*
 * Copyright (c) 2026 Microchip Technology Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT microchip_sdhc_g1

#include <zephyr/device.h>
#include <zephyr/drivers/sdhc.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include "sdhc_standard_core.h"

LOG_MODULE_REGISTER(sdhc_mchp_g1, CONFIG_SDHC_LOG_LEVEL);

/*
 * The base clock of the SD clock divider is half of the generic clock. This generic clock
 * frequency is assumed when the Capabilities register does not provide the base clock.
 */
#define SDHC_MCHP_GCLK_HZ       MHZ(120)
#define SDHC_MCHP_BASE_CLOCK_HZ (SDHC_MCHP_GCLK_HZ / 2U)

/* Lines of the ADMA2 descriptor table; one line describes at most 64 KiB */
#define SDHC_MCHP_ADMA2_LINES      8U
#define SDHC_MCHP_ADMA2_TABLE_SIZE (SDHC_MCHP_ADMA2_LINES * sizeof(struct sdhc_adma2_desc))

struct mchp_sdhc_clock {
	const struct device *clock_dev;
	clock_control_subsys_t mclk_sys;
	clock_control_subsys_t gclk_sys;
	clock_control_subsys_t gclk_slow_sys;
};

struct sdhc_mchp_cfg {
	/* Must be the first member: the standard host core casts dev->config to it */
	struct sdhc_standard_host_common_config common;
	const struct pinctrl_dev_config *pcfg;

	struct mchp_sdhc_clock sdhc_clock;

	void (*irq_config_func)(const struct device *dev);
};

static int sdhc_mchp_init(const struct device *dev)
{
	int ret = 0;
	struct sdhc_standard_host_common_data *const dev_data = dev->data;
	struct sdhc_host_props *props = &dev_data->props;
	const struct sdhc_mchp_cfg *cfg = dev->config;
	uint64_t divider_clock;

	if (device_is_ready(cfg->sdhc_clock.clock_dev) != true) {
		LOG_ERR("Clock device not ready");
		return -ENODEV;
	}

	ret = clock_control_on(cfg->sdhc_clock.clock_dev, cfg->sdhc_clock.mclk_sys);
	if ((ret != 0) && (ret != -EALREADY)) {
		LOG_ERR("Failed to enable MCLK: %d", ret);
		return ret;
	}

	ret = clock_control_on(cfg->sdhc_clock.clock_dev, cfg->sdhc_clock.gclk_sys);
	if ((ret != 0) && (ret != -EALREADY)) {
		LOG_ERR("Failed to enable GCLK: %d", ret);
		return ret;
	}

	ret = clock_control_on(cfg->sdhc_clock.clock_dev, cfg->sdhc_clock.gclk_slow_sys);
	if ((ret != 0) && (ret != -EALREADY)) {
		LOG_ERR("Failed to enable slow GCLK: %d", ret);
		return ret;
	}

	if (cfg->pcfg != NULL) {
		ret = pinctrl_apply_state(cfg->pcfg, PINCTRL_STATE_DEFAULT);
		if (ret < 0) {
			LOG_ERR("pinctrl apply failed: %d", ret);
			return ret;
		}
	}

	sdhc_standard_host_init(dev);

	if (props->host_caps.sd_base_clk == 0U) {
		dev_data->base_clock_hz = SDHC_MCHP_BASE_CLOCK_HZ;
	}

	ret = sdhc_standard_init(dev);
	if (ret != 0) {
		return ret;
	}

	/*
	 * IP limitation: SDCLK Frequency Select shall not be zero while High Speed Enable is
	 * set. Zero is selected for an SD clock at or above the clock the divider is fed with,
	 * so limit the SD clock to half of that.
	 */
	divider_clock = (uint64_t)sdhc_standard_base_clock_get(dev) *
			(props->host_caps.clk_multiplier + 1U);
	props->f_max = (uint32_t)MIN((uint64_t)props->f_max, divider_clock / 2U);

	cfg->irq_config_func(dev);

	return 0;
}

static DEVICE_API(sdhc, sdhc_mchp_api) = {
	.reset = sdhc_standard_reset,
	.request = sdhc_standard_request,
	.set_io = sdhc_standard_set_io,
	.get_card_present = sdhc_standard_get_card_present,
	.card_busy = sdhc_standard_card_busy,
	.get_host_props = sdhc_standard_get_host_props,
	.enable_interrupt = sdhc_standard_enable_interrupt,
	.disable_interrupt = sdhc_standard_disable_interrupt,
};

/* Per-instance ADMA2 descriptor table and runtime data. */
#define SDHC_MCHP_DATA_DEFN(n)                                                                     \
	static uint8_t __aligned(4) sdhc_mchp_adma2_table_##n[SDHC_MCHP_ADMA2_TABLE_SIZE];         \
	static struct sdhc_standard_host_common_data sdhc_mchp_data_##n = {                        \
		.programmable_clock = true,                                                        \
		.adma2_table = sdhc_mchp_adma2_table_##n,                                          \
		.adma2_table_size = sizeof(sdhc_mchp_adma2_table_##n),                             \
	}

#define SDHC_MCHP_CONFIG_DEFN(n)                                                                   \
	static const struct sdhc_mchp_cfg sdhc_mchp_cfg_##n = {                                    \
		.common = SDHC_STANDARD_COMMON_CONFIG_DT_INST_INIT(n, NULL),                       \
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                                         \
		.sdhc_clock.clock_dev = DEVICE_DT_GET(DT_PARENT(DT_INST_CLOCKS_CTLR(n))),          \
		.sdhc_clock.mclk_sys =                                                             \
			(void *)(uintptr_t)DT_INST_CLOCKS_CELL_BY_NAME(n, mclk, subsystem),        \
		.sdhc_clock.gclk_sys =                                                             \
			(void *)(uintptr_t)DT_INST_CLOCKS_CELL_BY_NAME(n, gclk, subsystem),        \
		.sdhc_clock.gclk_slow_sys =                                                        \
			(void *)(uintptr_t)DT_INST_CLOCKS_CELL_BY_NAME(n, gclk_slow, subsystem),   \
		.irq_config_func = sdhc_mchp_irq_config_##n,                                       \
	}

#define MCHP_SDHC_IRQ_CONNECT(n, m)                                                                \
	do {                                                                                       \
		IRQ_CONNECT(DT_INST_IRQ_BY_IDX(n, m, irq), DT_INST_IRQ_BY_IDX(n, m, priority),     \
			    sdhc_standard_isr, DEVICE_DT_INST_GET(n), 0);                          \
		irq_enable(DT_INST_IRQ_BY_IDX(n, m, irq));                                         \
	} while (false)

#define SDHC_MCHP_IRQ_HANDLER(n)                                                                   \
	static void sdhc_mchp_irq_config_##n(const struct device *dev)                             \
	{                                                                                          \
		MCHP_SDHC_IRQ_CONNECT(n, 0);                                                       \
	}

#define SDHC_MCHP_DEVICE_INIT(n)                                                                   \
	PINCTRL_DT_INST_DEFINE(n);                                                                 \
	static void sdhc_mchp_irq_config_##n(const struct device *dev);                            \
	SDHC_MCHP_DATA_DEFN(n);                                                                    \
	SDHC_MCHP_CONFIG_DEFN(n);                                                                  \
	DEVICE_DT_INST_DEFINE(n, sdhc_mchp_init, NULL, &sdhc_mchp_data_##n, &sdhc_mchp_cfg_##n,    \
			      POST_KERNEL, CONFIG_SDHC_INIT_PRIORITY, &sdhc_mchp_api);             \
	SDHC_MCHP_IRQ_HANDLER(n)

DT_INST_FOREACH_STATUS_OKAY(SDHC_MCHP_DEVICE_INIT)
