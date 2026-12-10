/*
 * Copyright (c) 2024 Analog Devices, Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT adi_max32_sdhc

#include <errno.h>
#include <zephyr/drivers/clock_control/adi_max32_clock_control.h>
#include <zephyr/drivers/sdhc.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/irq.h>
#include <zephyr/sys/util.h>
#include <zephyr/sys/util_macro.h>
#include <zephyr/logging/log.h>
#include <zephyr/kernel.h>

#include "sdhc_standard_core.h"

LOG_MODULE_REGISTER(sdhc_max32, CONFIG_SDHC_LOG_LEVEL);

/*
 * Base clock of the SD clock divider: the Capabilities register does not provide it.
 * todo: the division is 4 instead of 2 when GCR_PCLK_DIV.sdhcfrq is set.
 */
#define SDHC_CLOCK (ADI_MAX32_CLK_IPO_FREQ / 2)

/* One ADMA2 descriptor line transfers up to 64 KiB; longer transfers use the Buffer Data Port */
#define SDHC_MAX32_ADMA2_LINES 16U

struct sdhc_max32_data {
	struct sdhc_standard_host_common_data common;
};

/* SDHC configuration. */
struct sdhc_max32_config {
	struct sdhc_standard_host_common_config common;
	void (*irq_func)(void);
	const struct pinctrl_dev_config *pcfg;
	const struct device *clock;
	struct max32_perclk perclk;
};

static int sdhc_max32_init(const struct device *dev)
{
	const struct sdhc_max32_config *sdhc_config = dev->config;
	struct sdhc_host_props *props = &DEV_DATA(dev)->props;
	int ret;

	ret = pinctrl_apply_state(sdhc_config->pcfg, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		LOG_ERR("Pinctrl apply error:%d", ret);
		return ret;
	}

	ret = clock_control_on(sdhc_config->clock, (clock_control_subsys_t)&sdhc_config->perclk);
	if (ret != 0) {
		LOG_ERR("Clock control on error:%d", ret);
		return ret;
	}

	sdhc_standard_host_init(dev);

	ret = sdhc_standard_init(dev);
	if (ret != 0) {
		LOG_ERR("Controller init error:%d", ret);
		return ret;
	}

	/* The SD clock is the base clock divided by 1, or by 2 * N with N up to 1023 */
	props->f_min = DIV_ROUND_UP(SDHC_CLOCK, 2U * SDHC_CLOCK_DIV_MAX_10BIT);
	props->f_max = SDHC_CLOCK;

	/*
	 * The controller reports 3.0V and 1.8V support, but it does not control a supply: the
	 * card is always supplied with 3.3V, and the signal voltage is the supply of the pins
	 * selected with pinctrl.
	 */
	props->host_caps.vol_300_support = false;
	props->host_caps.vol_180_support = false;

	if (sdhc_config->irq_func != NULL) {
		sdhc_config->irq_func();
	}

	/*
	 * note: init delay, without it applications fail. 5ms found empirically.
	 * todo: investigate why fails, see if it can be removed via polling a register bit etc.
	 */
	k_sleep(K_MSEC(5));

	return 0;
}

static DEVICE_API(sdhc, sdhc_max32_driver_api) = {
	.reset = sdhc_standard_reset,
	.request = sdhc_standard_request,
	.set_io = sdhc_standard_set_io,
	.get_card_present = sdhc_standard_get_card_present,
	.execute_tuning = sdhc_standard_execute_tuning,
	.card_busy = sdhc_standard_card_busy,
	.get_host_props = sdhc_standard_get_host_props,
	.enable_interrupt = sdhc_standard_enable_interrupt,
	.disable_interrupt = sdhc_standard_disable_interrupt,
};

#define SDHC_MAX32_IRQ_FUNC(_num)                                                                  \
	static void sdhc_max32_irq_func_##_num(void)                                               \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQN(_num), DT_INST_IRQ(_num, priority), sdhc_standard_isr,    \
			    DEVICE_DT_INST_GET(_num), 0);                                          \
		irq_enable(DT_INST_IRQN(_num));                                                    \
	}

/* The interrupt status is polled when the instance has no interrupt */
#define DEFINE_SDHC_MAX32(_num)                                                                    \
	PINCTRL_DT_INST_DEFINE(_num);                                                              \
	IF_ENABLED(DT_INST_IRQ_HAS_IDX(_num, 0), (SDHC_MAX32_IRQ_FUNC(_num)))                      \
	static uint8_t sdhc_max32_adma2_table_##_num[SDHC_MAX32_ADMA2_LINES *                      \
						     sizeof(struct sdhc_adma2_desc)] __aligned(4); \
	static struct sdhc_max32_data sdhc_max32_data_##_num = {                                   \
		.common = {                                                                        \
			.base_clock_hz = SDHC_CLOCK,                                               \
			.adma2_table = sdhc_max32_adma2_table_##_num,                              \
			.adma2_table_size = sizeof(sdhc_max32_adma2_table_##_num),                 \
			.polling = !DT_INST_IRQ_HAS_IDX(_num, 0),                                  \
		},                                                                                 \
	};                                                                                         \
	static const struct sdhc_max32_config sdhc_max32_config_##_num = {                         \
		.common = SDHC_STANDARD_COMMON_CONFIG_DT_INST_INIT(_num, NULL),                    \
		.irq_func = COND_CODE_1(DT_INST_IRQ_HAS_IDX(_num, 0),                              \
					(sdhc_max32_irq_func_##_num), (NULL)),                     \
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(_num),                                      \
		.clock = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(_num)),                                 \
		.perclk.bus = DT_INST_CLOCKS_CELL(_num, offset),                                   \
		.perclk.bit = DT_INST_CLOCKS_CELL(_num, bit),                                      \
	};                                                                                         \
	DEVICE_DT_INST_DEFINE(_num, sdhc_max32_init, NULL, &sdhc_max32_data_##_num,                \
			      &sdhc_max32_config_##_num, POST_KERNEL, 2, &sdhc_max32_driver_api);

DT_INST_FOREACH_STATUS_OKAY(DEFINE_SDHC_MAX32)
