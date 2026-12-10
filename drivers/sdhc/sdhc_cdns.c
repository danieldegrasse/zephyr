/*
 * Copyright (C) 2023 Intel Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT cdns_sdhc

#include <zephyr/drivers/sdhc.h>
#include <zephyr/logging/log.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/reset.h>

#include "sdhc_standard_core.h"
#include "sdhc_cdns_ll.h"

#define COMBOPHY_ADDR_MASK	0x0000FFFFU

/* Time for the card detection to settle after the controller reset */
#define SDHC_CDNS_CARD_DETECT_DELAY_US	100000U

LOG_MODULE_REGISTER(sdhc_cdns, CONFIG_SDHC_LOG_LEVEL);

struct sdhc_cdns_config {
	/* Standard host configuration: SRS registers, shall be the first member */
	struct sdhc_standard_host_common_config host;
	/* Physical address of the HRS registers, the start of "reg_base" */
	uintptr_t hrs_addr;
	/* Address of the combo PHY registers on the HRS04 access port */
	uint32_t combophy;
	/* Clock rate for host */
	uint32_t clk_rate;
	/* run time device structure */
	const struct device *cdns_clk_dev;
	/* type to identify a clock controller sub-system */
	clock_control_subsys_t clkid;
	/* Reset controller device configuration. */
	const struct reset_dt_spec reset_sdmmc;
	const struct reset_dt_spec reset_sdmmcocp;
	const struct reset_dt_spec reset_softphy;
};

struct sdhc_cdns_data {
	/* Standard host data, shall be the first member */
	struct sdhc_standard_host_common_data host;
	/* Address of the HRS registers */
	mm_reg_t hrs_base;
};

static int sdhc_cdns_init(const struct device *dev)
{
	struct sdhc_cdns_data *const data = dev->data;
	const struct sdhc_cdns_config *sdhc_config = dev->config;
	struct sdhc_host_props *props = &data->host.props;
	uint32_t clk_rate;
	int ret;

	/* HRS reg base */
	device_map(&data->hrs_base, sdhc_config->hrs_addr, SDHC_CDNS_SRS_OFFSET,
		   K_MEM_CACHE_NONE);

	/* clock setting */
	if (sdhc_config->clk_rate == 0U) {
		if (!device_is_ready(sdhc_config->cdns_clk_dev)) {
			LOG_ERR("Clock controller device is not ready");
			return -EINVAL;
		}

		ret = clock_control_get_rate(sdhc_config->cdns_clk_dev,
			sdhc_config->clkid, &clk_rate);

		if (ret != 0) {
			return ret;
		}
	} else {
		clk_rate = sdhc_config->clk_rate;
	}

	/*
	 * sdmclk is the base clock of the SD clock divider. It also clocks the data
	 * timeout counter, which expires after t_sdmclk * 2^(13 + 2 + DTCV).
	 */
	data->host.base_clock_hz = clk_rate;
	data->host.timeout_clock_hz = clk_rate;

	/* resetting the lines */
	if (sdhc_config->reset_sdmmc.dev != NULL) {
		if (!device_is_ready(sdhc_config->reset_sdmmc.dev) ||
			!device_is_ready(sdhc_config->reset_sdmmcocp.dev) ||
			!device_is_ready(sdhc_config->reset_softphy.dev)) {
			LOG_ERR("Reset device not found");
			return -ENODEV;
		}

		ret = reset_line_toggle(sdhc_config->reset_softphy.dev,
			sdhc_config->reset_softphy.id);
		if (ret != 0) {
			LOG_ERR("Softphy Reset failed");
			return ret;
		}

		ret = reset_line_toggle(sdhc_config->reset_sdmmc.dev,
			sdhc_config->reset_sdmmc.id);
		if (ret != 0) {
			LOG_ERR("sdmmc Reset failed");
			return ret;
		}

		ret = reset_line_toggle(sdhc_config->reset_sdmmcocp.dev,
			sdhc_config->reset_sdmmcocp.id);
		if (ret != 0) {
			LOG_ERR("sdmmcocp Reset failed");
			return ret;
		}
	}

	/* SRS reg base, Software Reset For All and the standard register setup */
	sdhc_standard_host_init(dev);

	ret = sdhc_standard_init(dev);
	if (ret != 0) {
		LOG_ERR("Host controller reset failed");
		return ret;
	}

	/* Combo PHY and HRS I/O delay register initialisation */
	ret = sdhc_cdns_phy_init(data->hrs_base, sdhc_config->combophy);
	if (ret != 0) {
		LOG_ERR("PHY initialization failed");
		return ret;
	}

	/*
	 * The PHY is only set up for the default speed mode at 3.3V, so the faster modes
	 * of the Capabilities register are not advertised.
	 */
	props->f_min = SDMMC_CLOCK_400KHZ;
	props->f_max = SD_CLOCK_25MHZ;
	props->host_caps.vol_330_support = 1;
	props->host_caps.high_spd_support = 0;
	props->host_caps.sdr50_support = 0;
	props->host_caps.sdr104_support = 0;
	props->host_caps.ddr50_support = 0;

	/* Card Inserted is valid once the card detection is debounced */
	if (!WAIT_FOR((sdhc_standard_read32(dev, SDHC_REG_PRESENT_STATE) &
		       SDHC_PRESENT_STATE_CARD_STABLE) != 0U,
		      SDHC_CDNS_CARD_DETECT_DELAY_US, k_msleep(1))) {
		LOG_WRN("Card detection is not stable");
	}

	return 0;
}

static DEVICE_API(sdhc, sdhc_cdns_api) = {
	.request = sdhc_standard_request,
	.set_io = sdhc_standard_set_io,
	.get_host_props = sdhc_standard_get_host_props,
	.get_card_present = sdhc_standard_get_card_present,
	.reset = sdhc_standard_reset,
	.card_busy = sdhc_standard_card_busy,
	.enable_interrupt = sdhc_standard_enable_interrupt,
	.disable_interrupt = sdhc_standard_disable_interrupt,
};

#define SDHC_CDNS_CLOCK_RATE_INIT(inst) \
		COND_CODE_1(DT_INST_NODE_HAS_PROP(inst, clock_frequency), \
			( \
				.clk_rate = DT_INST_PROP(inst, clock_frequency), \
				.cdns_clk_dev = NULL, \
				.clkid = (clock_control_subsys_t)0, \
			), \
			( \
				.clk_rate = 0, \
				.cdns_clk_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(inst)), \
				.clkid = (clock_control_subsys_t)DT_INST_CLOCKS_CELL(inst, clkid), \
			) \
		)

#define SDHC_CDNS_RESET_SPEC_INIT(inst) \
	.reset_sdmmc = RESET_DT_SPEC_INST_GET_BY_IDX(inst, 0),	\
	.reset_sdmmcocp = RESET_DT_SPEC_INST_GET_BY_IDX(inst, 1),\
	.reset_softphy = RESET_DT_SPEC_INST_GET_BY_IDX(inst, 2),

#define SDHC_CDNS_INIT(inst)						\
	static uint8_t __aligned(4) sdhc_cdns_adma2_table_##inst	\
		[CONFIG_CDNS_DESC_COUNT * sizeof(struct sdhc_adma2_desc64)]; \
									\
	static const struct sdhc_cdns_config sdhc_cdns_config_##inst = {\
		.host = SDHC_STANDARD_COMMON_CONFIG_DT_INST_INIT_REG(inst, NULL, \
			DT_INST_REG_ADDR_BY_NAME(inst, reg_base) +	\
				SDHC_CDNS_SRS_OFFSET,			\
			DT_INST_REG_SIZE_BY_NAME(inst, reg_base) -	\
				SDHC_CDNS_SRS_OFFSET),			\
		.hrs_addr = DT_INST_REG_ADDR_BY_NAME(inst, reg_base),	\
		.combophy = DT_INST_REG_ADDR_BY_NAME(inst, combo_phy) &	\
				COMBOPHY_ADDR_MASK,			\
		SDHC_CDNS_CLOCK_RATE_INIT(inst)				\
		IF_ENABLED(DT_INST_NODE_HAS_PROP(inst, resets),		\
			(SDHC_CDNS_RESET_SPEC_INIT(inst)))	\
	};								\
	static struct sdhc_cdns_data sdhc_cdns_data_##inst = {		\
		.host = {						\
			.adma2_table = sdhc_cdns_adma2_table_##inst,	\
			.adma2_table_size =				\
				sizeof(sdhc_cdns_adma2_table_##inst),	\
			/* The binding has no interrupt */		\
			.polling = true,				\
		},							\
	};								\
	DEVICE_DT_INST_DEFINE(inst,					\
			&sdhc_cdns_init,				\
			NULL,						\
			&sdhc_cdns_data_##inst,				\
			&sdhc_cdns_config_##inst,			\
			POST_KERNEL,					\
			CONFIG_SDHC_INIT_PRIORITY,			\
			&sdhc_cdns_api);

DT_INST_FOREACH_STATUS_OKAY(SDHC_CDNS_INIT)
