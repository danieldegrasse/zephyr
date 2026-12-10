/*
 * Copyright (C) 2023 Intel Corporation
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stddef.h>
#include "sdhc_cdns_ll.h"
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(sdhc_cdns_ll, CONFIG_SDHC_LOG_LEVEL);

/* Function to write general phy registers */
static int sdhc_cdns_write_phy_reg(uint32_t phy_reg_addr, uint32_t phy_reg_addr_value,
			uint32_t phy_reg_data, uint32_t phy_reg_data_value)
{
	uint32_t data = 0;

	/* Set PHY register address, write HRS04*/
	sys_write32(phy_reg_addr_value, phy_reg_addr);

	/* Set PHY register data, write HRS05 */
	sys_write32(phy_reg_data_value, phy_reg_data);
	data = sys_read32(phy_reg_data);

	if (data != phy_reg_data_value) {
		LOG_ERR("PHY_REG_DATA is not set properly");
		return -ENXIO;
	}

	return 0;
}

/*
 * Values are taken from IP documents and calc_setting.py script
 * with input value- mode sd_ds,
 * sdmclk 5000,
 * sdclk 10000,
 * iocell_input_delay 2500,
 * iocell_output_delay 2500 and
 * delay_element 24
 */
void cdns_sdhc_set_sdmmc_params(struct sdhc_cdns_combo_phy *sdhc_cdns_combo_phy_reg,
	struct sdhc_cdns_sdmmc *sdhc_cdns_sdmmc_reg)
{
	/* Values are taken by the reference of cadence IP documents */
	sdhc_cdns_combo_phy_reg->cp_clk_wr_delay = 0;
	sdhc_cdns_combo_phy_reg->cp_clk_wrdqs_delay = 0;
	sdhc_cdns_combo_phy_reg->cp_data_select_oe_end = 1;
	sdhc_cdns_combo_phy_reg->cp_dll_bypass_mode = 1;
	sdhc_cdns_combo_phy_reg->cp_dll_locked_mode = 3;
	sdhc_cdns_combo_phy_reg->cp_dll_start_point = 4;
	sdhc_cdns_combo_phy_reg->cp_gate_cfg_always_on = 1;
	sdhc_cdns_combo_phy_reg->cp_io_mask_always_on = 0;
	sdhc_cdns_combo_phy_reg->cp_io_mask_end = 2;
	sdhc_cdns_combo_phy_reg->cp_io_mask_start = 0;
	sdhc_cdns_combo_phy_reg->cp_rd_del_sel = 52;
	sdhc_cdns_combo_phy_reg->cp_read_dqs_cmd_delay = 0;
	sdhc_cdns_combo_phy_reg->cp_read_dqs_delay = 0;
	sdhc_cdns_combo_phy_reg->cp_sw_half_cycle_shift = 0;
	sdhc_cdns_combo_phy_reg->cp_sync_method = 1;
	sdhc_cdns_combo_phy_reg->cp_underrun_suppress = 1;
	sdhc_cdns_combo_phy_reg->cp_use_ext_lpbk_dqs = 1;
	sdhc_cdns_combo_phy_reg->cp_use_lpbk_dqs = 1;
	sdhc_cdns_combo_phy_reg->cp_use_phony_dqs = 1;
	sdhc_cdns_combo_phy_reg->cp_use_phony_dqs_cmd = 1;

	sdhc_cdns_sdmmc_reg->sdhc_extended_rd_mode = 1;
	sdhc_cdns_sdmmc_reg->sdhc_extended_wr_mode = 1;
	sdhc_cdns_sdmmc_reg->sdhc_hcsdclkadj = 6;
	sdhc_cdns_sdmmc_reg->sdhc_idelay_val = 1;
	sdhc_cdns_sdmmc_reg->sdhc_rdcmd_en = 1;
	sdhc_cdns_sdmmc_reg->sdhc_rddata_en = 1;
	sdhc_cdns_sdmmc_reg->sdhc_rw_compensate = 10;
	sdhc_cdns_sdmmc_reg->sdhc_sdcfsh = 0;
	sdhc_cdns_sdmmc_reg->sdhc_sdcfsl = 1;
	sdhc_cdns_sdmmc_reg->sdhc_wrcmd0_dly = 1;
	sdhc_cdns_sdmmc_reg->sdhc_wrcmd0_sdclk_dly = 0;
	sdhc_cdns_sdmmc_reg->sdhc_wrcmd1_dly = 0;
	sdhc_cdns_sdmmc_reg->sdhc_wrcmd1_sdclk_dly = 0;
	sdhc_cdns_sdmmc_reg->sdhc_wrdata0_dly = 1;
	sdhc_cdns_sdmmc_reg->sdhc_wrdata0_sdclk_dly = 0;
	sdhc_cdns_sdmmc_reg->sdhc_wrdata1_dly = 0;
	sdhc_cdns_sdmmc_reg->sdhc_wrdata1_sdclk_dly = 0;
}

/* Phy register programming for phy init */
static int sdhc_cdns_program_phy_reg(mm_reg_t reg_base, uint32_t combophy,
	struct sdhc_cdns_combo_phy *sdhc_cdns_combo_phy_reg,
	struct sdhc_cdns_sdmmc *sdhc_cdns_sdmmc_reg)
{
	uint32_t value = 0;
	int ret = 0;

	/*
	 * program PHY_DQS_TIMING_REG
	 * This register controls the DQS related timing
	 */
	value = (CP_USE_EXT_LPBK_DQS(sdhc_cdns_combo_phy_reg->cp_use_ext_lpbk_dqs))
		| (CP_USE_LPBK_DQS(sdhc_cdns_combo_phy_reg->cp_use_lpbk_dqs))
		| (CP_USE_PHONY_DQS(sdhc_cdns_combo_phy_reg->cp_use_phony_dqs))
		| (CP_USE_PHONY_DQS_CMD(sdhc_cdns_combo_phy_reg->cp_use_phony_dqs_cmd));
	ret = sdhc_cdns_write_phy_reg(reg_base + SDHC_CDNS_HRS04,
			combophy + PHY_DQS_TIMING_REG, reg_base + SDHC_CDNS_HRS05, value);
	if (ret != 0U) {
		LOG_ERR("Error in PHY_DQS_TIMING_REG programming");
		return ret;
	}

	/*
	 * program PHY_GATE_LPBK_CTRL_REG
	 * This register controls the gate and loopback control related timing.
	 */
	value = (CP_SYNC_METHOD(sdhc_cdns_combo_phy_reg->cp_sync_method))
		| (CP_SW_HALF_CYCLE_SHIFT(sdhc_cdns_combo_phy_reg->cp_sw_half_cycle_shift))
		| (CP_RD_DEL_SEL(sdhc_cdns_combo_phy_reg->cp_rd_del_sel))
		| (CP_UNDERRUN_SUPPRESS(sdhc_cdns_combo_phy_reg->cp_underrun_suppress))
		| (CP_GATE_CFG_ALWAYS_ON(sdhc_cdns_combo_phy_reg->cp_gate_cfg_always_on));
	ret = sdhc_cdns_write_phy_reg(reg_base + SDHC_CDNS_HRS04,
			combophy + PHY_GATE_LPBK_CTRL_REG, reg_base + SDHC_CDNS_HRS05, value);
	if (ret != 0U) {
		LOG_ERR("Error in PHY_GATE_LPBK_CTRL_REG programming");
		return ret;
	}

	/*
	 * program PHY_DLL_MASTER_CTRL_REG
	 * This register holds the control for the Master DLL logic.
	 */
	value = (CP_DLL_BYPASS_MODE(sdhc_cdns_combo_phy_reg->cp_dll_bypass_mode))
			| (CP_DLL_START_POINT(sdhc_cdns_combo_phy_reg->cp_dll_start_point));
	ret = sdhc_cdns_write_phy_reg(reg_base + SDHC_CDNS_HRS04,
			combophy + PHY_DLL_MASTER_CTRL_REG, reg_base + SDHC_CDNS_HRS05, value);
	if (ret != 0U) {
		LOG_ERR("Error in PHY_DLL_MASTER_CTRL_REG programming");
		return ret;
	}

	/*
	 * program PHY_DLL_SLAVE_CTRL_REG
	 * This register holds the control for the slave DLL logic.
	 */
	value = (CP_READ_DQS_CMD_DELAY(sdhc_cdns_combo_phy_reg->cp_read_dqs_cmd_delay))
		| (CP_CLK_WRDQS_DELAY(sdhc_cdns_combo_phy_reg->cp_clk_wrdqs_delay))
		| (CP_CLK_WR_DELAY(sdhc_cdns_combo_phy_reg->cp_clk_wr_delay))
		| (CP_READ_DQS_DELAY(sdhc_cdns_combo_phy_reg->cp_read_dqs_delay));
	ret = sdhc_cdns_write_phy_reg(reg_base + SDHC_CDNS_HRS04,
			combophy + PHY_DLL_SLAVE_CTRL_REG, reg_base + SDHC_CDNS_HRS05, value);
	if (ret != 0U) {
		LOG_ERR("Error in PHY_DLL_SLAVE_CTRL_REG programming");
		return ret;
	}

	/*
	 * program PHY_CTRL_REG
	 * This register handles the global control settings for the PHY.
	 */
	sys_write32(combophy + PHY_CTRL_REG, reg_base + SDHC_CDNS_HRS04);
	value = sys_read32(reg_base + SDHC_CDNS_HRS05);

	/* phony_dqs_timing=0 */
	value &= ~(CP_PHONY_DQS_TIMING_MASK << CP_PHONY_DQS_TIMING_SHIFT);
	sys_write32(value, reg_base + SDHC_CDNS_HRS05);

	/* switch off DLL_RESET */
	do {
		value = sys_read32(reg_base + SDHC_CDNS_HRS09);
		value |= CDNS_HRS09_PHY_SW_RESET;
		sys_write32(value, reg_base + SDHC_CDNS_HRS09);
		value = sys_read32(reg_base + SDHC_CDNS_HRS09);
	/* polling PHY_INIT_COMPLETE */
	} while ((value & CDNS_HRS09_PHY_INIT_COMP) != CDNS_HRS09_PHY_INIT_COMP);

	/*
	 * program PHY_DQ_TIMING_REG
	 * This register controls the DQ related timing.
	 */
	sdhc_cdns_combo_phy_reg->cp_io_mask_end = 0U;
	value = (CP_IO_MASK_ALWAYS_ON(sdhc_cdns_combo_phy_reg->cp_io_mask_always_on))
		| (CP_IO_MASK_END(sdhc_cdns_combo_phy_reg->cp_io_mask_end))
		| (CP_IO_MASK_START(sdhc_cdns_combo_phy_reg->cp_io_mask_start))
		| (CP_DATA_SELECT_OE_END(sdhc_cdns_combo_phy_reg->cp_data_select_oe_end));

	ret = sdhc_cdns_write_phy_reg(reg_base + SDHC_CDNS_HRS04,
			combophy + PHY_DQ_TIMING_REG, reg_base + SDHC_CDNS_HRS05, value);
	if (ret != 0U) {
		LOG_ERR("Error in PHY_DQ_TIMING_REG programming");
		return ret;
	}
	return 0;
}

/* Programming HRS register for initialisation */
static int sdhc_cdns_init_hrs_io(mm_reg_t reg_base,
	struct sdhc_cdns_combo_phy *sdhc_cdns_combo_phy_reg,
	struct sdhc_cdns_sdmmc *sdhc_cdns_sdmmc_reg)
{
	uint32_t value = 0;
	int ret = 0;

	/*
	 * program HRS09, register 42
	 * PHY Control and Status Register
	 */
	value = (CDNS_HRS09_RDDATA_EN(sdhc_cdns_sdmmc_reg->sdhc_rddata_en))
		| (CDNS_HRS09_RDCMD_EN(sdhc_cdns_sdmmc_reg->sdhc_rdcmd_en))
		| (CDNS_HRS09_EXTENDED_WR(sdhc_cdns_sdmmc_reg->sdhc_extended_wr_mode))
		| (CDNS_HRS09_EXT_RD_MODE(sdhc_cdns_sdmmc_reg->sdhc_extended_rd_mode));
	sys_write32(value, reg_base + SDHC_CDNS_HRS09);

	/*
	 * program HRS10, register 43
	 * Host Controller SDCLK start point adjustment
	 */
	value = (SDHC_HRS10_HCSDCLKADJ(sdhc_cdns_sdmmc_reg->sdhc_hcsdclkadj));
	sys_write32(value, reg_base + SDHC_CDNS_HRS10);

	/*
	 * program HRS16, register 48
	 * CMD/DAT output delay
	 */
	value = (CDNS_HRS16_WRDATA1_SDCLK_DLY(sdhc_cdns_sdmmc_reg->sdhc_wrdata1_sdclk_dly))
		| (CDNS_HRS16_WRDATA0_SDCLK_DLY(sdhc_cdns_sdmmc_reg->sdhc_wrdata0_sdclk_dly))
		| (CDNS_HRS16_WRCMD1_SDCLK_DLY(sdhc_cdns_sdmmc_reg->sdhc_wrcmd1_sdclk_dly))
		| (CDNS_HRS16_WRCMD0_SDCLK_DLY(sdhc_cdns_sdmmc_reg->sdhc_wrcmd0_sdclk_dly))
		| (CDNS_HRS16_WRDATA1_DLY(sdhc_cdns_sdmmc_reg->sdhc_wrdata1_dly))
		| (CDNS_HRS16_WRDATA0_DLY(sdhc_cdns_sdmmc_reg->sdhc_wrdata0_dly))
		| (CDNS_HRS16_WRCMD1_DLY(sdhc_cdns_sdmmc_reg->sdhc_wrcmd1_dly))
		| (CDNS_HRS16_WRCMD0_DLY(sdhc_cdns_sdmmc_reg->sdhc_wrcmd0_dly));
	sys_write32(value, reg_base + SDHC_CDNS_HRS16);

	/*
	 * program HRS07, register 40
	 * IO Delay Information Register
	 */
	value = (CDNS_HRS07_RW_COMPENSATE(sdhc_cdns_sdmmc_reg->sdhc_rw_compensate))
		| (CDNS_HRS07_IDELAY_VAL(sdhc_cdns_sdmmc_reg->sdhc_idelay_val));
	sys_write32(value, reg_base + SDHC_CDNS_HRS07);

	return ret;
}

int sdhc_cdns_phy_init(mm_reg_t reg_base, uint32_t combophy)
{
	struct sdhc_cdns_combo_phy sdhc_cdns_combo_phy_reg_info;
	struct sdhc_cdns_sdmmc sdhc_cdns_sdmmc_reg_info;
	int ret;

	cdns_sdhc_set_sdmmc_params(&sdhc_cdns_combo_phy_reg_info, &sdhc_cdns_sdmmc_reg_info);

	ret = sdhc_cdns_program_phy_reg(reg_base, combophy, &sdhc_cdns_combo_phy_reg_info,
					&sdhc_cdns_sdmmc_reg_info);
	if (ret != 0) {
		LOG_ERR("SoftPhy register configuration failed");
		return ret;
	}

	ret = sdhc_cdns_init_hrs_io(reg_base, &sdhc_cdns_combo_phy_reg_info,
				    &sdhc_cdns_sdmmc_reg_info);
	if (ret != 0) {
		LOG_ERR("Configuration for HRS IO reg failed");
		return ret;
	}

	return 0;
}
