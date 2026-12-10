/*
 * Copyright (C) 2023 Intel Corporation
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_SDHC_SDHC_CDNS_LL_H_
#define ZEPHYR_DRIVERS_SDHC_SDHC_CDNS_LL_H_

#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>
#include <zephyr/types.h>

/* HRS09 */
#define CDNS_HRS09_PHY_SW_RESET		BIT(0)
#define CDNS_HRS09_PHY_INIT_COMP	BIT(1)
#define CDNS_HRS09_EXT_RD_MODE(x)	((x) << 2)
#define CDNS_HRS09_EXTENDED_WR(x)	((x) << 3)
#define CDNS_HRS09_RDCMD_EN(x)		((x) << 15)
#define CDNS_HRS09_RDDATA_EN(x)		((x) << 16)

/* CMD_DATA_OUTPUT */
#define SDHC_CDNS_HRS16			0x40

/* Combo PHY */
#define PHY_DQ_TIMING_REG		0x0
#define PHY_DQS_TIMING_REG		0x04
#define PHY_GATE_LPBK_CTRL_REG		0x08
#define PHY_DLL_MASTER_CTRL_REG		0x0C
#define PHY_DLL_SLAVE_CTRL_REG		0x10
#define PHY_CTRL_REG			0x80

#define PERIPHERAL_SDMMC_MASK		0x60
#define PERIPHERAL_SDMMC_OFFSET		6
#define DFI_INTF_MASK			0x1

/* PHY_DQS_TIMING_REG */
#define CP_USE_EXT_LPBK_DQS(x)		(x << 22)
#define CP_USE_LPBK_DQS(x)		(x << 21)
#define CP_USE_PHONY_DQS(x)		(x << 20)
#define CP_USE_PHONY_DQS_CMD(x)		(x << 19)

/* PHY_GATE_LPBK_CTRL_REG */
#define CP_SYNC_METHOD(x)		((x) << 31)
#define CP_SW_HALF_CYCLE_SHIFT(x)	((x) << 28)
#define CP_RD_DEL_SEL(x)		((x) << 19)
#define CP_UNDERRUN_SUPPRESS(x)		((x) << 18)
#define CP_GATE_CFG_ALWAYS_ON(x)	((x) << 6)

/* PHY_DLL_MASTER_CTRL_REG */
#define CP_DLL_BYPASS_MODE(x)		((x) << 23)
#define CP_DLL_START_POINT(x)		((x) << 0)

/* PHY_DLL_SLAVE_CTRL_REG */
#define CP_READ_DQS_CMD_DELAY(x)	((x) << 24)
#define CP_CLK_WRDQS_DELAY(x)		((x) << 16)
#define CP_CLK_WR_DELAY(x)		((x) << 8)
#define CP_READ_DQS_DELAY(x)		(x)

/* PHY_DQ_TIMING_REG */
#define CP_IO_MASK_ALWAYS_ON(x)		((x) << 31)
#define CP_IO_MASK_END(x)		((x) << 27)
#define CP_IO_MASK_START(x)		((x) << 24)
#define CP_DATA_SELECT_OE_END(x)	(x)

/* PHY access port */
#define SDHC_CDNS_HRS04			0x10
#define CDNS_HRS04_ADDR			GENMASK(5, 0)

/* PHY data access port */
#define SDHC_CDNS_HRS05			0x14

/* eMMC control registers */
#define SDHC_CDNS_HRS06			0x18

/* PHY_CTRL_REG */
#define CP_PHONY_DQS_TIMING_MASK	0x3F
#define CP_PHONY_DQS_TIMING_SHIFT	4

/* SRS: standard SD host controller register set */
#define SDHC_CDNS_SRS_OFFSET		0x200

/* HRS07 - IO Delay Information Register */
#define SDHC_CDNS_HRS07			0x1c
#define CDNS_HRS07_IDELAY_VAL(x)	(x)
#define CDNS_HRS07_RW_COMPENSATE(x)	((x) << 16)

/* HRS09 - PHY Control and Status Register */
#define SDHC_CDNS_HRS09			0x24

/* HRS10 - Host Controller SDCLK start point adjustment */
#define SDHC_CDNS_HRS10			0x28

/* HCSDCLKADJ DATA; DDR Mode */
#define SDHC_HRS10_HCSDCLKADJ(x)	((x) << 16)

/* HRS16 */
#define CDNS_HRS16_WRCMD0_DLY(x)        (x)
#define CDNS_HRS16_WRCMD1_DLY(x)        ((x) << 4)
#define CDNS_HRS16_WRDATA0_DLY(x)       ((x) << 8)
#define CDNS_HRS16_WRDATA1_DLY(x)       ((x) << 12)
#define CDNS_HRS16_WRCMD0_SDCLK_DLY(x)  ((x) << 16)
#define CDNS_HRS16_WRCMD1_SDCLK_DLY(x)  ((x) << 20)
#define CDNS_HRS16_WRDATA0_SDCLK_DLY(x) ((x) << 24)
#define CDNS_HRS16_WRDATA1_SDCLK_DLY(x) ((x) << 28)

/* Combo Phy reg */
struct sdhc_cdns_combo_phy {
	uint32_t	cp_clk_wr_delay;
	uint32_t	cp_clk_wrdqs_delay;
	uint32_t	cp_data_select_oe_end;
	uint32_t	cp_dll_bypass_mode;
	uint32_t	cp_dll_locked_mode;
	uint32_t	cp_dll_start_point;
	uint32_t	cp_gate_cfg_always_on;
	uint32_t	cp_io_mask_always_on;
	uint32_t	cp_io_mask_end;
	uint32_t	cp_io_mask_start;
	uint32_t	cp_rd_del_sel;
	uint32_t	cp_read_dqs_cmd_delay;
	uint32_t	cp_read_dqs_delay;
	uint32_t	cp_sw_half_cycle_shift;
	uint32_t	cp_sync_method;
	uint32_t	cp_underrun_suppress;
	uint32_t	cp_use_ext_lpbk_dqs;
	uint32_t	cp_use_lpbk_dqs;
	uint32_t	cp_use_phony_dqs;
	uint32_t	cp_use_phony_dqs_cmd;
};

/* sdmmc reg */
struct sdhc_cdns_sdmmc {
	uint32_t	sdhc_extended_rd_mode;
	uint32_t	sdhc_extended_wr_mode;
	uint32_t	sdhc_hcsdclkadj;
	uint32_t	sdhc_idelay_val;
	uint32_t	sdhc_rdcmd_en;
	uint32_t	sdhc_rddata_en;
	uint32_t	sdhc_rw_compensate;
	uint32_t	sdhc_sdcfsh;
	uint32_t	sdhc_sdcfsl;
	uint32_t	sdhc_wrcmd0_dly;
	uint32_t	sdhc_wrcmd0_sdclk_dly;
	uint32_t	sdhc_wrcmd1_dly;
	uint32_t	sdhc_wrcmd1_sdclk_dly;
	uint32_t	sdhc_wrdata0_dly;
	uint32_t	sdhc_wrdata0_sdclk_dly;
	uint32_t	sdhc_wrdata1_dly;
	uint32_t	sdhc_wrdata1_sdclk_dly;
};

/**
 * @brief Program the combo PHY and the HRS I/O delay registers.
 *
 * The values are valid for the SD default speed mode.
 *
 * @param reg_base Address of the HRS registers.
 * @param combophy Address of the combo PHY registers on the HRS04 access port.
 *
 * @retval 0 The PHY is initialized.
 * @retval -ENXIO A PHY register did not accept its value.
 */
int sdhc_cdns_phy_init(mm_reg_t reg_base, uint32_t combophy);

#endif /* ZEPHYR_DRIVERS_SDHC_SDHC_CDNS_LL_H_ */
