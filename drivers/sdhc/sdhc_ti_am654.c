/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Texas Instruments
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT ti_am654_sdhci

#include <string.h>

#include <zephyr/drivers/sdhc.h>
#include <zephyr/drivers/regulator.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/sd/sd_spec.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>
#include <zephyr/sys/util_macro.h>
#include <zephyr/logging/log.h>
#include <zephyr/kernel.h>

#include "sdhc_standard_core.h"

LOG_MODULE_REGISTER(ti_am654_sdhc, CONFIG_SDHC_LOG_LEVEL);

struct ti_am654_ss_regs {
	uint8_t RESERVED_1[0x14];     /**< Reserved, offset: 0x00-0x14 */
	volatile uint32_t CTL_CFG_2;  /**< Controller Config 2, offset: 0x14 */
	uint8_t RESERVED_4[0xE8];     /**< Reserved, offset: 0x18-0x100 */
	volatile uint32_t PHY_CTRL_1; /**< PHY Control 1, offset: 0x100 */
	uint8_t RESERVED_2[0x08];     /**< Reserved, offset: 0x104-0x10C */
	volatile uint32_t PHY_CTRL_4; /**< PHY Control 4, offset: 0x10C */
	volatile uint32_t PHY_CTRL_5; /**< PHY Control 5, offset: 0x110 */
	uint8_t RESERVED_3[0x1C];     /**< Reserved, offset: 0x114-0x130 */
	volatile uint32_t PHY_STAT_1; /**< PHY Status 1, offset: 0x130 */
};

/* Controller Config 2 Register */
#define TI_AM654_CTL_CFG_2_SLOTTYPE GENMASK(31, 30)

/* PHY Control 1 Register */
#define TI_AM654_PHY_CTRL_1_IOMUX_ENABLE       BIT(31)
#define TI_AM654_PHY_CTRL_1_DR_TY              GENMASK(22, 20)
#define TI_AM654_PHY_CTRL_1_DR_TY_VAL_50_OHMS  (0x0)
#define TI_AM654_PHY_CTRL_1_DR_TY_VAL_33_OHMS  (0x1)
#define TI_AM654_PHY_CTRL_1_DR_TY_VAL_66_OHMS  (0x2)
#define TI_AM654_PHY_CTRL_1_DR_TY_VAL_100_OHMS (0x3)
#define TI_AM654_PHY_CTRL_1_DR_TY_VAL_40_OHMS  (0x4)
#define TI_AM654_PHY_CTRL_1_EN_RTRIM           BIT(16)
#define TI_AM654_PHY_CTRL_1_DLL_TRM_ICP        GENMASK(7, 4)
#define TI_AM654_PHY_CTRL_1_ENDLL              BIT(1)
#define TI_AM654_PHY_CTRL_1_PDB                BIT(0)

/* PHY Control 4 Register */
#define TI_AM654_PHY_CTRL_4_STRBSEL            GENMASK(31, 24)
#define TI_AM654_PHY_CTRL_4_STRBSEL_4BIT       GENMASK(27, 24)
#define TI_AM654_PHY_CTRL_4_OTAPDLYENA         BIT(20)
#define TI_AM654_PHY_CTRL_4_OTAPDLYSEL         GENMASK(15, 12)
#define TI_AM654_PHY_CTRL_4_ITAPCHGWIN         BIT(9)
#define TI_AM654_PHY_CTRL_4_ITAPDLYENA         BIT(8)
#define TI_AM654_PHY_CTRL_4_ITAPDLYSEL         GENMASK(4, 0)
#define TI_AM654_PHY_CTRL_4_ITAPDLYSEL_VAL_MAX (31)

/* PHY Control 5 Register */
#define TI_AM654_PHY_CTRL_5_SETDLYTXCLK            BIT(17)
#define TI_AM654_PHY_CTRL_5_SETDLYRXCLK            BIT(16)
#define TI_AM654_PHY_CTRL_5_FRQSEL                 GENMASK(10, 8)
#define TI_AM654_PHY_CTRL_5_FRQSEL_VAL_200_170_MHZ (0x0)
#define TI_AM654_PHY_CTRL_5_FRQSEL_VAL_170_140_MHZ (0x1)
#define TI_AM654_PHY_CTRL_5_FRQSEL_VAL_140_110_MHZ (0x2)
#define TI_AM654_PHY_CTRL_5_FRQSEL_VAL_110_80_MHZ  (0x3)
#define TI_AM654_PHY_CTRL_5_FRQSEL_VAL_80_50_MHZ   (0x4)
#define TI_AM654_PHY_CTRL_5_FRQSEL100              BIT(9)
#define TI_AM654_PHY_CTRL_5_FRQSEL50               BIT(8)
#define TI_AM654_PHY_CTRL_5_CLKBUFSEL              GENMASK(2, 0)

/* PHY Status 1 Register */
#define TI_AM654_PHY_STAT_1_CALDONE BIT(1)
#define TI_AM654_PHY_STAT_1_DLLRDY  BIT(0)

/*
 * Fields of the standard register set that the standard core does not define. The registers
 * are accessed through the core.
 */

/* Host Control 1 Register */
#define TI_AM654_HOST_CTRL1_CD_SIG_SEL    BIT(7)
#define TI_AM654_HOST_CTRL1_CD_TEST_LEVEL BIT(6)

/* Host Control 2 Register: UHS Mode Select value of HS400, a vendor extension */
#define TI_AM654_HOST_CTRL2_UHS_HS400 0x5U

/* Capabilities Register: HS400 support, a vendor extension */
#define TI_AM654_CAPABILITIES_BUS_HS400_SUPPORT BIT64(63)

/* Maximum Current Capabilities Register, in units of 4 mA */
#define TI_AM654_MAX_CURRENT_CAP_VDD1_1P8V GENMASK(23, 16)
#define TI_AM654_MAX_CURRENT_CAP_VDD1_3P0V GENMASK(15, 8)
#define TI_AM654_MAX_CURRENT_CAP_VDD1_3P3V GENMASK(7, 0)
#define TI_AM654_MAX_CURRENT_CAP_UNIT_MA   4U

/* Miscellaneous */
#define TI_AM654_TIMING_MODE_NUM (SDHC_TIMING_HS400 + 1)

static const uint8_t ti_am654_tuning_blk_8_bit[] = {
	0xff, 0xff, 0x00, 0xff, 0xff, 0xff, 0x00, 0x00, 0xff, 0xff, 0xcc, 0xcc, 0xcc, 0x33, 0xcc,
	0xcc, 0xcc, 0x33, 0x33, 0xcc, 0xcc, 0xcc, 0xff, 0xff, 0xff, 0xee, 0xff, 0xff, 0xff, 0xee,
	0xee, 0xff, 0xff, 0xff, 0xdd, 0xff, 0xff, 0xff, 0xdd, 0xdd, 0xff, 0xff, 0xff, 0xbb, 0xff,
	0xff, 0xff, 0xbb, 0xbb, 0xff, 0xff, 0xff, 0x77, 0xff, 0xff, 0xff, 0x77, 0x77, 0xff, 0x77,
	0xbb, 0xdd, 0xee, 0xff, 0xff, 0xff, 0xff, 0x00, 0xff, 0xff, 0xff, 0x00, 0x00, 0xff, 0xff,
	0xcc, 0xcc, 0xcc, 0x33, 0xcc, 0xcc, 0xcc, 0x33, 0x33, 0xcc, 0xcc, 0xcc, 0xff, 0xff, 0xff,
	0xee, 0xff, 0xff, 0xff, 0xee, 0xee, 0xff, 0xff, 0xff, 0xdd, 0xff, 0xff, 0xff, 0xdd, 0xdd,
	0xff, 0xff, 0xff, 0xbb, 0xff, 0xff, 0xff, 0xbb, 0xbb, 0xff, 0xff, 0xff, 0x77, 0xff, 0xff,
	0xff, 0x77, 0x77, 0xff, 0x77, 0xbb, 0xdd, 0xee,
};

static const uint8_t ti_am654_tuning_blk_4_bit[] = {
	0xff, 0x0f, 0xff, 0x00, 0xff, 0xcc, 0xc3, 0xcc, 0xc3, 0x3c, 0xcc, 0xff, 0xfe,
	0xff, 0xfe, 0xef, 0xff, 0xdf, 0xff, 0xdd, 0xff, 0xfb, 0xff, 0xfb, 0xbf, 0xff,
	0x7f, 0xff, 0x77, 0xf7, 0xbd, 0xef, 0xff, 0xf0, 0xff, 0xf0, 0x0f, 0xfc, 0xcc,
	0x3c, 0xcc, 0x33, 0xcc, 0xcf, 0xff, 0xef, 0xff, 0xee, 0xff, 0xfd, 0xff, 0xfd,
	0xdf, 0xff, 0xbf, 0xff, 0xbb, 0xff, 0xf7, 0xff, 0xf7, 0x7f, 0x7b, 0xde,
};

struct ti_am654_tap_delay_config {
	bool itap_delay_enable: 1;
	uint8_t itap_delay_value: 5;
	bool otap_delay_enable: 1;
	uint8_t otap_delay_value: 5;
};

struct ti_am654_tuning_window {
	uint8_t start;
	uint8_t end;
	uint8_t length;
};

/* SDHC configuration. */
struct ti_am654_config {
	/* Standard register set, the "host" region. Shall be the first member. */
	struct sdhc_standard_host_common_config host;
	/* Physical address and size of the "subsys" region: PHY, DLL and tap delays */
	uintptr_t ss_addr;
	size_t ss_size;
	const struct pinctrl_dev_config *pinctrl;
	void (*irq_func)(const struct device *dev);
	const struct device *vmmc;
	const struct device *vqmmc;
	bool dll_present;
	bool is_embedded;
	bool fails_without_test_cd;
	uint8_t clkbuf_sel;
	bool dll_frqsel_2_bit;
	bool strobe_sel_4_bit;
	uint8_t strobe_sel;
	uint8_t drive_impedance;
	uint8_t current_trim;
};

struct ti_am654_data {
	/* Shall be the first member. */
	struct sdhc_standard_host_common_data host;
	/* Address of the "subsys" region */
	mm_reg_t ss_base;
	struct ti_am654_tap_delay_config delay_config[TI_AM654_TIMING_MODE_NUM];
	/* I/O settings that the regulators and the PHY are set up for */
	struct sdhc_io ios;

#ifdef CONFIG_SDHC_TI_AM654_ENABLE_ADMA
	/* ADMA2 descriptor table of the standard core, sized for 64-bit descriptor lines */
	uint8_t adma2_table[CONFIG_SDHC_TI_AM654_ADMA_DESC_LEN *
			    sizeof(struct sdhc_adma2_desc64)] __aligned(4);
#endif /* CONFIG_SDHC_TI_AM654_ENABLE_ADMA */
};

#define DEV_SS_REGS(dev)                                                                           \
	((struct ti_am654_ss_regs *)((struct ti_am654_data *)(dev)->data)->ss_base)

#define TI_AM654_REG_POLL_RETRIES                 (100)
#define TI_AM654_REG_POLL_TIME_BETWEEN_RETRIES_US (10)
#define TI_AM654_TUNING_RETRIES                   (5)
/* Timeout of one tuning block, in milliseconds */
#define TI_AM654_TUNING_TIMEOUT_MS                (150)
/* Time the controller can take to accept VDD1 Power On, and its poll interval, in milliseconds */
#define TI_AM654_POWER_ON_TIMEOUT_MS              (1500)
#define TI_AM654_POWER_ON_POLL_MS                 (10)

static int ti_am654_configure_delay_locked_loop(const struct device *dev,
						enum sdhc_timing_mode mode,
						enum sdhc_clock_speed clock)
{
	struct ti_am654_ss_regs *ss_regs = DEV_SS_REGS(dev);
	const struct ti_am654_config *config = dev->config;
	uint32_t phy_ctrl_5;
	uint32_t phy_ctrl_1;
	uint8_t impedance_val;
	int retries;

	/* read phy_ctrl5 */
	phy_ctrl_5 = ss_regs->PHY_CTRL_5;

	/* modify phy_ctrl5 */
	if (config->dll_frqsel_2_bit) {
		switch (clock) {
		case MHZ(200):
			phy_ctrl_5 &= ~TI_AM654_PHY_CTRL_5_FRQSEL100;
			phy_ctrl_5 &= ~TI_AM654_PHY_CTRL_5_FRQSEL50;
			break;
		case MHZ(100):
			phy_ctrl_5 |= TI_AM654_PHY_CTRL_5_FRQSEL100;
			phy_ctrl_5 &= ~TI_AM654_PHY_CTRL_5_FRQSEL50;
			break;
		default:
			phy_ctrl_5 &= ~TI_AM654_PHY_CTRL_5_FRQSEL100;
			phy_ctrl_5 |= TI_AM654_PHY_CTRL_5_FRQSEL50;
		}
	} else {
		uint8_t frqsel;

		if (clock <= MHZ(200) && clock > MHZ(170)) {
			frqsel = TI_AM654_PHY_CTRL_5_FRQSEL_VAL_200_170_MHZ;
		} else if (clock <= MHZ(170) && clock > MHZ(140)) {
			frqsel = TI_AM654_PHY_CTRL_5_FRQSEL_VAL_170_140_MHZ;
		} else if (clock <= MHZ(140) && clock > MHZ(110)) {
			frqsel = TI_AM654_PHY_CTRL_5_FRQSEL_VAL_140_110_MHZ;
		} else if (clock <= MHZ(110) && clock > MHZ(80)) {
			frqsel = TI_AM654_PHY_CTRL_5_FRQSEL_VAL_110_80_MHZ;
		} else {
			frqsel = TI_AM654_PHY_CTRL_5_FRQSEL_VAL_80_50_MHZ;
		}
		phy_ctrl_5 &= ~TI_AM654_PHY_CTRL_5_FRQSEL;
		phy_ctrl_5 |= FIELD_PREP(TI_AM654_PHY_CTRL_5_FRQSEL, frqsel);
	}

	switch (config->drive_impedance) {
	case 33:
		impedance_val = TI_AM654_PHY_CTRL_1_DR_TY_VAL_33_OHMS;
		break;
	case 40:
		impedance_val = TI_AM654_PHY_CTRL_1_DR_TY_VAL_40_OHMS;
		break;
	case 50:
		impedance_val = TI_AM654_PHY_CTRL_1_DR_TY_VAL_50_OHMS;
		break;
	case 66:
		impedance_val = TI_AM654_PHY_CTRL_1_DR_TY_VAL_66_OHMS;
		break;
	case 100:
		impedance_val = TI_AM654_PHY_CTRL_1_DR_TY_VAL_100_OHMS;
		break;
	default:
		LOG_ERR("invalid impedance");
		return -EINVAL;
	}

	/* write phy_ctrl5 */
	ss_regs->PHY_CTRL_5 = phy_ctrl_5;

	/* read phy_ctrl1 */
	phy_ctrl_1 = ss_regs->PHY_CTRL_1;

	/* modify phy_ctrl1 */
	phy_ctrl_1 &= ~(TI_AM654_PHY_CTRL_1_DR_TY | TI_AM654_PHY_CTRL_1_DLL_TRM_ICP);
	phy_ctrl_1 |= FIELD_PREP(TI_AM654_PHY_CTRL_1_DR_TY, impedance_val) |
		      FIELD_PREP(TI_AM654_PHY_CTRL_1_DLL_TRM_ICP, config->current_trim) |
		      TI_AM654_PHY_CTRL_1_ENDLL;

	/* write phy_ctrl1 */
	ss_regs->PHY_CTRL_1 = phy_ctrl_1;

	/* poll ready state */
	retries = TI_AM654_REG_POLL_RETRIES;
	while ((ss_regs->PHY_STAT_1 & TI_AM654_PHY_STAT_1_DLLRDY) == 0) {
		if (retries-- == 0) {
			LOG_ERR("Timed out while waiting for DLL to be ready");
			return -ETIMEDOUT;
		}
		k_usleep(TI_AM654_REG_POLL_TIME_BETWEEN_RETRIES_US);
	}

	return 0;
}

static void ti_am654_configure_delay_chain(const struct device *dev, enum sdhc_timing_mode mode)
{
	struct ti_am654_ss_regs *ss_regs = DEV_SS_REGS(dev);
	struct ti_am654_data *data = dev->data;
	struct ti_am654_tap_delay_config delay_config = data->delay_config[mode];
	uint32_t phy_ctrl_5;

	/* read */
	phy_ctrl_5 = ss_regs->PHY_CTRL_5;

	/* modify */
	if (delay_config.itap_delay_enable) {
		phy_ctrl_5 |= TI_AM654_PHY_CTRL_5_SETDLYRXCLK;
	} else {
		phy_ctrl_5 &= ~TI_AM654_PHY_CTRL_5_SETDLYRXCLK;
	}

	if (delay_config.otap_delay_enable) {
		phy_ctrl_5 |= TI_AM654_PHY_CTRL_5_SETDLYTXCLK;
	} else {
		phy_ctrl_5 &= ~TI_AM654_PHY_CTRL_5_SETDLYTXCLK;
	}

	/* write */
	ss_regs->PHY_CTRL_5 = phy_ctrl_5;
}

static void ti_am654_configure_tap_delays(const struct device *dev,
					  const struct ti_am654_tap_delay_config *delay_config)
{
	struct ti_am654_ss_regs *ss_regs = DEV_SS_REGS(dev);
	uint32_t phy_ctrl_4;

	/* read phy_ctrl4 */
	phy_ctrl_4 = ss_regs->PHY_CTRL_4;

	/* modify phy_ctrl4 */
	phy_ctrl_4 &= ~(TI_AM654_PHY_CTRL_4_ITAPDLYENA | TI_AM654_PHY_CTRL_4_ITAPDLYSEL |
			TI_AM654_PHY_CTRL_4_OTAPDLYENA | TI_AM654_PHY_CTRL_4_OTAPDLYSEL);
	phy_ctrl_4 |= FIELD_PREP(TI_AM654_PHY_CTRL_4_ITAPDLYENA, delay_config->itap_delay_enable) |
		      FIELD_PREP(TI_AM654_PHY_CTRL_4_ITAPDLYSEL, delay_config->itap_delay_value) |
		      FIELD_PREP(TI_AM654_PHY_CTRL_4_OTAPDLYENA, delay_config->otap_delay_enable) |
		      FIELD_PREP(TI_AM654_PHY_CTRL_4_OTAPDLYSEL, delay_config->otap_delay_value);

	/* write phy_ctrl4 */
	ss_regs->PHY_CTRL_4 |= TI_AM654_PHY_CTRL_4_ITAPCHGWIN;
	ss_regs->PHY_CTRL_4 = phy_ctrl_4;
	ss_regs->PHY_CTRL_4 &= ~TI_AM654_PHY_CTRL_4_ITAPCHGWIN;
}

static int ti_am654_configure_timing_has_dll(const struct device *dev, enum sdhc_timing_mode mode,
					     enum sdhc_clock_speed clock)
{
	struct ti_am654_ss_regs *ss_regs = DEV_SS_REGS(dev);
	const struct ti_am654_config *config = dev->config;
	struct ti_am654_data *data = dev->data;
	uint32_t phy_ctrl_4;
	uint32_t phy_ctrl_5;
	int rv;

	/* configure itap and otap delay */
	ti_am654_configure_tap_delays(dev, &data->delay_config[mode]);

	/* read phy_ctrl4 and phy_ctrl5 */
	phy_ctrl_4 = ss_regs->PHY_CTRL_4;
	phy_ctrl_5 = ss_regs->PHY_CTRL_5;

	/* modify phy_ctrl4 */
	if (mode == SDHC_TIMING_HS400) {
		uint32_t strobe_sel_mask;

		if (config->strobe_sel_4_bit) {
			strobe_sel_mask = TI_AM654_PHY_CTRL_4_STRBSEL_4BIT;
		} else {
			strobe_sel_mask = TI_AM654_PHY_CTRL_4_STRBSEL;
		}

		phy_ctrl_4 &= ~strobe_sel_mask;
		phy_ctrl_4 |= FIELD_PREP(strobe_sel_mask, config->strobe_sel);
	}

	/* modify phy_ctrl5 */
	phy_ctrl_5 &= ~TI_AM654_PHY_CTRL_5_CLKBUFSEL;
	phy_ctrl_5 |= FIELD_PREP(TI_AM654_PHY_CTRL_5_CLKBUFSEL, config->clkbuf_sel);

	/* write phy_ctrl4 and phy_ctrl5 */
	ss_regs->PHY_CTRL_4 = phy_ctrl_4;
	ss_regs->PHY_CTRL_5 = phy_ctrl_5;

	switch (mode) {
	case SDHC_TIMING_LEGACY:
	case SDHC_TIMING_HS:
	case SDHC_TIMING_SDR12:
	case SDHC_TIMING_SDR25: {
		ti_am654_configure_delay_chain(dev, mode);
		break;
	}
	case SDHC_TIMING_SDR50:
	case SDHC_TIMING_SDR104:
	case SDHC_TIMING_DDR50:
	case SDHC_TIMING_DDR52:
	case SDHC_TIMING_HS200:
	case SDHC_TIMING_HS400: {
		rv = ti_am654_configure_delay_locked_loop(dev, mode, clock);
		if (rv != 0) {
			return rv;
		}
		break;
	}
	default: {
		LOG_ERR("invalid tuning mode");
		return -EINVAL;
	}
	}

	return 0;
}

static int ti_am654_configure_timing_non_dll(const struct device *dev, enum sdhc_timing_mode mode)
{
	struct ti_am654_ss_regs *ss_regs = DEV_SS_REGS(dev);
	const struct ti_am654_config *config = dev->config;
	struct ti_am654_data *data = dev->data;
	uint32_t phy_ctrl_5;

	/* configure itap and otap delay */
	ti_am654_configure_tap_delays(dev, &data->delay_config[mode]);

	/* read phy_ctrl5 */
	phy_ctrl_5 = ss_regs->PHY_CTRL_5;

	/* modify phy_ctrl5 */
	phy_ctrl_5 &= ~TI_AM654_PHY_CTRL_5_CLKBUFSEL;
	phy_ctrl_5 |= FIELD_PREP(TI_AM654_PHY_CTRL_5_CLKBUFSEL, config->clkbuf_sel);

	/* write phy_ctrl5 */
	ss_regs->PHY_CTRL_5 = phy_ctrl_5;

	return 0;
}

/*
 * Set up what the standard bus speed mode selection of the core leaves out, then the PHY. The
 * SD clock is running at the new frequency.
 */
static int ti_am654_configure_timing(const struct device *dev, enum sdhc_timing_mode mode,
				     enum sdhc_clock_speed clock)
{
	const struct ti_am654_config *config = dev->config;
	uint8_t control1 = sdhc_standard_read8(dev, SDHC_REG_HOST_CTRL1);
	uint16_t control2 = sdhc_standard_read16(dev, SDHC_REG_HOST_CTRL2);
	uint8_t new_control1 = (uint8_t)(control1 & ~SDHC_HOST_CTRL1_HIGH_SPEED);
	uint16_t new_control2 = control2;
	int rv;

	/*
	 * This controller runs the High Speed mode with High Speed Enable clear and the UHS-I,
	 * DDR52, HS200 and HS400 modes with it set, the opposite of what the core selects.
	 */
	if (mode >= SDHC_TIMING_SDR12) {
		new_control1 |= SDHC_HOST_CTRL1_HIGH_SPEED;
	}

	/* The core was asked for HS200 in place of HS400, which has a vendor specific value */
	if (mode == SDHC_TIMING_HS400) {
		new_control2 = (uint16_t)((control2 & ~SDHC_HOST_CTRL2_UHS_MASK) |
					  TI_AM654_HOST_CTRL2_UHS_HS400);
	} else if (mode == SDHC_TIMING_HS200) {
		new_control2 = (uint16_t)((control2 & ~SDHC_HOST_CTRL2_UHS_MASK) |
					  SDHC_HOST_CTRL2_UHS_SDR104);
	} else {
		/* The core selected the mode */
	}

	if ((new_control1 != control1) || (new_control2 != control2)) {
		/* The bus speed mode is changed with the SD clock stopped */
		rv = sdhc_standard_sd_clock_stop(dev);
		if (rv != 0) {
			return rv;
		}

		sdhc_standard_write8(dev, SDHC_REG_HOST_CTRL1, new_control1);
		sdhc_standard_write16(dev, SDHC_REG_HOST_CTRL2, new_control2);
		sdhc_standard_sd_clock_supply(dev);
	}

	/* configure timing mode */
	if (config->dll_present) {
		return ti_am654_configure_timing_has_dll(dev, mode, clock);
	}
	return ti_am654_configure_timing_non_dll(dev, mode);
}

static int ti_am654_configure_vqmmc(const struct device *dev, enum sd_voltage voltage)
{
	const struct ti_am654_config *config = dev->config;
	int32_t uv;
	int rv;

	switch (voltage) {
	case SD_VOL_1_8_V:
		uv = 1800000;
		break;
	case SD_VOL_3_0_V:
		uv = 3000000;
		break;
	case SD_VOL_3_3_V:
		uv = 3300000;
		break;
	default:
		LOG_ERR("unsupported signal voltage");
		return -ENOTSUP;
	}

	if ((config->vqmmc != NULL) && regulator_is_supported_voltage(config->vqmmc, uv, uv)) {
		rv = regulator_set_voltage(config->vqmmc, uv, uv);
		if (rv != 0) {
			LOG_ERR("failed to change regulator voltage");
			return rv;
		}
	}

	return 0;
}

/*
 * The controller ignores VDD1 Power On until its card detect debounce timer has expired, about
 * one second after the module is powered; the Linux driver of this controller works around the
 * same behavior. sdhc_standard_set_io() fails with -EIO when the bit does not read back: repeat
 * it until the bus power is on.
 */
static int ti_am654_standard_set_io(const struct device *dev, struct sdhc_io *ios)
{
	k_timepoint_t end = sys_timepoint_calc(K_MSEC(TI_AM654_POWER_ON_TIMEOUT_MS));
	int rv;

	while (true) {
		rv = sdhc_standard_set_io(dev, ios);
		if ((rv != -EIO) || (ios->power_mode != SDHC_POWER_ON) ||
		    ((sdhc_standard_read8(dev, SDHC_REG_POWER_CTRL) & SDHC_POWER_CTRL_BUS_POWER) !=
		     0U) ||
		    sys_timepoint_expired(end)) {
			return rv;
		}

		k_msleep(TI_AM654_POWER_ON_POLL_MS);
	}
}

static int ti_am654_power_off(const struct device *dev)
{
	const struct ti_am654_config *config = dev->config;
	struct ti_am654_data *data = dev->data;
	/* Only cut the power: the other settings are applied when the card is powered again */
	struct sdhc_io off = {.power_mode = SDHC_POWER_OFF};
	int rv;

	/* The DLL is disabled before the SD clock stops */
	DEV_SS_REGS(dev)->PHY_CTRL_1 &= ~TI_AM654_PHY_CTRL_1_ENDLL;

	rv = sdhc_standard_set_io(dev, &off);
	if (rv != 0) {
		return rv;
	}

	if ((config->vmmc != NULL) && (data->ios.power_mode == SDHC_POWER_ON)) {
		rv = regulator_disable(config->vmmc);
		if (rv != 0) {
			LOG_ERR("Failed to disable regulator");
			return rv;
		}
	}

	data->ios.power_mode = SDHC_POWER_OFF;
	data->ios.clock = 0;

	return 0;
}

static int ti_am654_set_io(const struct device *dev, struct sdhc_io *ios)
{
	const struct ti_am654_config *config = dev->config;
	struct ti_am654_data *data = dev->data;
	struct sdhc_io std_ios = *ios;
	struct sdhc_io next = data->ios;
	bool power_on;
	bool retime;
	int rv;

	if (ios->power_mode == SDHC_POWER_OFF) {
		return ti_am654_power_off(dev);
	}

	/* Unset members keep the current setting, as in the standard core */
	next.clock = ios->clock;
	if (ios->power_mode != 0) {
		next.power_mode = ios->power_mode;
	}
	if (ios->bus_width != 0) {
		next.bus_width = ios->bus_width;
	}
	if (ios->timing != 0) {
		next.timing = ios->timing;
	}
	if (ios->signal_voltage != 0) {
		next.signal_voltage = ios->signal_voltage;
	}

	if (next.timing == SDHC_TIMING_HS400) {
		if (!data->host.props.hs400_support) {
			return -ENOTSUP;
		}
		/*
		 * The standard UHS Mode Select field has no HS400 value: have the core select
		 * HS200, ti_am654_configure_timing() replaces it.
		 */
		std_ios.timing = SDHC_TIMING_HS200;
	}

	/*
	 * The core starts the SD clock again when the card is powered on, and programs the
	 * other settings when they change. The PHY is set up again in both cases.
	 */
	power_on = (next.power_mode == SDHC_POWER_ON) && (data->ios.power_mode != SDHC_POWER_ON);
	retime = power_on || (next.clock != data->ios.clock) || (next.timing != data->ios.timing);

	if (power_on && (config->vmmc != NULL)) {
		rv = regulator_enable(config->vmmc);
		if (rv != 0) {
			LOG_ERR("Failed to enable regulator");
			return rv;
		}
	}

	/* The I/O supply changes before the core switches the signal voltage of the controller */
	rv = 0;
	if ((next.signal_voltage != 0) &&
	    (power_on || (next.signal_voltage != data->ios.signal_voltage))) {
		rv = ti_am654_configure_vqmmc(dev, next.signal_voltage);
	}

	if (rv == 0) {
		if (retime) {
			/* The DLL is disabled before the SD clock changes */
			DEV_SS_REGS(dev)->PHY_CTRL_1 &= ~TI_AM654_PHY_CTRL_1_ENDLL;
		}

		rv = ti_am654_standard_set_io(dev, &std_ios);
		if ((rv == 0) && retime && (next.clock != 0)) {
			rv = ti_am654_configure_timing(dev, next.timing, next.clock);
		}

		if ((rv != 0) && retime) {
			/* The PHY is not set up for the SD clock: do it with the next settings */
			data->ios.clock = 0;
		}
	}

	if (rv != 0) {
		if (power_on && (config->vmmc != NULL)) {
			(void)regulator_disable(config->vmmc);
		}
		return rv;
	}

	data->ios = next;

	return 0;
}

/*
 * The standard core stops CMD18 and CMD25 with Auto CMD12. The specification requires Auto CMD23
 * for them in SDR104: replace it in the Transfer Mode that the core writes, and set the block
 * count that Auto CMD23 sends in Argument 2.
 */
static void ti_am654_write32(const struct device *dev, uint32_t reg, uint32_t value)
{
	mm_reg_t base = SDHC_STANDARD_DEV_MMIO_GET(dev);
	struct ti_am654_data *data = dev->data;

	if ((reg == SDHC_REG_TRANSFER_MODE) && ((value & SDHC_TRANSFER_MODE_AUTO_CMD12) != 0U) &&
	    (data->ios.timing == SDHC_TIMING_SDR104)) {
		value &= ~SDHC_TRANSFER_MODE_AUTO_CMD12;
		value |= SDHC_TRANSFER_MODE_AUTO_CMD23;
		/* The Block Count register is the upper half of the Block Size word */
		sys_write32(sys_read32(base + SDHC_REG_BLOCK_SIZE) >> 16,
			    base + SDHC_REG_SDMA_SYS_ADDR_ARG2);
	}

	sys_write32(value, base + reg);
}

static struct sdhc_standard_host_ops ti_am654_ops = {
	.write32 = ti_am654_write32,
};

static int ti_am654_send_tuning_data(const struct device *dev)
{
	const struct ti_am654_config *config = dev->config;
	struct ti_am654_data *data = dev->data;
	uint8_t rd_buf[sizeof(ti_am654_tuning_blk_8_bit)] = {0};
	const uint8_t *expected_buf;
	struct sdhc_command cmd = {
		.opcode = config->is_embedded ? MMC_SEND_TUNING_BLOCK : SD_SEND_TUNING_BLOCK,
		.response_type = SD_RSP_TYPE_R1,
		.timeout_ms = TI_AM654_TUNING_TIMEOUT_MS,
	};
	struct sdhc_data dat = {
		.data = rd_buf,
		.blocks = 1,
		.timeout_ms = TI_AM654_TUNING_TIMEOUT_MS,
	};
	uint16_t error;
	int rv;

	if (data->ios.bus_width == SDHC_BUS_WIDTH8BIT) {
		expected_buf = ti_am654_tuning_blk_8_bit;
		dat.block_size = sizeof(ti_am654_tuning_blk_8_bit);
	} else {
		expected_buf = ti_am654_tuning_blk_4_bit;
		dat.block_size = sizeof(ti_am654_tuning_blk_4_bit);
	}

	/*
	 * A tuning block is expected to fail at some tap delays. Issue it without the error
	 * recovery of sdhc_standard_request(), whose abort command an SD card that is back in
	 * the transfer state rejects, and reset the CMD and DAT circuits instead.
	 */
	rv = sdhc_standard_transfer(dev, &cmd, &dat, &error);
	if (rv != 0) {
		(void)sdhc_standard_reset(dev);
		return rv;
	}

	return memcmp(expected_buf, dat.data, dat.block_size);
}

static int ti_am654_calculate_itap(struct ti_am654_tuning_window *fail_window, uint8_t num_fails)
{
	struct ti_am654_tuning_window pass_window = {0, 0, 0};
	uint8_t start_fail = 0;
	uint8_t end_fail = 0;
	uint8_t pass_length = 0;
	int prev_fail_end = -1;

	if (num_fails == 0) {
		LOG_ERR("no failing region found, retry tuning");
		return -EIO;
	}

	if (fail_window->length == TI_AM654_PHY_CTRL_4_ITAPDLYSEL_VAL_MAX + 1) {
		LOG_ERR("no passing itapdly found, retry tuning");
		return -EIO;
	}

	for (int i = 0; i < num_fails; i++) {
		start_fail = fail_window[i].start;
		end_fail = fail_window[i].end;
		pass_length = start_fail - (prev_fail_end + 1);

		if (pass_length > pass_window.length) {
			pass_window.start = prev_fail_end + 1;
			pass_window.length = pass_length;
		}
		prev_fail_end = end_fail;
	}

	return (pass_window.start + (pass_window.length >> 1)) %
	       (TI_AM654_PHY_CTRL_4_ITAPDLYSEL_VAL_MAX + 1);
}

static int ti_am654_execute_manual_tuning(const struct device *dev)
{
	struct ti_am654_data *data = dev->data;
	enum sdhc_timing_mode timing = data->ios.timing;
	struct ti_am654_tap_delay_config delay_config = data->delay_config[timing];
	struct ti_am654_tuning_window fail_window[TI_AM654_PHY_CTRL_4_ITAPDLYSEL_VAL_MAX + 1];
	uint8_t fail_idx = 0;
	int currPass = 0;
	int prevPass = 1;

	memset(fail_window, 0, sizeof(fail_window));

	/* Try different itap values */
	delay_config.itap_delay_enable = true;
	for (int itap = 0; itap <= TI_AM654_PHY_CTRL_4_ITAPDLYSEL_VAL_MAX; itap++) {
		delay_config.itap_delay_value = itap;

		/* configure itap value */
		ti_am654_configure_tap_delays(dev, &delay_config);

		/* send tuning block */
		currPass = !ti_am654_send_tuning_data(dev);

		if (!currPass && prevPass) {
			fail_window[fail_idx].start = itap;
		}

		if (!currPass) {
			fail_window[fail_idx].end = itap;
			fail_window[fail_idx].length++;
		}

		if (currPass && !prevPass) {
			fail_idx++;
		}

		prevPass = currPass;
	}

	if (fail_window[fail_idx].length != 0U) {
		fail_idx++;
	}

	return ti_am654_calculate_itap(fail_window, fail_idx);
}

static int ti_am654_execute_tuning(const struct device *dev)
{
	struct ti_am654_data *data = dev->data;
	enum sdhc_timing_mode timing = data->ios.timing;
	struct ti_am654_tap_delay_config *delay_config = &data->delay_config[timing];
	int rv = -EIO;

	switch (timing) {
	case SDHC_TIMING_SDR104:
	case SDHC_TIMING_HS200:
		break;
	case SDHC_TIMING_SDR50:
		if (data->host.props.host_caps.sdr50_needs_tuning) {
			break;
		}
		__fallthrough;
	default:
		LOG_ERR("invalid timing mode for tuning");
		return -ENOTSUP;
	}

	for (int i = 0; i < TI_AM654_TUNING_RETRIES; i++) {
		rv = ti_am654_execute_manual_tuning(dev);

		if (rv >= 0) {
			delay_config->itap_delay_enable = true;
			delay_config->itap_delay_value = rv;

			ti_am654_configure_tap_delays(dev, delay_config);

			LOG_DBG("tuned with itap: %u", rv);

			return 0;
		}
	}

	return rv;
}

static void ti_am654_init_host_props(const struct device *dev)
{
	struct sdhc_host_props *props = &DEV_DATA(dev)->props;
	uint32_t max_current = sdhc_standard_read32(dev, SDHC_REG_MAX_CURRENT_CAP);

	/* max current */
	props->max_current_180 = FIELD_GET(TI_AM654_MAX_CURRENT_CAP_VDD1_1P8V, max_current) *
				 TI_AM654_MAX_CURRENT_CAP_UNIT_MA;
	props->max_current_300 = FIELD_GET(TI_AM654_MAX_CURRENT_CAP_VDD1_3P0V, max_current) *
				 TI_AM654_MAX_CURRENT_CAP_UNIT_MA;
	props->max_current_330 = FIELD_GET(TI_AM654_MAX_CURRENT_CAP_VDD1_3P3V, max_current) *
				 TI_AM654_MAX_CURRENT_CAP_UNIT_MA;

	/* extra capabilities */
	if ((sdhc_standard_read64(dev, SDHC_REG_CAPABILITIES) &
	     TI_AM654_CAPABILITIES_BUS_HS400_SUPPORT) == 0U) {
		props->hs400_support = false;
	}
	/* HS400 enhanced strobe is not implemented */
	props->hs400_enhanced_strobe_support = false;
	/* The controller has four data lines whether or not the devicetree tells the bus width */
	props->bus_4_bit_support = true;
}

static int ti_am654_phy_calib(const struct device *dev)
{
	struct ti_am654_ss_regs *ss_regs = DEV_SS_REGS(dev);
	int retries = TI_AM654_REG_POLL_RETRIES;

	ss_regs->PHY_CTRL_1 |= TI_AM654_PHY_CTRL_1_EN_RTRIM;

	while ((ss_regs->PHY_CTRL_1 & TI_AM654_PHY_CTRL_1_EN_RTRIM) == 0) {
		if (retries-- == 0) {
			LOG_ERR("Timed out while waiting for rtrim enable");
			return -ETIMEDOUT;
		}
		k_usleep(TI_AM654_REG_POLL_TIME_BETWEEN_RETRIES_US);
	}

	retries = TI_AM654_REG_POLL_RETRIES;
	ss_regs->PHY_CTRL_1 |= TI_AM654_PHY_CTRL_1_PDB;

	while ((ss_regs->PHY_STAT_1 & TI_AM654_PHY_STAT_1_CALDONE) == 0) {
		if (retries-- == 0) {
			LOG_ERR("Timed out while waiting for calibration");
			return -ETIMEDOUT;
		}
		k_usleep(TI_AM654_REG_POLL_TIME_BETWEEN_RETRIES_US);
	}

	return 0;
}

static int ti_am654_init(const struct device *dev)
{
	const struct ti_am654_config *config = dev->config;
	struct ti_am654_data *data = dev->data;
	struct ti_am654_ss_regs *ss_regs;
	uint32_t ctl_cfg_2;
	int rv;

	sdhc_standard_host_init(dev);
	device_map(&data->ss_base, config->ss_addr, config->ss_size, K_MEM_CACHE_NONE);

	ss_regs = DEV_SS_REGS(dev);

	/* The standard core uses the Programmable Clock Mode if the controller has one */
	data->host.programmable_clock = true;
#ifdef CONFIG_SDHC_TI_AM654_ENABLE_ADMA
	data->host.adma2_table = data->adma2_table;
	data->host.adma2_table_size = sizeof(data->adma2_table);
#endif /* CONFIG_SDHC_TI_AM654_ENABLE_ADMA */
	/* Bus speed mode of a controller that was reset */
	data->ios.timing = SDHC_TIMING_LEGACY;

	rv = sdhc_standard_init(dev);
	if (rv != 0) {
		LOG_ERR("failed to reset the controller");
		return rv;
	}

	ti_am654_init_host_props(dev);

	if (config->dll_present) {
		rv = ti_am654_phy_calib(dev);
		if (rv != 0) {
			LOG_ERR("failed to calibrate");
			return rv;
		}
	} else {
		ss_regs->PHY_CTRL_1 &= ~TI_AM654_PHY_CTRL_1_IOMUX_ENABLE;

		rv = pinctrl_apply_state(config->pinctrl, PINCTRL_STATE_DEFAULT);
		if (rv < 0) {
			LOG_ERR("failed to apply pinctrl");
			return rv;
		}
	}

	/* set slot type */
	ctl_cfg_2 = ss_regs->CTL_CFG_2;
	ctl_cfg_2 &= ~TI_AM654_CTL_CFG_2_SLOTTYPE;
	ctl_cfg_2 |= FIELD_PREP(TI_AM654_CTL_CFG_2_SLOTTYPE, data->host.props.host_caps.slot_type);
	ss_regs->CTL_CFG_2 = ctl_cfg_2;

	/* force card detect if required */
	if (config->fails_without_test_cd) {
		sdhc_standard_write8(dev, SDHC_REG_HOST_CTRL1,
				     sdhc_standard_read8(dev, SDHC_REG_HOST_CTRL1) |
					     TI_AM654_HOST_CTRL1_CD_TEST_LEVEL |
					     TI_AM654_HOST_CTRL1_CD_SIG_SEL);
	}

	config->irq_func(dev);

	return 0;
}

static DEVICE_API(sdhc, ti_am654_api) = {
	.reset = sdhc_standard_reset,
	.request = sdhc_standard_request,
	.set_io = ti_am654_set_io,
	.enable_interrupt = sdhc_standard_enable_interrupt,
	.disable_interrupt = sdhc_standard_disable_interrupt,
	.get_card_present = sdhc_standard_get_card_present,
	.execute_tuning = ti_am654_execute_tuning,
	.card_busy = sdhc_standard_card_busy,
	.get_host_props = sdhc_standard_get_host_props,
};

#define TI_AM654_TIMING_DELAY(n, timing)                                                           \
	{                                                                                          \
		.itap_delay_enable = DT_INST_NODE_HAS_PROP(n, ti_itap_del_sel_##timing),           \
		.itap_delay_value = DT_INST_PROP_OR(n, ti_itap_del_sel_##timing, 0),               \
		.otap_delay_enable = DT_INST_NODE_HAS_PROP(n, ti_otap_del_sel_##timing),           \
		.otap_delay_value = DT_INST_PROP_OR(n, ti_otap_del_sel_##timing, 0),               \
	}

#define TI_AM654_TIMING_DELAY_LIST(n)                                                              \
	{                                                                                          \
		[SDHC_TIMING_LEGACY] = TI_AM654_TIMING_DELAY(n, legacy),                           \
		[SDHC_TIMING_HS] = TI_AM654_TIMING_DELAY(n, hs),                                   \
		[SDHC_TIMING_SDR12] = TI_AM654_TIMING_DELAY(n, sdr12),                             \
		[SDHC_TIMING_SDR25] = TI_AM654_TIMING_DELAY(n, sdr25),                             \
		[SDHC_TIMING_SDR50] = TI_AM654_TIMING_DELAY(n, sdr50),                             \
		[SDHC_TIMING_SDR104] = TI_AM654_TIMING_DELAY(n, sdr104),                           \
		[SDHC_TIMING_DDR50] = TI_AM654_TIMING_DELAY(n, ddr50),                             \
		[SDHC_TIMING_DDR52] = TI_AM654_TIMING_DELAY(n, ddr52),                             \
		[SDHC_TIMING_HS200] = TI_AM654_TIMING_DELAY(n, hs200),                             \
		[SDHC_TIMING_HS400] = TI_AM654_TIMING_DELAY(n, hs400),                             \
	}

#define TI_AM654_INIT(n)                                                                           \
	PINCTRL_DT_INST_DEFINE(n);                                                                 \
	static void ti_am654_##n##_irq_func(const struct device *dev)                              \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQN(n), DT_INST_IRQ(n, priority), sdhc_standard_isr,          \
			    DEVICE_DT_INST_GET(n), DT_INST_IRQ(0, flags));                         \
		irq_enable(DT_INST_IRQN(n));                                                       \
	}                                                                                          \
                                                                                                   \
	static const struct ti_am654_config ti_am654_##n##_config = {                              \
		.host = SDHC_STANDARD_COMMON_CONFIG_DT_INST_INIT_REG(                              \
			n, &ti_am654_ops, DT_INST_REG_ADDR_BY_NAME(n, host),                       \
			DT_INST_REG_SIZE_BY_NAME(n, host)),                                        \
		.ss_addr = DT_INST_REG_ADDR_BY_NAME(n, subsys),                                    \
		.ss_size = DT_INST_REG_SIZE_BY_NAME(n, subsys),                                    \
		.is_embedded = DT_INST_PROP(n, ti_is_embedded),                                    \
		.dll_present = DT_INST_PROP(n, ti_dll_present),                                    \
		.fails_without_test_cd = DT_INST_PROP(n, ti_fails_without_test_cd),                \
		.pinctrl = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                                      \
		.irq_func = ti_am654_##n##_irq_func,                                               \
		.clkbuf_sel = DT_INST_PROP(n, ti_clkbuf_sel),                                      \
		.strobe_sel = DT_INST_PROP_OR(n, ti_strobe_sel, 0),                                \
		.dll_frqsel_2_bit = DT_INST_PROP(n, ti_dll_frqsel_2_bit),                          \
		.strobe_sel_4_bit = DT_INST_PROP(n, ti_strobe_sel_4_bit),                          \
		.drive_impedance = DT_INST_PROP_OR(n, ti_driver_strength_ohm, 0),                  \
		.current_trim = DT_INST_PROP_OR(n, ti_trm_icp, 0),                                 \
		.vmmc = DEVICE_DT_GET_OR_NULL(DT_PHANDLE(DT_DRV_INST(n), vmmc_supply)),            \
		.vqmmc = DEVICE_DT_GET_OR_NULL(DT_PHANDLE(DT_DRV_INST(n), vqmmc_supply)),          \
	};                                                                                         \
                                                                                                   \
	static struct ti_am654_data ti_am654_##n##_data = {                                        \
		.delay_config = TI_AM654_TIMING_DELAY_LIST(n),                                     \
	};                                                                                         \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, &ti_am654_init, NULL, &ti_am654_##n##_data,                       \
			      &ti_am654_##n##_config, POST_KERNEL, CONFIG_SDHC_INIT_PRIORITY,      \
			      &ti_am654_api);

DT_INST_FOREACH_STATUS_OKAY(TI_AM654_INIT)
