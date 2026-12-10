/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT bflb_sdhc

#include <zephyr/drivers/sdhc.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/logging/log.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <zephyr/sys/minmax.h>
#include <zephyr/sd/sd_spec.h>
#include <zephyr/drivers/clock_control.h>

#include <bflb_soc.h>
#include <glb_reg.h>
#include <bouffalolab/common/sdh_reg.h>

#include "sdhc_standard_core.h"

#if defined(CONFIG_SOC_SERIES_BL61X)
#include <zephyr/dt-bindings/clock/bflb_bl61x_clock.h>
#define SDH_SRC_CLK_0_ID	BL61X_CLKID_CLK_WIFIPLL
#define SDH_SRC_CLK_1_ID	BL61X_CLKID_CLK_AUPLL
#elif defined(CONFIG_SOC_SERIES_BL808)
#include <zephyr/dt-bindings/clock/bflb_bl808_clock.h>
#define SDH_SRC_CLK_0_ID	BL808_CLKID_CLK_WIFIPLL
#define SDH_SRC_CLK_1_ID	BL808_CLKID_CLK_CPUPLL
#else
#error Unsupported platform
#endif

LOG_MODULE_REGISTER(sdhc_bflb, CONFIG_SDHC_LOG_LEVEL);

/* SDH source clock: WIFIPLL 96MHz.
 * The GLB divider between the source clock and the controller is 3-bit (reg 0-7), so its
 * divisor ranges from 1 to 8. Its output is the base clock of the controller, which the
 * SDCLK Frequency Select divides further only below 96/8 = 12MHz.
 */
#define SDH_SRC_CLK_HZ		MHZ(96U)
#define SDH_CLK_SEL		0U
#define SDH_GLB_DIV_INIT	8U
#define SDH_GLB_DIV_MAX		8U

#define SDH_ACTIVATE_CLK_CNT	80

/* Maximum Current Capabilities register: one 8-bit field per voltage, in 4 mA units */
#define SDH_MAX_CURRENT_330_MSK	GENMASK(7, 0)
#define SDH_MAX_CURRENT_300_MSK	GENMASK(15, 8)
#define SDH_MAX_CURRENT_180_MSK	GENMASK(23, 16)
#define SDH_MAX_CURRENT_UNIT_MA	4U

/* ADMA2 descriptor lines, each describes up to 64 KiB. Larger transfers do not use ADMA2. */
#define SDH_ADMA2_LINES		16U

static inline uint32_t glb_read32(uint32_t offset)
{
	return sys_read32(GLB_BASE + offset);
}

static inline void glb_write32(uint32_t offset, uint32_t val)
{
	sys_write32(val, GLB_BASE + offset);
}

struct sdhc_bflb_config {
	struct sdhc_standard_host_common_config common;
	const struct pinctrl_dev_config *pcfg;
	void (*irq_config_func)(void);
};

struct sdhc_bflb_data {
	struct sdhc_standard_host_common_data common;
	/* Divisor of the GLB divider that generates the base clock of the controller */
	uint32_t glb_div;
#ifdef CONFIG_SDHC_BFLB_DMA
	uint8_t adma2_table[SDH_ADMA2_LINES * sizeof(struct sdhc_adma2_desc)] __aligned(4);
#endif
};

/*
 * The controller is described and has only been driven as a file of 16-bit registers
 * (sdh_reg.h): Host Control 1 shares one with Power Control, Timeout Control with Software
 * Reset. Access the standard register set with 16-bit bus accesses only, instead of the
 * 32-bit ones of the standard core. A 32-bit access is split with the low half first, which
 * writes the Transfer Mode register before the Command register issues the command.
 */
static uint16_t sdhc_bflb_read16(const struct device *dev, uint32_t reg)
{
	return sys_read16(SDHC_STANDARD_DEV_MMIO_GET(dev) + reg);
}

static void sdhc_bflb_write16(const struct device *dev, uint32_t reg, uint16_t value)
{
	sys_write16(value, SDHC_STANDARD_DEV_MMIO_GET(dev) + reg);
}

static uint8_t sdhc_bflb_read8(const struct device *dev, uint32_t reg)
{
	return (uint8_t)(sdhc_bflb_read16(dev, reg & ~1U) >> (8U * (reg & 1U)));
}

static void sdhc_bflb_write8(const struct device *dev, uint32_t reg, uint8_t value)
{
	uint32_t shift = 8U * (reg & 1U);
	uint32_t word = sdhc_bflb_read16(dev, reg & ~1U);

	word &= ~(0xffU << shift);
	word |= (uint32_t)value << shift;
	sdhc_bflb_write16(dev, reg & ~1U, (uint16_t)word);
}

static uint32_t sdhc_bflb_read32(const struct device *dev, uint32_t reg)
{
	uint32_t lo = sdhc_bflb_read16(dev, reg);
	uint32_t hi = sdhc_bflb_read16(dev, reg + 2U);

	return (hi << 16) | lo;
}

static void sdhc_bflb_write32(const struct device *dev, uint32_t reg, uint32_t value)
{
	sdhc_bflb_write16(dev, reg, (uint16_t)value);
	sdhc_bflb_write16(dev, reg + 2U, (uint16_t)(value >> 16));
}

static uint64_t sdhc_bflb_read64(const struct device *dev, uint32_t reg)
{
	uint64_t lo = sdhc_bflb_read32(dev, reg);
	uint64_t hi = sdhc_bflb_read32(dev, reg + 4U);

	return (hi << 32) | lo;
}

static void sdhc_bflb_write64(const struct device *dev, uint32_t reg, uint64_t value)
{
	sdhc_bflb_write32(dev, reg, (uint32_t)value);
	sdhc_bflb_write32(dev, reg + 4U, (uint32_t)(value >> 32));
}

static struct sdhc_standard_host_ops sdhc_bflb_standard_ops = {
	.read8 = sdhc_bflb_read8,
	.write8 = sdhc_bflb_write8,
	.read16 = sdhc_bflb_read16,
	.write16 = sdhc_bflb_write16,
	.read32 = sdhc_bflb_read32,
	.write32 = sdhc_bflb_write32,
	.read64 = sdhc_bflb_read64,
	.write64 = sdhc_bflb_write64,
};

static void sdhc_bflb_bus_reset(void)
{
	uint32_t val;

	/* GLB AHB software reset for SDH: SWRST_CFG0 bit 22.
	 * SDK pattern: clear bit, set bit, clear bit (pulse).
	 */
	val = glb_read32(GLB_SWRST_CFG0_OFFSET);
	val &= ~GLB_SWRST_S1_EXT_SDH_MSK;
	glb_write32(GLB_SWRST_CFG0_OFFSET, val);
	k_busy_wait(10);
	val |= GLB_SWRST_S1_EXT_SDH_MSK;
	glb_write32(GLB_SWRST_CFG0_OFFSET, val);
	k_busy_wait(10);
	val &= ~GLB_SWRST_S1_EXT_SDH_MSK;
	glb_write32(GLB_SWRST_CFG0_OFFSET, val);
}

static void sdhc_bflb_set_glb_clk_div(uint32_t divider)
{
	uint32_t val;

	val = glb_read32(GLB_SDH_CFG0_OFFSET);
	val &= ~(GLB_REG_SDH_CLK_DIV_MSK | GLB_REG_SDH_CLK_SEL_MSK | GLB_REG_SDH_CLK_EN_MSK);
	val |= ((divider - 1U) << GLB_REG_SDH_CLK_DIV_POS) & GLB_REG_SDH_CLK_DIV_MSK;
	val |= (SDH_CLK_SEL << GLB_REG_SDH_CLK_SEL_POS) & GLB_REG_SDH_CLK_SEL_MSK;
	val |= GLB_REG_SDH_CLK_EN_MSK;
	glb_write32(GLB_SDH_CFG0_OFFSET, val);
}

static void sdhc_bflb_configure_vendor_regs(const struct device *dev)
{
	mm_reg_t base = SDHC_STANDARD_DEV_MMIO_GET(dev);
	uint16_t val16;
	uint32_t val32;

	/* CLK_BURST_SETUP (0x10A): burst size = 64 bytes (1), FIFO threshold = 128 (1).
	 * Matches SDK: dma_burst=SDH_DMA_BURST_64(1), dma_fifo_th=SDH_DMA_FIFO_THRESHOLD_128(1).
	 */
	val16 = sys_read16(base + SDH_SD_CLOCK_AND_BURST_SIZE_SETUP_OFFSET);
	val16 &= ~(SDH_BRST_SIZE_MSK | SDH_DMA_SIZE_MSK);
	val16 |= (1U << SDH_BRST_SIZE_POS); /* 64-byte burst */
	val16 |= (1U << SDH_DMA_SIZE_POS);  /* 128-byte FIFO threshold */
	sys_write16(val16, base + SDH_SD_CLOCK_AND_BURST_SIZE_SETUP_OFFSET);

	/* TX_CFG_REG (0x118): enable internal TX clock for command/data output.
	 * lhal has a bug here (16-bit write to 32-bit reg, bit 30 unreachable).
	 * We use correct 32-bit access.
	 */
	val32 = sys_read32(base + SDH_TX_CFG_REG_OFFSET);
	val32 |= BIT(SDH_TX_INT_CLK_SEL_POS);
	sys_write32(val32, base + SDH_TX_CFG_REG_OFFSET);
}

/* Send active clock pulses on SD_CLK via vendor pad clock mechanism.
 * Matches SDK SDH_CMD_ACTIVE_CLK_OUT (V3-only): generates 'count' clock
 * cycles on the SD bus before CMD0, as required by SD spec for card init.
 * SDK calls this with count=80 right before CMD0 (sdh_sd_go_idle).
 */
static void sdhc_bflb_send_active_clk(const struct device *dev, uint8_t count)
{
	mm_reg_t base = SDHC_STANDARD_DEV_MMIO_GET(dev);
	uint16_t val16;
	uint32_t val32;

	/* Enable and clear misc completed status (CE_ATA_2 register, 0x10E) */
	val16 = sys_read16(base + SDH_SD_CE_ATA_2_OFFSET);
	val16 |= SDH_MISC_INT_MSK;    /* W1C: clear pending */
	val16 |= SDH_MISC_INT_EN_MSK; /* enable misc interrupt status */
	sys_write16(val16, base + SDH_SD_CE_ATA_2_OFFSET);

	/* Set pad clock count and start (CFG_FIFO_PARAM register, 0x100) */
	val32 = sys_read32(base + SDH_SD_CFG_FIFO_PARAM_OFFSET);
	val32 &= ~SDH_GEN_PAD_CLK_CNT_MSK;
	val32 |= ((uint32_t)count << SDH_GEN_PAD_CLK_CNT_POS) & SDH_GEN_PAD_CLK_CNT_MSK;
	sys_write32(val32, base + SDH_SD_CFG_FIFO_PARAM_OFFSET);
	val32 |= SDH_GEN_PAD_CLK_ON_MSK;
	sys_write32(val32, base + SDH_SD_CFG_FIFO_PARAM_OFFSET);

	/* Wait for misc completed */
	do {
		val16 = sys_read16(base + SDH_SD_CE_ATA_2_OFFSET);
	} while (!(val16 & SDH_MISC_INT_MSK));

	/* Clear misc completed status (W1C) */
	val16 |= SDH_MISC_INT_MSK;
	sys_write16(val16, base + SDH_SD_CE_ATA_2_OFFSET);
}

/* --- Driver API --- */

static int sdhc_bflb_set_io(const struct device *dev, struct sdhc_io *ios)
{
	struct sdhc_bflb_data *data = dev->data;
	uint32_t hz = (uint32_t)ios->clock;
	uint32_t divider;
	int ret;

	/* Frequencies above the source clock are rejected by sdhc_standard_set_io() */
	if ((hz != 0U) && (hz <= SDH_SRC_CLK_HZ)) {
		divider = min(DIV_ROUND_UP(SDH_SRC_CLK_HZ, hz), SDH_GLB_DIV_MAX);

		if (divider != data->glb_div) {
			struct sdhc_io stop = *ios;

			/* Apply the other settings and stop the SD clock to change its source */
			stop.clock = 0;
			ret = sdhc_standard_set_io(dev, &stop);
			if (ret != 0) {
				return ret;
			}

			sdhc_bflb_set_glb_clk_div(divider);
			data->glb_div = divider;
			data->common.base_clock_hz = SDH_SRC_CLK_HZ / divider;
		}
	}

	/* Programs SDCLK Frequency Select for the new base clock and supplies the SD clock */
	return sdhc_standard_set_io(dev, ios);
}

static int sdhc_bflb_request(const struct device *dev, struct sdhc_command *cmd,
			     struct sdhc_data *data)
{
	/* Send 80 active clock pulses before CMD0 (matches SDK sdh_sd_go_idle) */
	if (cmd->opcode == SD_GO_IDLE_STATE) {
		sdhc_bflb_send_active_clk(dev, SDH_ACTIVATE_CLK_CNT);
	}

	return sdhc_standard_request(dev, cmd, data);
}

static int sdhc_bflb_get_card_present(const struct device *dev)
{
	ARG_UNUSED(dev);

	/* SDK never checks CARD_INSERTED/CARD_STABLE bits and many
	 * boards (e.g. M1S Dock) lack a card-detect pin, so these bits
	 * stay at their reset default of 0.  Always report present.
	 */

	return 1;
}

static DEVICE_API(sdhc, sdhc_bflb_api) = {
	.reset = sdhc_standard_reset,
	.request = sdhc_bflb_request,
	.set_io = sdhc_bflb_set_io,
	.get_card_present = sdhc_bflb_get_card_present,
	.execute_tuning = sdhc_standard_execute_tuning,
	.card_busy = sdhc_standard_card_busy,
	.get_host_props = sdhc_standard_get_host_props,
	.enable_interrupt = sdhc_standard_enable_interrupt,
	.disable_interrupt = sdhc_standard_disable_interrupt,
};

static int sdhc_bflb_init(const struct device *dev)
{
	const struct sdhc_bflb_config *cfg = dev->config;
	const struct device *clock_ctrl = DEVICE_DT_GET_ANY(bflb_clock_controller);
	struct sdhc_bflb_data *data = dev->data;
	struct sdhc_host_props *props = &data->common.props;
	uint32_t current;
	int ret;

	/* WIFIPLL must be on */
	if (clock_control_get_status(clock_ctrl, (void *)SDH_SRC_CLK_0_ID)
	    != CLOCK_CONTROL_STATUS_ON) {
		LOG_ERR("Source clock is unavailable");
		return -ENOTSUP;
	}

	/* Configure SDH source clock */
	sdhc_bflb_set_glb_clk_div(SDH_GLB_DIV_INIT);
	data->glb_div = SDH_GLB_DIV_INIT;

	/* GLB bus-level reset for SDH (SDK: GLB_AHB_MCU_Software_Reset) */
	sdhc_bflb_bus_reset();

	ret = pinctrl_apply_state(cfg->pcfg, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		LOG_ERR("Failed to apply pinctrl: %d", ret);
		return ret;
	}

	sdhc_standard_host_init(dev);

	/* The Capabilities register does not know the base clock: it is the GLB divider output */
	data->common.base_clock_hz = SDH_SRC_CLK_HZ / SDH_GLB_DIV_INIT;
#ifdef CONFIG_SDHC_BFLB_DMA
	data->common.adma2_table = data->adma2_table;
	data->common.adma2_table_size = sizeof(data->adma2_table);
#endif

	ret = sdhc_standard_init(dev);
	if (ret != 0) {
		return ret;
	}

	/* Configure vendor-specific registers (CLK_BURST_SETUP + TX_CFG), after the
	 * Software Reset For All of sdhc_standard_init().
	 */
	sdhc_bflb_configure_vendor_regs(dev);

	/* The GLB divider passes the source clock on with a divisor of 1 */
	props->f_max = SDH_SRC_CLK_HZ;

	/* Maximum current capabilities of the controller, unless the devicetree gives them */
	current = sdhc_standard_read32(dev, SDHC_REG_MAX_CURRENT_CAP);
	if (props->max_current_330 == 0U) {
		props->max_current_330 =
			FIELD_GET(SDH_MAX_CURRENT_330_MSK, current) * SDH_MAX_CURRENT_UNIT_MA;
	}
	if (props->max_current_300 == 0U) {
		props->max_current_300 =
			FIELD_GET(SDH_MAX_CURRENT_300_MSK, current) * SDH_MAX_CURRENT_UNIT_MA;
	}
	if (props->max_current_180 == 0U) {
		props->max_current_180 =
			FIELD_GET(SDH_MAX_CURRENT_180_MSK, current) * SDH_MAX_CURRENT_UNIT_MA;
	}

	/* Connect and enable IRQ */
	cfg->irq_config_func();

	return 0;
}

#define SDHC_BFLB_IRQ_CONFIG(n)                                                                    \
	static void sdhc_bflb_irq_config_##n(void)                                                 \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQN(n), DT_INST_IRQ(n, priority),                             \
			    sdhc_standard_isr, DEVICE_DT_INST_GET(n), 0);                          \
		irq_enable(DT_INST_IRQN(n));                                                       \
	}

#define SDHC_BFLB_INIT(n)                                                                          \
	PINCTRL_DT_INST_DEFINE(n);                                                                 \
	SDHC_BFLB_IRQ_CONFIG(n)                                                                    \
	static const struct sdhc_bflb_config sdhc_bflb_config_##n = {                              \
		.common = SDHC_STANDARD_COMMON_CONFIG_DT_INST_INIT(n, &sdhc_bflb_standard_ops),    \
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                                         \
		.irq_config_func = sdhc_bflb_irq_config_##n,                                       \
	};                                                                                         \
	static struct sdhc_bflb_data sdhc_bflb_data_##n = {0};                                     \
	DEVICE_DT_INST_DEFINE(n, sdhc_bflb_init, NULL, &sdhc_bflb_data_##n, &sdhc_bflb_config_##n, \
			      POST_KERNEL, CONFIG_SDHC_INIT_PRIORITY, &sdhc_bflb_api);

DT_INST_FOREACH_STATUS_OKAY(SDHC_BFLB_INIT)
