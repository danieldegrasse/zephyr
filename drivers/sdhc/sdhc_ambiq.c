/*
 * Copyright (c) 2025 Ambiq Micro Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT ambiq_sdio

#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/irq.h>
#include <zephyr/drivers/sdhc.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/logging/log.h>
#include <zephyr/pm/device.h>
#include <zephyr/pm/device_runtime.h>
#include <zephyr/sys/util.h>

#include <soc.h>

#include "sdhc_standard_core.h"

LOG_MODULE_REGISTER(ambiq_sdio, CONFIG_SDHC_LOG_LEVEL);

/*
 * The controller follows the SD Host Controller Standard Specification Version 3.00 and is
 * driven by the standard host core. What the SoC adds to it is handled here: its power
 * domain and clocks, and the MCUCTRL register that gates its clocks and delays its input
 * and output taps. That register has the same layout for every controller of the supported
 * SoCs.
 */
#if defined(CONFIG_SOC_SERIES_APOLLO4X)
#define SDIO_BASE_ADDR     SDIO_BASE
#define SDIO_ADDR_INTERVAL 1

#define AMBIQ_SDIO_CTRL_SYSCLKEN   MCUCTRL_SDIOCTRL_SDIOSYSCLKEN_Msk
#define AMBIQ_SDIO_CTRL_XINCLKEN   MCUCTRL_SDIOCTRL_SDIOXINCLKEN_Msk
#define AMBIQ_SDIO_CTRL_ITAPCHGWIN MCUCTRL_SDIOCTRL_SDIOITAPCHGWIN_Msk
#define AMBIQ_SDIO_CTRL_ITAPDLYENA MCUCTRL_SDIOCTRL_SDIOITAPDLYENA_Msk
#define AMBIQ_SDIO_CTRL_ITAPDLYSEL MCUCTRL_SDIOCTRL_SDIOITAPDLYSEL_Msk
#define AMBIQ_SDIO_CTRL_OTAPDLYENA MCUCTRL_SDIOCTRL_SDIOOTAPDLYENA_Msk
#define AMBIQ_SDIO_CTRL_OTAPDLYSEL MCUCTRL_SDIOCTRL_SDIOOTAPDLYSEL_Msk
#else
#define SDIO_BASE_ADDR     SDIO0_BASE
#define SDIO_ADDR_INTERVAL (SDIO1_BASE - SDIO0_BASE)

#define AMBIQ_SDIO_CTRL_SYSCLKEN   MCUCTRL_SDIO0CTRL_SDIO0SYSCLKEN_Msk
#define AMBIQ_SDIO_CTRL_XINCLKEN   MCUCTRL_SDIO0CTRL_SDIO0XINCLKEN_Msk
#define AMBIQ_SDIO_CTRL_ITAPCHGWIN MCUCTRL_SDIO0CTRL_SDIO0ITAPCHGWIN_Msk
#define AMBIQ_SDIO_CTRL_ITAPDLYENA MCUCTRL_SDIO0CTRL_SDIO0ITAPDLYENA_Msk
#define AMBIQ_SDIO_CTRL_ITAPDLYSEL MCUCTRL_SDIO0CTRL_SDIO0ITAPDLYSEL_Msk
#define AMBIQ_SDIO_CTRL_OTAPDLYENA MCUCTRL_SDIO0CTRL_SDIO0OTAPDLYENA_Msk
#define AMBIQ_SDIO_CTRL_OTAPDLYSEL MCUCTRL_SDIO0CTRL_SDIO0OTAPDLYSEL_Msk

#define AMBIQ_SDIO_CLKMGR_USER(inst)                                                               \
	((am_hal_clkmgr_user_id_e)(AM_HAL_CLKMGR_USER_ID_SDIO0 + (inst)))
#define AMBIQ_SDIO_PWRCTRL_PERIPH(inst)                                                            \
	((am_hal_pwrctrl_periph_e)(AM_HAL_PWRCTRL_PERIPH_SDIO0 + (inst)))

BUILD_ASSERT((MCUCTRL_SDIO1CTRL_SDIO1SYSCLKEN_Msk == AMBIQ_SDIO_CTRL_SYSCLKEN) &&
	     (MCUCTRL_SDIO1CTRL_SDIO1XINCLKEN_Msk == AMBIQ_SDIO_CTRL_XINCLKEN) &&
	     (MCUCTRL_SDIO1CTRL_SDIO1ITAPCHGWIN_Msk == AMBIQ_SDIO_CTRL_ITAPCHGWIN) &&
	     (MCUCTRL_SDIO1CTRL_SDIO1ITAPDLYENA_Msk == AMBIQ_SDIO_CTRL_ITAPDLYENA) &&
	     (MCUCTRL_SDIO1CTRL_SDIO1ITAPDLYSEL_Msk == AMBIQ_SDIO_CTRL_ITAPDLYSEL) &&
	     (MCUCTRL_SDIO1CTRL_SDIO1OTAPDLYENA_Msk == AMBIQ_SDIO_CTRL_OTAPDLYENA) &&
	     (MCUCTRL_SDIO1CTRL_SDIO1OTAPDLYSEL_Msk == AMBIQ_SDIO_CTRL_OTAPDLYSEL),
	     "SDIO0CTRL and SDIO1CTRL differ");
#endif

#define AMBIQ_SDIO_CTRL_CLOCKS (AMBIQ_SDIO_CTRL_SYSCLKEN | AMBIQ_SDIO_CTRL_XINCLKEN)

/* Largest tap delay settings */
#define AMBIQ_SDIO_TX_DELAY_MAX 15U
#define AMBIQ_SDIO_RX_DELAY_MAX 31U

/* Time for the controller clocks to be stable once they are enabled, in microseconds */
#define AMBIQ_SDIO_CLOCK_STABLE_US 10000U

/* Maximum current advertised for each voltage unless devicetree provides it, in mA */
#define AMBIQ_SDIO_MAX_CURRENT_MA 1020U

/*
 * Lines of the ADMA2 descriptor table. One line describes up to 64 KiB; data that needs more
 * lines is transferred through the Buffer Data Port.
 */
#define AMBIQ_SDIO_ADMA2_LINES 16U

struct ambiq_sdio_config {
	struct sdhc_standard_host_common_config common;
	const struct pinctrl_dev_config *pincfg;
	void (*irq_config_func)(const struct device *dev);
	uint8_t inst;
	uint8_t tx_delay;
	uint8_t rx_delay;
};

struct ambiq_sdio_data {
	struct sdhc_standard_host_common_data common;
#ifdef CONFIG_PM_DEVICE
	/* Registers that the controller loses while it is powered off */
	uint32_t host_ctrl1;
	uint32_t clock_ctrl;
	uint32_t int_stat_en;
	uint32_t int_sig_en;
	uint16_t host_ctrl2;
#endif /* CONFIG_PM_DEVICE */
};

#if defined(CONFIG_SOC_SERIES_APOLLO4X)
static volatile uint32_t *ambiq_sdio_ctrl_reg(uint8_t inst)
{
	ARG_UNUSED(inst);

	return &MCUCTRL->SDIOCTRL;
}

static int ambiq_sdio_periph_enable(uint8_t inst)
{
	volatile uint32_t *ctrl = ambiq_sdio_ctrl_reg(inst);

	if (am_hal_pwrctrl_periph_enable(AM_HAL_PWRCTRL_PERIPH_SDIO) != AM_HAL_STATUS_SUCCESS) {
		return -EIO;
	}

	/* The clocks stay enabled while the controller is powered off */
	if ((*ctrl & AMBIQ_SDIO_CTRL_CLOCKS) != AMBIQ_SDIO_CTRL_CLOCKS) {
		*ctrl |= AMBIQ_SDIO_CTRL_CLOCKS;
		k_busy_wait(AMBIQ_SDIO_CLOCK_STABLE_US);
	}

	return 0;
}

static int ambiq_sdio_periph_disable(uint8_t inst)
{
	ARG_UNUSED(inst);

	if (am_hal_pwrctrl_periph_disable(AM_HAL_PWRCTRL_PERIPH_SDIO) != AM_HAL_STATUS_SUCCESS) {
		return -EIO;
	}

	return 0;
}

/*
 * The DAXI buffers the accesses of the CPU to the memory that the controller accesses by
 * DMA. Flush it before a command is issued, for the controller to fetch the ADMA2
 * descriptors and the data that were just written.
 */
static void ambiq_sdio_write32(const struct device *dev, uint32_t reg, uint32_t value)
{
	if (reg == SDHC_REG_TRANSFER_MODE) {
		(void)am_hal_daxi_control(AM_HAL_DAXI_CONTROL_FLUSH, NULL);
	}

	sys_write32(value, SDHC_STANDARD_DEV_MMIO_GET(dev) + reg);
}

static struct sdhc_standard_host_ops ambiq_sdio_ops = {
	.write32 = ambiq_sdio_write32,
};

#define AMBIQ_SDIO_OPS (&ambiq_sdio_ops)

/* Make the CPU read the data that the controller wrote by DMA instead of what the DAXI holds */
static void ambiq_sdio_dma_done(void)
{
	(void)am_hal_daxi_control(AM_HAL_DAXI_CONTROL_INVALIDATE, NULL);
}
#else
static volatile uint32_t *ambiq_sdio_ctrl_reg(uint8_t inst)
{
	return (inst == 0U) ? &MCUCTRL->SDIO0CTRL : &MCUCTRL->SDIO1CTRL;
}

static int ambiq_sdio_periph_enable(uint8_t inst)
{
	am_hal_clkmgr_user_id_e user = AMBIQ_SDIO_CLKMGR_USER(inst);
	am_hal_pwrctrl_periph_e periph = AMBIQ_SDIO_PWRCTRL_PERIPH(inst);

	if (am_hal_clkmgr_clock_request(AM_HAL_CLKMGR_CLK_ID_HFRC, user) != AM_HAL_STATUS_SUCCESS) {
		return -EIO;
	}

	if (am_hal_pwrctrl_periph_enable(periph) != AM_HAL_STATUS_SUCCESS) {
		(void)am_hal_clkmgr_clock_release(AM_HAL_CLKMGR_CLK_ID_HFRC, user);
		return -EIO;
	}

	*ambiq_sdio_ctrl_reg(inst) |= AMBIQ_SDIO_CTRL_CLOCKS;

	return 0;
}

static int ambiq_sdio_periph_disable(uint8_t inst)
{
	am_hal_clkmgr_user_id_e user = AMBIQ_SDIO_CLKMGR_USER(inst);
	am_hal_pwrctrl_periph_e periph = AMBIQ_SDIO_PWRCTRL_PERIPH(inst);
	int ret = 0;

	*ambiq_sdio_ctrl_reg(inst) &= ~AMBIQ_SDIO_CTRL_CLOCKS;

	if (am_hal_pwrctrl_periph_disable(periph) != AM_HAL_STATUS_SUCCESS) {
		ret = -EIO;
	}

	if (am_hal_clkmgr_clock_release(AM_HAL_CLKMGR_CLK_ID_HFRC, user) != AM_HAL_STATUS_SUCCESS) {
		ret = -EIO;
	}

	return ret;
}

#define AMBIQ_SDIO_OPS NULL

/* The standard host core maintains the data cache */
static void ambiq_sdio_dma_done(void)
{
}
#endif /* CONFIG_SOC_SERIES_APOLLO4X */

static int ambiq_sdio_pm_get(const struct device *dev)
{
	int ret = pm_device_runtime_get(dev);

	if (ret < 0) {
		LOG_ERR_PM_DEVICE_RUNTIME_GET(dev, ret);
	}

	return ret;
}

static void ambiq_sdio_pm_put(const struct device *dev)
{
	/*
	 * Use async put to avoid useless device suspension/resumption
	 * when doing consecutive transmission.
	 */
	int ret = pm_device_runtime_put_async(dev, K_MSEC(2));

	if (ret < 0) {
		LOG_ERR_PM_DEVICE_RUNTIME_PUT(dev, ret);
	}
}

static int ambiq_sdio_reset(const struct device *dev)
{
	int ret = ambiq_sdio_pm_get(dev);

	if (ret < 0) {
		return ret;
	}

	ret = sdhc_standard_reset(dev);
	ambiq_sdio_pm_put(dev);

	return ret;
}

static int ambiq_sdio_request(const struct device *dev, struct sdhc_command *cmd,
			      struct sdhc_data *data)
{
	int ret = ambiq_sdio_pm_get(dev);

	if (ret < 0) {
		return ret;
	}

	ret = sdhc_standard_request(dev, cmd, data);
	if (data != NULL) {
		ambiq_sdio_dma_done();
	}
	ambiq_sdio_pm_put(dev);

	return ret;
}

static int ambiq_sdio_set_io(const struct device *dev, struct sdhc_io *ios)
{
	int ret = ambiq_sdio_pm_get(dev);

	if (ret < 0) {
		return ret;
	}

	ret = sdhc_standard_set_io(dev, ios);
	ambiq_sdio_pm_put(dev);

	return ret;
}

static int ambiq_sdio_get_card_present(const struct device *dev)
{
	int ret = ambiq_sdio_pm_get(dev);

	if (ret < 0) {
		return ret;
	}

	ret = sdhc_standard_get_card_present(dev);
	ambiq_sdio_pm_put(dev);

	return ret;
}

/*
 * The controller is not tuned with the Sampling Clock Tuning Procedure: the delays of its
 * output and input taps are fixed by the board.
 */
static int ambiq_sdio_execute_tuning(const struct device *dev)
{
	const struct ambiq_sdio_config *config = dev->config;
	volatile uint32_t *ctrl = ambiq_sdio_ctrl_reg(config->inst);
	int ret;

	/* Timing delay is disabled if both TX and RX delay are set into 0 */
	if ((config->tx_delay == 0U) && (config->rx_delay == 0U)) {
		return 0;
	}

	ret = ambiq_sdio_pm_get(dev);
	if (ret < 0) {
		return ret;
	}

	/* Gate the output of the tap delay lines while the delays change to avoid glitches */
	*ctrl |= AMBIQ_SDIO_CTRL_ITAPCHGWIN;

	*ctrl = (*ctrl & ~AMBIQ_SDIO_CTRL_OTAPDLYSEL) |
		FIELD_PREP(AMBIQ_SDIO_CTRL_OTAPDLYSEL, config->tx_delay);
	*ctrl |= AMBIQ_SDIO_CTRL_OTAPDLYENA;

	*ctrl = (*ctrl & ~AMBIQ_SDIO_CTRL_ITAPDLYSEL) |
		FIELD_PREP(AMBIQ_SDIO_CTRL_ITAPDLYSEL, config->rx_delay);
	*ctrl |= AMBIQ_SDIO_CTRL_ITAPDLYENA;

	*ctrl &= ~AMBIQ_SDIO_CTRL_ITAPCHGWIN;

	ambiq_sdio_pm_put(dev);

	return 0;
}

static int ambiq_sdio_card_busy(const struct device *dev)
{
	int ret = ambiq_sdio_pm_get(dev);

	if (ret < 0) {
		return ret;
	}

	ret = sdhc_standard_card_busy(dev);
	ambiq_sdio_pm_put(dev);

	return ret;
}

static int ambiq_sdio_enable_interrupt(const struct device *dev, sdhc_interrupt_cb_t callback,
				       int sources, void *user_data)
{
	int ret = ambiq_sdio_pm_get(dev);

	if (ret < 0) {
		return ret;
	}

	ret = sdhc_standard_enable_interrupt(dev, callback, sources, user_data);
	ambiq_sdio_pm_put(dev);

	return ret;
}

static int ambiq_sdio_disable_interrupt(const struct device *dev, int sources)
{
	int ret = ambiq_sdio_pm_get(dev);

	if (ret < 0) {
		return ret;
	}

	ret = sdhc_standard_disable_interrupt(dev, sources);
	ambiq_sdio_pm_put(dev);

	return ret;
}

static DEVICE_API(sdhc, ambiq_sdio_api) = {
	.reset = ambiq_sdio_reset,
	.request = ambiq_sdio_request,
	.set_io = ambiq_sdio_set_io,
	.get_card_present = ambiq_sdio_get_card_present,
	.execute_tuning = ambiq_sdio_execute_tuning,
	.card_busy = ambiq_sdio_card_busy,
	.get_host_props = sdhc_standard_get_host_props,
	.enable_interrupt = ambiq_sdio_enable_interrupt,
	.disable_interrupt = ambiq_sdio_disable_interrupt,
};

/*
 * Advertise what the controller supports as it is integrated in the SoC, whatever its
 * Capabilities register and devicetree report.
 */
static void ambiq_sdio_props_init(const struct device *dev)
{
	const struct sdhc_standard_host_common_config *config = DEV_CFG(dev);
	struct sdhc_host_props *props = &DEV_DATA(dev)->props;
	struct sdhc_host_caps *caps = &props->host_caps;

	caps->vol_330_support = IS_ENABLED(CONFIG_SOC_SERIES_APOLLO5X) ? 1U : 0U;
	caps->vol_300_support = 0U;
	caps->vol_180_support = 1U;
	caps->suspend_res_support = 1U;
	caps->sdio_async_interrupt_support = 1U;
	caps->bus_8_bit_support = 1U;
	caps->high_spd_support = 1U;
	caps->sdr50_support = 1U;
	caps->sdr104_support = 1U;
	caps->ddr50_support = 1U;
	sdhc_common_dt_caps_restrict(caps, &config->common);

	props->bus_4_bit_support = true;
	props->hs200_support = true;

	if (props->max_current_330 == 0U) {
		props->max_current_330 = AMBIQ_SDIO_MAX_CURRENT_MA;
	}
	if (props->max_current_300 == 0U) {
		props->max_current_300 = AMBIQ_SDIO_MAX_CURRENT_MA;
	}
	if (props->max_current_180 == 0U) {
		props->max_current_180 = AMBIQ_SDIO_MAX_CURRENT_MA;
	}
}

static int ambiq_sdio_init(const struct device *dev)
{
	const struct ambiq_sdio_config *config = dev->config;
	int ret;

	LOG_DBG("Ambiq SDIO Initialize Host #%d", config->inst);

	ret = pinctrl_apply_state(config->pincfg, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		return ret;
	}

	ret = ambiq_sdio_periph_enable(config->inst);
	if (ret < 0) {
		LOG_ERR("Could not power on the controller");
		return ret;
	}

	sdhc_standard_host_init(dev);

	ret = sdhc_standard_init(dev);
	if (ret < 0) {
		(void)ambiq_sdio_periph_disable(config->inst);
		return ret;
	}

	ambiq_sdio_props_init(dev);

	config->irq_config_func(dev);

	return 0;
}

#ifdef CONFIG_PM_DEVICE
static int ambiq_sdio_suspend(const struct device *dev)
{
	const struct ambiq_sdio_config *config = dev->config;
	struct ambiq_sdio_data *data = dev->data;
	unsigned int key = irq_lock();

	data->host_ctrl1 = sdhc_standard_read32(dev, SDHC_REG_HOST_CTRL1);
	data->clock_ctrl = sdhc_standard_read32(dev, SDHC_REG_CLOCK_CTRL);
	data->int_stat_en = sdhc_standard_read32(dev, SDHC_REG_NORMAL_INT_STAT_EN);
	data->int_sig_en = sdhc_standard_read32(dev, SDHC_REG_NORMAL_INT_SIG_EN);
	data->host_ctrl2 = sdhc_standard_read16(dev, SDHC_REG_HOST_CTRL2);

	sdhc_standard_write32(dev, SDHC_REG_NORMAL_INT_SIG_EN, 0U);
	sdhc_standard_write32(dev, SDHC_REG_NORMAL_INT_STAT_EN, 0U);

	irq_unlock(key);

	return ambiq_sdio_periph_disable(config->inst);
}

static int ambiq_sdio_resume(const struct device *dev)
{
	const struct ambiq_sdio_config *config = dev->config;
	struct ambiq_sdio_data *data = dev->data;
	uint16_t clock = (uint16_t)data->clock_ctrl;
	int ret;

	ret = ambiq_sdio_periph_enable(config->inst);
	if (ret < 0) {
		return ret;
	}

	/* Bus width, speed and DMA mode, and the bus voltage before bus power */
	sdhc_standard_write32(dev, SDHC_REG_HOST_CTRL1,
			      data->host_ctrl1 & ~((uint32_t)SDHC_POWER_CTRL_BUS_POWER << 8));
	sdhc_standard_write32(dev, SDHC_REG_HOST_CTRL1, data->host_ctrl1);

	/* Signal voltage, bus speed mode and driver strength, while the SD clock is stopped */
	sdhc_standard_write16(dev, SDHC_REG_HOST_CTRL2, data->host_ctrl2);

	if ((clock & SDHC_CLOCK_CONTROL_INTERNAL) != 0U) {
		ret = sdhc_standard_internal_clock_setup(dev, clock);
		if (ret < 0) {
			(void)ambiq_sdio_periph_disable(config->inst);
			return ret;
		}
	}

	sdhc_standard_write8(dev, SDHC_REG_TIMEOUT_CTRL, (uint8_t)(data->clock_ctrl >> 16));

	if ((clock & SDHC_CLOCK_CONTROL_CARD) != 0U) {
		sdhc_standard_sd_clock_supply(dev);
	}

	sdhc_standard_write32(dev, SDHC_REG_NORMAL_INT_STAT_EN, data->int_stat_en);
	sdhc_standard_write32(dev, SDHC_REG_NORMAL_INT_SIG_EN, data->int_sig_en);

	return 0;
}

/*
 * The controller is powered off while it is suspended. The settings that the standard host
 * core applied to it are saved and restored, so that the state of the core stays valid.
 */
static int ambiq_sdio_pm_action(const struct device *dev, enum pm_device_action action)
{
	switch (action) {
	case PM_DEVICE_ACTION_RESUME:
		return ambiq_sdio_resume(dev);
	case PM_DEVICE_ACTION_SUSPEND:
		return ambiq_sdio_suspend(dev);
	default:
		return -ENOTSUP;
	}
}
#endif /* CONFIG_PM_DEVICE */

#define AMBIQ_SDIO_INST(n) ((DT_INST_REG_ADDR(n) - SDIO_BASE_ADDR) / SDIO_ADDR_INTERVAL)

#define AMBIQ_SDIO_INIT(n)                                                                         \
	BUILD_ASSERT(AMBIQ_SDIO_INST(n) < AM_REG_SDIO_NUM_MODULES, "Unknown SDIO controller");     \
	BUILD_ASSERT(DT_INST_PROP(n, txdelay) <= AMBIQ_SDIO_TX_DELAY_MAX,                          \
		     "txdelay is out of range");                                                   \
	BUILD_ASSERT(DT_INST_PROP(n, rxdelay) <= AMBIQ_SDIO_RX_DELAY_MAX,                          \
		     "rxdelay is out of range");                                                   \
                                                                                                   \
	static void sdio_##n##_irq_config_func(const struct device *dev)                           \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQN(n), DT_INST_IRQ(n, priority), sdhc_standard_isr,          \
			    DEVICE_DT_INST_GET(n), 0);                                             \
		irq_enable(DT_INST_IRQN(n));                                                       \
	}                                                                                          \
                                                                                                   \
	PINCTRL_DT_INST_DEFINE(n);                                                                 \
                                                                                                   \
	static uint8_t ambiq_sdio_adma2_table_##n[AMBIQ_SDIO_ADMA2_LINES *                         \
						   sizeof(struct sdhc_adma2_desc)]                 \
		__aligned(CONFIG_SDHC_BUFFER_ALIGNMENT);                                           \
                                                                                                   \
	static const struct ambiq_sdio_config ambiq_sdio_config_##n = {                            \
		.common = SDHC_STANDARD_COMMON_CONFIG_DT_INST_INIT(n, AMBIQ_SDIO_OPS),             \
		.pincfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                                       \
		.irq_config_func = sdio_##n##_irq_config_func,                                     \
		.inst = AMBIQ_SDIO_INST(n),                                                        \
		.tx_delay = DT_INST_PROP(n, txdelay),                                              \
		.rx_delay = DT_INST_PROP(n, rxdelay),                                              \
	};                                                                                         \
                                                                                                   \
	static struct ambiq_sdio_data ambiq_sdio_data_##n = {                                      \
		.common = {                                                                        \
			.adma2_table = ambiq_sdio_adma2_table_##n,                                 \
			.adma2_table_size = sizeof(ambiq_sdio_adma2_table_##n),                    \
		},                                                                                 \
	};                                                                                         \
	PM_DEVICE_DT_INST_DEFINE(n, ambiq_sdio_pm_action);                                         \
	DEVICE_DT_INST_DEFINE(n, &ambiq_sdio_init, PM_DEVICE_DT_INST_GET(n), &ambiq_sdio_data_##n, \
			      &ambiq_sdio_config_##n, POST_KERNEL, CONFIG_SDHC_INIT_PRIORITY,      \
			      &ambiq_sdio_api);

DT_INST_FOREACH_STATUS_OKAY(AMBIQ_SDIO_INIT)
