/*
 * Copyright (c) 2023 Intel Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT intel_emmc_host

#include <zephyr/kernel.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/sdhc.h>
#if DT_ANY_INST_ON_BUS_STATUS_OKAY(pcie)
#include <zephyr/drivers/pcie/pcie.h>
#endif

#include "sdhc_standard_core.h"

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(emmc_hc, CONFIG_SDHC_LOG_LEVEL);

/*
 * HS400 encoding of the UHS Mode Select field of the Host Control 2 register. The SD Host
 * Controller Standard Specification reserves it.
 */
#define EMMC_HOST_CTRL2_UHS_HS400 0x5U

typedef void (*emmc_isr_cb_t)(const struct device *dev);

struct emmc_config {
	struct sdhc_standard_host_common_config host;
#if DT_ANY_INST_ON_BUS_STATUS_OKAY(pcie)
	struct pcie_dev *pcie;
#endif
	emmc_isr_cb_t config_func;
};

struct emmc_data {
	struct sdhc_standard_host_common_data host;
#ifdef CONFIG_INTEL_EMMC_HOST_DMA
	/* Sized for the 12-byte descriptor lines of 64-bit addresses */
	uint8_t adma2_table[CONFIG_INTEL_EMMC_HOST_ADMA_DESC_SIZE *
			    sizeof(struct sdhc_adma2_desc64)] __aligned(sizeof(uint32_t));
#endif
	/* HS400 is selected: the standard core does not track this bus speed mode */
	bool hs400;
};

static void emmc_hs400_select(const struct device *dev)
{
	uint16_t control2 = sdhc_standard_read16(dev, SDHC_REG_HOST_CTRL2);
	uint8_t control1 = sdhc_standard_read8(dev, SDHC_REG_HOST_CTRL1);

	/* High Speed Enable is cleared as for the UHS-I modes */
	control1 &= ~SDHC_HOST_CTRL1_HIGH_SPEED;
	control2 &= ~SDHC_HOST_CTRL2_UHS_MASK;
	control2 |= EMMC_HOST_CTRL2_UHS_HS400;

	sdhc_standard_write8(dev, SDHC_REG_HOST_CTRL1, control1);
	sdhc_standard_write16(dev, SDHC_REG_HOST_CTRL2, control2);
}

static int emmc_set_io(const struct device *dev, struct sdhc_io *ios)
{
	struct emmc_data *emmc = dev->data;
	bool hs400 = ios->timing == SDHC_TIMING_HS400;
	struct sdhc_io std = *ios;
	int ret;

	/* The standard core applies everything but a change to or from HS400 */
	if ((!hs400 && !emmc->hs400) || (ios->timing == 0)) {
		return sdhc_standard_set_io(dev, ios);
	}

	if (hs400 && !emmc->host.props.hs400_support) {
		return -ENOTSUP;
	}

	/* Apply the other settings and stop the SD clock while the bus speed mode changes */
	std.timing = 0;
	std.clock = 0;
	ret = sdhc_standard_set_io(dev, &std);
	if (ret != 0) {
		return ret;
	}

	if (hs400) {
		emmc_hs400_select(dev);
		/* Supply the SD clock, leaving the bus speed mode alone */
		std.clock = ios->clock;
	} else {
		/* The standard core still holds the bus speed mode that preceded HS400 */
		ret = sdhc_standard_timing_set(dev, ios->timing);
		if (ret != 0) {
			return ret;
		}
		std = *ios;
	}
	emmc->hs400 = hs400;

	return sdhc_standard_set_io(dev, &std);
}

static int emmc_execute_tuning(const struct device *dev)
{
	if (!IS_ENABLED(CONFIG_INTEL_EMMC_HOST_TUNING)) {
		return 0;
	}

	return sdhc_standard_execute_tuning(dev);
}

static int emmc_init(const struct device *dev)
{
	struct emmc_data *emmc = dev->data;
	const struct emmc_config *config = dev->config;
	int ret;

#if DT_ANY_INST_ON_BUS_STATUS_OKAY(pcie)
	if (config->pcie != NULL) {
		struct pcie_bar mbar;

		if (config->pcie->bdf == PCIE_BDF_NONE) {
			LOG_ERR("Cannot probe eMMC PCI device: %x", config->pcie->id);
			return -ENODEV;
		}

		if (!pcie_probe_mbar(config->pcie->bdf, 0, &mbar)) {
			LOG_ERR("eMMC MBAR not found");
			return -EINVAL;
		}

		pcie_get_mbar(config->pcie->bdf, 0, &mbar);
		pcie_set_cmd(config->pcie->bdf, PCIE_CONF_CMDSTAT_MEM, true);
		/* BAR0 is the standard register set */
		device_map(DEVICE_MMIO_NAMED_RAM_PTR(dev, sdhc_base), mbar.phys_addr, mbar.size,
			   K_MEM_CACHE_NONE);
		pcie_set_cmd(config->pcie->bdf, PCIE_CONF_CMDSTAT_MASTER, true);
		sdhc_common_dt_props_init(&emmc->host.props, &config->host.common);
	} else
#endif
	{
		sdhc_standard_host_init(dev);
	}

	LOG_DBG("MMC Device MMIO: %p", (void *)SDHC_STANDARD_DEV_MMIO_GET(dev));

#ifdef CONFIG_INTEL_EMMC_HOST_DMA
	emmc->host.adma2_table = emmc->adma2_table;
	emmc->host.adma2_table_size = sizeof(emmc->adma2_table);
#endif
	emmc->host.polling = !IS_ENABLED(CONFIG_INTEL_EMMC_HOST_INTR);

	ret = sdhc_standard_init(dev);
	if (ret != 0) {
		return ret;
	}

	/*
	 * eMMC only controller: the 4-bit and 8-bit bus widths are reported regardless of the
	 * bus-width property and of the Capabilities register.
	 */
	emmc->host.props.host_caps.bus_8_bit_support = 1;
	emmc->host.props.bus_4_bit_support = true;
	/* The enhanced strobe is not implemented */
	emmc->host.props.hs400_enhanced_strobe_support = false;

	if (IS_ENABLED(CONFIG_INTEL_EMMC_HOST_INTR)) {
		config->config_func(dev);
	}

	return 0;
}

static DEVICE_API(sdhc, emmc_api) = {
	.reset = sdhc_standard_reset,
	.request = sdhc_standard_request,
	.set_io = emmc_set_io,
	.get_card_present = sdhc_standard_get_card_present,
	.execute_tuning = emmc_execute_tuning,
	.card_busy = sdhc_standard_card_busy,
	.get_host_props = sdhc_standard_get_host_props,
	.enable_interrupt = sdhc_standard_enable_interrupt,
	.disable_interrupt = sdhc_standard_disable_interrupt,
};

#define EMMC_HOST_IRQ_FLAGS0(n) 0
#define EMMC_HOST_IRQ_FLAGS1(n) DT_INST_IRQ(n, flags)
#define EMMC_HOST_IRQ_FLAGS(n)\
	_CONCAT(EMMC_HOST_IRQ_FLAGS, DT_INST_IRQ_HAS_CELL(n, flags))(n)

/* Not PCI(e) */
#define EMMC_HOST_IRQ_CONFIG_PCIE0(n)                                                              \
	static void emmc_config_##n(const struct device *port)                                     \
	{                                                                                          \
		ARG_UNUSED(port);                                                                  \
		IRQ_CONNECT(DT_INST_IRQN(n), DT_INST_IRQ(n, priority), sdhc_standard_isr,          \
			    DEVICE_DT_INST_GET(n), EMMC_HOST_IRQ_FLAGS(n));                        \
		irq_enable(DT_INST_IRQN(n));                                                       \
	}

/* PCI(e) with auto IRQ detection */
#define EMMC_HOST_IRQ_CONFIG_PCIE1(n)                                                              \
	static void emmc_config_##n(const struct device *port)                                     \
	{                                                                                          \
		BUILD_ASSERT(DT_INST_IRQN(n) == PCIE_IRQ_DETECT,                                   \
			     "Only runtime IRQ configuration is supported");                       \
		const struct emmc_config *const dev_cfg = port->config;                            \
		unsigned int irq = pcie_alloc_irq(dev_cfg->pcie->bdf);                             \
                                                                                                   \
		if (irq == PCIE_CONF_INTR_IRQ_NONE) {                                              \
			return;                                                                    \
		}                                                                                  \
		pcie_connect_dynamic_irq(dev_cfg->pcie->bdf, irq, DT_INST_IRQ(n, priority),        \
					 (void (*)(const void *))sdhc_standard_isr,                \
					 DEVICE_DT_INST_GET(n), EMMC_HOST_IRQ_FLAGS(n));           \
		pcie_irq_enable(dev_cfg->pcie->bdf, irq);                                          \
	}

#define EMMC_HOST_IRQ_CONFIG(n) _CONCAT(EMMC_HOST_IRQ_CONFIG_PCIE, DT_INST_ON_BUS(n, pcie))(n)

#define INIT_PCIE0(n)
#define INIT_PCIE1(n) DEVICE_PCIE_INST_INIT(n, pcie),
#define INIT_PCIE(n)  _CONCAT(INIT_PCIE, DT_INST_ON_BUS(n, pcie))(n)

#define HOST_INIT_PCIE0(n) SDHC_STANDARD_COMMON_CONFIG_DT_INST_INIT(n, NULL)
/* A PCI(e) function has no reg property: emmc_init() maps BAR0 as the standard register set */
#define HOST_INIT_PCIE1(n) {.common = SDHC_COMMON_CONFIG_DT_INST_INIT(n)}
#define HOST_INIT(n)       _CONCAT(HOST_INIT_PCIE, DT_INST_ON_BUS(n, pcie))(n)

#define DEFINE_PCIE0(n)
#define DEFINE_PCIE1(n)          DEVICE_PCIE_INST_DECLARE(n)
#define EMMC_HOST_PCIE_DEFINE(n) _CONCAT(DEFINE_PCIE, DT_INST_ON_BUS(n, pcie))(n)

#define EMMC_HOST_DEV_CFG(n)                                                                       \
	EMMC_HOST_PCIE_DEFINE(n);                                                                  \
	EMMC_HOST_IRQ_CONFIG(n);                                                                   \
	static const struct emmc_config emmc_config_data_##n = {                                   \
		.host = HOST_INIT(n),                                                              \
		INIT_PCIE(n)                                                                       \
		.config_func = emmc_config_##n,                                                    \
	};                                                                                         \
                                                                                                   \
	static struct emmc_data emmc_priv_data_##n;                                                \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, emmc_init, NULL, &emmc_priv_data_##n, &emmc_config_data_##n,      \
			      POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEVICE, &emmc_api);

DT_INST_FOREACH_STATUS_OKAY(EMMC_HOST_DEV_CFG)
