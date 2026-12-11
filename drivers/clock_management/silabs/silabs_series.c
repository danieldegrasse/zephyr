/*
 * Copyright (c) 2026 Silicon Laboratories Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/devicetree.h>
#include <zephyr/drivers/clock_management/clock_driver.h>
#include <zephyr/drivers/clock_management/clock_helpers.h>
#include <zephyr/sys/util.h>

#include <em_cmu.h>
#include <em_device.h>
#include <sl_clock_manager.h>
#include <sl_power_manager.h>

#include "silabs_series.h"

/* Address of a CMU register, in the security state that the image runs in */
#define CMU_REG(offset) ((uintptr_t)CMU + (offset))

/*
 * Oscillators and PLLs. The clock manager configures them at boot from the
 * properties of their nodes. Here they are root clocks with a rate.
 */

static clock_freq_t silabs_root_get_rate(const struct clk *clk_hw)
{
	uint32_t rate;

	if (sl_clock_manager_get_oscillator_frequency((sl_oscillator_t)(uintptr_t)clk_hw->hw_data,
						      &rate) != SL_STATUS_OK) {
		return -EIO;
	}

	return (clock_freq_t)rate;
}

static const struct clock_management_root_api silabs_root_api = {
	.get_rate = silabs_root_get_rate,
};

#define SILABS_ROOT_DEFINE(node_id, oscillator)                                                    \
	ROOT_CLOCK_DT_DEFINE(node_id, (void *)oscillator, &silabs_root_api)

DT_FOREACH_STATUS_OKAY_VARGS(silabs_hfxo, SILABS_ROOT_DEFINE, SL_OSCILLATOR_HFXO)
DT_FOREACH_STATUS_OKAY_VARGS(silabs_series2_lfxo, SILABS_ROOT_DEFINE, SL_OSCILLATOR_LFXO)
DT_FOREACH_STATUS_OKAY_VARGS(silabs_series2_hfrcodpll, SILABS_ROOT_DEFINE, SL_OSCILLATOR_HFRCODPLL)
DT_FOREACH_STATUS_OKAY_VARGS(silabs_series2_hfrcoem23, SILABS_ROOT_DEFINE, SL_OSCILLATOR_HFRCOEM23)
DT_FOREACH_STATUS_OKAY_VARGS(silabs_series2_lfrco, SILABS_ROOT_DEFINE, SL_OSCILLATOR_LFRCO)

/* A source that is not enabled in devicetree has no clock */
#define SILABS_MUX_INPUT(node_id, prop, idx)                                                       \
	COND_CODE_1(DT_NODE_HAS_STATUS_OKAY(DT_PHANDLE_BY_IDX(node_id, prop, idx)),                \
		    (CLOCK_DT_GET(DT_PHANDLE_BY_IDX(node_id, prop, idx))), (NULL)),

/*
 * Bus clock gates. The node is a child of the node of its CLKENx register
 * and has the bit of the gate in its reg property. The gate identifier of
 * the clock manager holds the index of that register and the bit.
 *
 * A multiplexer that is the input of one gate and of no other clock is one
 * clock object with that gate: the clock of one peripheral, which has a
 * source selection and a gate. The data of a gate and of a multiplexer have
 * the gate identifier at the same offset, so one function gates both.
 */

#define SILABS_NO_GATE (-1)

#define SILABS_GATE_ID(node_id)                                                                    \
	((((DT_REG_ADDR(DT_PARENT(node_id)) - offsetof(CMU_TypeDef, CLKEN0)) / sizeof(uint32_t))   \
	  << 6) | DT_REG_ADDR(node_id))

struct silabs_gate_config {
	STANDARD_CLK_SUBSYS_DATA_DEFINE
	uint16_t reserved;
	int16_t gate;
};

struct silabs_mux_config {
	MUX_CLK_SUBSYS_DATA_DEFINE
	uint8_t shift;
	int16_t gate;
	uint16_t reg;
	uint8_t width;
};

BUILD_ASSERT(offsetof(struct silabs_gate_config, gate) == offsetof(struct silabs_mux_config, gate));

static int silabs_gate_on_off(const struct clk *clk_hw, bool on)
{
	const struct silabs_gate_config *config = clk_hw->hw_data;
	uint32_t bus_clock = (uint32_t)config->gate;
	sl_status_t status;

	if (config->gate < 0) {
		/* A multiplexer with no gate runs when its source runs */
		return 0;
	}

	if (on) {
		status = sl_clock_manager_enable_bus_clock(&bus_clock);
	} else {
		status = sl_clock_manager_disable_bus_clock(&bus_clock);
	}

	return (status == SL_STATUS_OK) ? 0 : -EIO;
}

/* Turn a gate on or off from a clock state */
static int silabs_gate_configure(const struct clk *clk_hw, const void *data)
{
	return silabs_gate_on_off(clk_hw, ((uintptr_t)data & 1U) != 0U);
}

/* Expands to "1," for each gate node whose input is node_id */
#define SILABS_GATE_OF(gate_id, node_id)                                                           \
	IF_ENABLED(DT_NODE_HAS_PROP(gate_id, input),                                               \
		   (IF_ENABLED(IS_EQ(DT_DEP_ORD(DT_PHANDLE(gate_id, input)), DT_DEP_ORD(node_id)), \
			       (1,))))

/*
 * 1 if the multiplexer node_id is the input of exactly one clock node and
 * that node is a gate, 0 otherwise.
 */
#define SILABS_MUX_HAS_OWN_GATE(node_id)                                                           \
	UTIL_AND(IS_EQ(NUM_VA_ARGS_LESS_1(DT_SUPPORTS_CLK_ORDS(node_id) 0), 1),                    \
		 IS_EQ(NUM_VA_ARGS_LESS_1(DT_FOREACH_STATUS_OKAY_VARGS(silabs_series_clock_gate,   \
								       SILABS_GATE_OF, node_id) 0),\
		       1))

/*
 * Branch multiplexers. The node is a child of the node of its register and
 * has the position and the width of the select field in its reg property.
 */

static int silabs_mux_get_parent(const struct clk *clk_hw)
{
	const struct silabs_mux_config *config = clk_hw->hw_data;

	return clock_management_mux_get_parent(CMU_REG(config->reg), config->width, config->shift,
					       config->parent_cnt);
}

static int silabs_mux_configure_recalc(const struct clk *clk_hw, const void *mux)
{
	const struct silabs_mux_config *config = clk_hw->hw_data;
	uint32_t idx = (uint32_t)(uintptr_t)mux;

	if ((idx & SILABS_GATE_CFG_FLAG) != 0U) {
		/* A configuration of the gate keeps the source */
		return silabs_mux_get_parent(clk_hw);
	}

	if ((idx >= config->parent_cnt) || (config->parents[idx] == NULL)) {
		return -ENODEV;
	}

	return (int)idx;
}

static int silabs_mux_configure(const struct clk *clk_hw, const void *mux)
{
	const struct silabs_mux_config *config = clk_hw->hw_data;
	int ret;

	if (((uintptr_t)mux & SILABS_GATE_CFG_FLAG) != 0U) {
		return silabs_gate_configure(clk_hw, mux);
	}

	ret = silabs_mux_configure_recalc(clk_hw, mux);
	if (ret < 0) {
		return ret;
	}

	ret = clock_management_mux_set_parent(CMU_REG(config->reg), config->width, config->shift,
					      config->parent_cnt, (uint32_t)(uintptr_t)mux);
	if (IS_ENABLED(CONFIG_SILABS_SISDK_POWER_MANAGER)) {
		/* The power manager restores the clock tree after sleep from its own copy */
		slx_power_manager_update_clock_info();
	}

	return ret;
}

#if defined(CONFIG_CLOCK_MANAGEMENT_RUNTIME)
static int silabs_mux_validate_parent(const struct clk *clk_hw, clock_freq_t parent_freq,
				      uint8_t new_idx)
{
	ARG_UNUSED(parent_freq);

	return silabs_mux_configure_recalc(clk_hw, (const void *)(uintptr_t)new_idx);
}
#endif

#if defined(CONFIG_CLOCK_MANAGEMENT_SET_RATE)
static int silabs_mux_set_parent(const struct clk *clk_hw, uint8_t new_idx)
{
	return silabs_mux_configure(clk_hw, (const void *)(uintptr_t)new_idx);
}
#endif

static const struct clock_management_mux_api silabs_mux_api = {
	.shared.configure = silabs_mux_configure,
	.shared.on_off = silabs_gate_on_off,
	.get_parent = silabs_mux_get_parent,
#if defined(CONFIG_CLOCK_MANAGEMENT_RUNTIME)
	.mux_configure_recalc = silabs_mux_configure_recalc,
	.mux_validate_parent = silabs_mux_validate_parent,
#endif
#if defined(CONFIG_CLOCK_MANAGEMENT_SET_RATE)
	.set_parent = silabs_mux_set_parent,
#endif
};

/* Data of the multiplexer mux_id, with the gate identifier gate_id */
#define SILABS_MUX_CONFIG_DEFINE(mux_id, gate_id)                                                  \
	static const struct clk *const CONCAT(silabs_mux_parents_, DT_DEP_ORD(mux_id))[] = {       \
		DT_FOREACH_PROP_ELEM(mux_id, input_sources, SILABS_MUX_INPUT)};                    \
	static const struct silabs_mux_config CONCAT(silabs_mux_, DT_DEP_ORD(mux_id)) = {          \
		MUX_CLK_SUBSYS_DATA_INIT(CONCAT(silabs_mux_parents_, DT_DEP_ORD(mux_id)),          \
					 DT_PROP_LEN(mux_id, input_sources))                       \
		.shift = DT_REG_ADDR(mux_id),                                                      \
		.gate = gate_id,                                                                   \
		.reg = DT_REG_ADDR(DT_PARENT(mux_id)),                                             \
		.width = DT_REG_SIZE(mux_id),                                                      \
	};

/* A multiplexer with a gate of its own is defined with that gate, below */
#define SILABS_MUX_DEFINE(node_id)                                                                 \
	IF_DISABLED(SILABS_MUX_HAS_OWN_GATE(node_id),                                              \
		    (SILABS_MUX_CONFIG_DEFINE(node_id, SILABS_NO_GATE)                             \
		     MUX_CLOCK_DT_DEFINE(node_id, &CONCAT(silabs_mux_, DT_DEP_ORD(node_id)),       \
					 &silabs_mux_api);))

DT_FOREACH_STATUS_OKAY(silabs_series_clock_mux, SILABS_MUX_DEFINE)

/*
 * Prescalers. The register field holds the divider minus one.
 */

struct silabs_div_config {
	STANDARD_CLK_SUBSYS_DATA_DEFINE
	uint16_t reg;
	uint8_t shift;
	uint8_t width;
};

static clock_freq_t silabs_div_recalc_rate(const struct clk *clk_hw, clock_freq_t parent_rate)
{
	const struct silabs_div_config *config = clk_hw->hw_data;
	uint32_t field = (sys_read32(CMU_REG(config->reg)) >> config->shift) &
			 BIT_MASK(config->width);

	return parent_rate / (clock_freq_t)(field + 1U);
}

static clock_freq_t silabs_div_configure_recalc(const struct clk *clk_hw, const void *div,
						clock_freq_t parent_rate)
{
	const struct silabs_div_config *config = clk_hw->hw_data;
	uint32_t divider = (uint32_t)(uintptr_t)div;

	if ((divider == 0U) || ((divider - 1U) > BIT_MASK(config->width))) {
		return -EINVAL;
	}

	return parent_rate / (clock_freq_t)divider;
}

static int silabs_div_configure(const struct clk *clk_hw, const void *div)
{
	const struct silabs_div_config *config = clk_hw->hw_data;
	uint32_t mask = BIT_MASK(config->width) << config->shift;
	uint32_t divider = (uint32_t)(uintptr_t)div;

	if (silabs_div_configure_recalc(clk_hw, div, 0) < 0) {
		return -EINVAL;
	}

	sys_write32((sys_read32(CMU_REG(config->reg)) & ~mask) |
		    ((divider - 1U) << config->shift), CMU_REG(config->reg));

	return 0;
}

#if defined(CONFIG_CLOCK_MANAGEMENT_SET_RATE)
static clock_freq_t silabs_div_best_rate(const struct clk *clk_hw, clock_freq_t rate_req,
					 clock_freq_t parent_rate, bool commit)
{
	ARG_UNUSED(rate_req);
	ARG_UNUSED(commit);

	/* A rate request does not change a prescaler */
	return silabs_div_recalc_rate(clk_hw, parent_rate);
}
#endif

static const struct clock_management_standard_api silabs_div_api = {
	.shared.configure = silabs_div_configure,
	.recalc_rate = silabs_div_recalc_rate,
#if defined(CONFIG_CLOCK_MANAGEMENT_RUNTIME)
	.configure_recalc = silabs_div_configure_recalc,
#endif
#if defined(CONFIG_CLOCK_MANAGEMENT_SET_RATE)
	.best_rate = silabs_div_best_rate,
#endif
};

#define SILABS_DIV_DEFINE(node_id)                                                                 \
	static const struct silabs_div_config CONCAT(silabs_div_, DT_DEP_ORD(node_id)) = {         \
		STANDARD_CLK_SUBSYS_DATA_INIT(CLOCK_DT_GET(DT_PHANDLE(node_id, input)))            \
		.reg = DT_REG_ADDR(DT_PARENT(node_id)),                                            \
		.shift = DT_REG_ADDR(node_id),                                                     \
		.width = DT_REG_SIZE(node_id),                                                     \
	};                                                                                         \
	CLOCK_DT_DEFINE(node_id, &CONCAT(silabs_div_, DT_DEP_ORD(node_id)), &silabs_div_api);

DT_FOREACH_STATUS_OKAY(silabs_series_clock_div, SILABS_DIV_DEFINE)

/* A gate does not change the rate of the clock that passes it */

static clock_freq_t silabs_gate_recalc_rate(const struct clk *clk_hw, clock_freq_t parent_rate)
{
	ARG_UNUSED(clk_hw);

	return parent_rate;
}

#if defined(CONFIG_CLOCK_MANAGEMENT_RUNTIME)
static clock_freq_t silabs_gate_configure_recalc(const struct clk *clk_hw, const void *data,
						 clock_freq_t parent_rate)
{
	ARG_UNUSED(clk_hw);
	ARG_UNUSED(data);

	return parent_rate;
}
#endif

#if defined(CONFIG_CLOCK_MANAGEMENT_SET_RATE)
static clock_freq_t silabs_gate_best_rate(const struct clk *clk_hw, clock_freq_t rate_req,
					  clock_freq_t parent_rate, bool commit)
{
	ARG_UNUSED(clk_hw);
	ARG_UNUSED(rate_req);
	ARG_UNUSED(commit);

	return parent_rate;
}
#endif

static const struct clock_management_standard_api silabs_gate_api = {
	.shared.configure = silabs_gate_configure,
	.shared.on_off = silabs_gate_on_off,
	.recalc_rate = silabs_gate_recalc_rate,
#if defined(CONFIG_CLOCK_MANAGEMENT_RUNTIME)
	.configure_recalc = silabs_gate_configure_recalc,
#endif
#if defined(CONFIG_CLOCK_MANAGEMENT_SET_RATE)
	.best_rate = silabs_gate_best_rate,
#endif
};

/* A gate of a module with no functional clock has no input */
#define SILABS_PLAIN_GATE_DEFINE(node_id)                                                          \
	static const struct silabs_gate_config CONCAT(silabs_gate_, DT_DEP_ORD(node_id)) = {       \
		STANDARD_CLK_SUBSYS_DATA_INIT(COND_CODE_1(DT_NODE_HAS_PROP(node_id, input),        \
			(CLOCK_DT_GET(DT_PHANDLE(node_id, input))), (NULL)))                       \
		.gate = SILABS_GATE_ID(node_id),                                                   \
	};                                                                                         \
	CLOCK_DT_DEFINE(node_id, &CONCAT(silabs_gate_, DT_DEP_ORD(node_id)), &silabs_gate_api);

/*
 * One clock object for the gate node_id and the multiplexer mux_id that is
 * its input. The object belongs to the gate node, and the clock of the
 * multiplexer node is a second name for it.
 */
#define SILABS_GATED_MUX_DEFINE(node_id, mux_id)                                                   \
	SILABS_MUX_CONFIG_DEFINE(mux_id, SILABS_GATE_ID(node_id))                                  \
	MUX_CLOCK_DT_DEFINE(node_id, &CONCAT(silabs_mux_, DT_DEP_ORD(mux_id)), &silabs_mux_api);   \
	extern const struct clk CLOCK_DT_NAME_GET(mux_id)                                          \
		__attribute__((alias(STRINGIFY(CLOCK_DT_NAME_GET(node_id)))));

#define SILABS_GATE_HAS_OWN_MUX(node_id)                                                           \
	COND_CODE_1(DT_NODE_HAS_PROP(node_id, input),                                              \
		    (UTIL_AND(DT_NODE_HAS_COMPAT(DT_PHANDLE(node_id, input),                       \
						 silabs_series_clock_mux),                         \
			      SILABS_MUX_HAS_OWN_GATE(DT_PHANDLE(node_id, input)))),               \
		    (0))

#define SILABS_GATE_DEFINE(node_id)                                                                \
	COND_CODE_1(SILABS_GATE_HAS_OWN_MUX(node_id),                                              \
		    (SILABS_GATED_MUX_DEFINE(node_id, DT_PHANDLE(node_id, input))),                \
		    (SILABS_PLAIN_GATE_DEFINE(node_id)))

DT_FOREACH_STATUS_OKAY(silabs_series_clock_gate, SILABS_GATE_DEFINE)

/*
 * System clock controller. The SYSCLK source and the HCLK and PCLK
 * prescalers share one register, and a change of any of them is coupled to
 * flash wait states and voltage scaling in the HAL. The controller takes
 * the three values in one configuration and runs the HAL sequence. Each of
 * the three clocks is a child node, so that other clocks can name it as
 * their source.
 */

#define DT_DRV_COMPAT silabs_series_sysclk

struct silabs_sysclk_mux_config {
	MUX_CLK_SUBSYS_DATA_DEFINE
};

struct silabs_sysclk_div_config {
	STANDARD_CLK_SUBSYS_DATA_DEFINE
	CMU_Clock_TypeDef clock;
};

struct silabs_sysclk_config {
	const struct clk *sysclk;
	const struct clk *hclk;
	const struct clk *pclk;
};

/* Clock manager oscillator for each value of the SYSCLK select field */
static const uint8_t silabs_sysclk_oscillators[] = {
	[_CMU_SYSCLKCTRL_CLKSEL_FSRCO] = SL_OSCILLATOR_FSRCO,
	[_CMU_SYSCLKCTRL_CLKSEL_HFRCODPLL] = SL_OSCILLATOR_HFRCODPLL,
	[_CMU_SYSCLKCTRL_CLKSEL_HFXO] = SL_OSCILLATOR_HFXO,
	[_CMU_SYSCLKCTRL_CLKSEL_CLKIN0] = SL_OSCILLATOR_CLKIN0,
};

static int silabs_sysclk_get_parent(const struct clk *clk_hw)
{
	const struct silabs_sysclk_mux_config *config = clk_hw->hw_data;

	return clock_management_mux_validate_parent(
		config->parent_cnt, FIELD_GET(_CMU_SYSCLKCTRL_CLKSEL_MASK, CMU->SYSCLKCTRL));
}

static int silabs_sysclk_mux_configure_recalc(const struct clk *clk_hw, const void *mux)
{
	const struct silabs_sysclk_mux_config *config = clk_hw->hw_data;
	uint32_t idx = (uint32_t)(uintptr_t)mux;

	if ((idx >= config->parent_cnt) || (config->parents[idx] == NULL)) {
		return -ENODEV;
	}

	return (int)idx;
}

#if defined(CONFIG_CLOCK_MANAGEMENT_RUNTIME)
static int silabs_sysclk_validate_parent(const struct clk *clk_hw, clock_freq_t parent_freq,
					 uint8_t new_idx)
{
	ARG_UNUSED(parent_freq);

	return silabs_sysclk_mux_configure_recalc(clk_hw, (const void *)(uintptr_t)new_idx);
}
#endif

static const struct clock_management_mux_api silabs_sysclk_mux_api = {
	.get_parent = silabs_sysclk_get_parent,
#if defined(CONFIG_CLOCK_MANAGEMENT_RUNTIME)
	.mux_configure_recalc = silabs_sysclk_mux_configure_recalc,
	.mux_validate_parent = silabs_sysclk_validate_parent,
#endif
};

static clock_freq_t silabs_sysclk_div_recalc_rate(const struct clk *clk_hw,
						  clock_freq_t parent_rate)
{
	const struct silabs_sysclk_div_config *config = clk_hw->hw_data;

	return parent_rate / (clock_freq_t)CMU_ClockDivGet(config->clock);
}

#if defined(CONFIG_CLOCK_MANAGEMENT_RUNTIME)
static clock_freq_t silabs_sysclk_div_configure_recalc(const struct clk *clk_hw, const void *div,
						       clock_freq_t parent_rate)
{
	ARG_UNUSED(clk_hw);

	return parent_rate / (clock_freq_t)(uintptr_t)div;
}
#endif

#if defined(CONFIG_CLOCK_MANAGEMENT_SET_RATE)
static clock_freq_t silabs_sysclk_div_best_rate(const struct clk *clk_hw, clock_freq_t rate_req,
						clock_freq_t parent_rate, bool commit)
{
	ARG_UNUSED(rate_req);
	ARG_UNUSED(commit);

	/* A rate request does not change the system clock */
	return silabs_sysclk_div_recalc_rate(clk_hw, parent_rate);
}
#endif

static const struct clock_management_standard_api silabs_sysclk_div_api = {
	.recalc_rate = silabs_sysclk_div_recalc_rate,
#if defined(CONFIG_CLOCK_MANAGEMENT_RUNTIME)
	.configure_recalc = silabs_sysclk_div_configure_recalc,
#endif
#if defined(CONFIG_CLOCK_MANAGEMENT_SET_RATE)
	.best_rate = silabs_sysclk_div_best_rate,
#endif
};

static int silabs_sysclk_configure(const struct clk *clk_hw, const void *data)
{
	const struct silabs_sysclk_config *config = clk_hw->hw_data;
	uint32_t cfg = (uint32_t)(uintptr_t)data;
	uint32_t source = SILABS_SYSCLK_CFG_SOURCE(cfg);
	uint32_t hclk_div = SILABS_SYSCLK_CFG_HCLK_DIV(cfg);
	uint32_t pclk_div = SILABS_SYSCLK_CFG_PCLK_DIV(cfg);

	if (silabs_sysclk_mux_configure_recalc(config->sysclk, (const void *)(uintptr_t)source) < 0) {
		return -ENODEV;
	}

	/*
	 * Write only what differs from the hardware. The clock manager applies
	 * the default state at boot, so the request for it changes nothing.
	 */
	if (CMU_ClockDivGet(cmuClock_HCLK) < hclk_div) {
		/* Lower the bus frequency before a switch to a faster source */
		CMU_ClockDivSet(cmuClock_HCLK, hclk_div);
	}
	if (FIELD_GET(_CMU_SYSCLKCTRL_CLKSEL_MASK, CMU->SYSCLKCTRL) != source) {
		if (slx_clock_manager_set_sysclk_source(silabs_sysclk_oscillators[source]) !=
		    SL_STATUS_OK) {
			return -EIO;
		}
	}
	if (CMU_ClockDivGet(cmuClock_HCLK) != hclk_div) {
		CMU_ClockDivSet(cmuClock_HCLK, hclk_div);
	}
	if (CMU_ClockDivGet(cmuClock_PCLK) != pclk_div) {
		CMU_ClockDivSet(cmuClock_PCLK, pclk_div);
	}

	return 0;
}

static bool silabs_sysclk_query(const struct clk *clk_hw, const void *data,
				const struct clk *tgt_clk, void **tgt_data)
{
	const struct silabs_sysclk_config *config = clk_hw->hw_data;
	uint32_t cfg = (uint32_t)(uintptr_t)data;

	if (tgt_clk == config->sysclk) {
		*tgt_data = (void *)(uintptr_t)SILABS_SYSCLK_CFG_SOURCE(cfg);
	} else if (tgt_clk == config->hclk) {
		*tgt_data = (void *)(uintptr_t)SILABS_SYSCLK_CFG_HCLK_DIV(cfg);
	} else if (tgt_clk == config->pclk) {
		*tgt_data = (void *)(uintptr_t)SILABS_SYSCLK_CFG_PCLK_DIV(cfg);
	} else {
		return false;
	}

	return true;
}

static const struct clock_management_controller_api silabs_sysclk_api = {
	.shared.configure = silabs_sysclk_configure,
	.query = silabs_sysclk_query,
};

#define SILABS_SYSCLK_DEFINE(inst)                                                                 \
	static const struct clk *const silabs_sysclk_parents_##inst[] = {                          \
		DT_INST_FOREACH_PROP_ELEM(inst, input_sources, SILABS_MUX_INPUT)};                 \
	static const struct silabs_sysclk_mux_config silabs_sysclk_mux_##inst = {                  \
		MUX_CLK_SUBSYS_DATA_INIT(silabs_sysclk_parents_##inst,                             \
					 DT_INST_PROP_LEN(inst, input_sources))                    \
	};                                                                                         \
	MUX_CLOCK_DT_DEFINE(DT_INST_CHILD(inst, sysclk), &silabs_sysclk_mux_##inst,                \
			    &silabs_sysclk_mux_api);                                               \
	static const struct silabs_sysclk_div_config silabs_sysclk_hclk_##inst = {                 \
		STANDARD_CLK_SUBSYS_DATA_INIT(CLOCK_DT_GET(DT_INST_CHILD(inst, sysclk)))           \
		.clock = cmuClock_HCLK,                                                            \
	};                                                                                         \
	CLOCK_DT_DEFINE(DT_INST_CHILD(inst, hclk), &silabs_sysclk_hclk_##inst,                     \
			&silabs_sysclk_div_api);                                                   \
	static const struct silabs_sysclk_div_config silabs_sysclk_pclk_##inst = {                 \
		STANDARD_CLK_SUBSYS_DATA_INIT(CLOCK_DT_GET(DT_INST_CHILD(inst, hclk)))             \
		.clock = cmuClock_PCLK,                                                            \
	};                                                                                         \
	CLOCK_DT_DEFINE(DT_INST_CHILD(inst, pclk), &silabs_sysclk_pclk_##inst,                     \
			&silabs_sysclk_div_api);                                                   \
	static const struct silabs_sysclk_config silabs_sysclk_##inst = {                          \
		.sysclk = CLOCK_DT_GET(DT_INST_CHILD(inst, sysclk)),                               \
		.hclk = CLOCK_DT_GET(DT_INST_CHILD(inst, hclk)),                                   \
		.pclk = CLOCK_DT_GET(DT_INST_CHILD(inst, pclk)),                                   \
	};                                                                                         \
	CLOCK_CONTROLLER_DT_INST_DEFINE(inst, &silabs_sysclk_##inst, &silabs_sysclk_api);

DT_INST_FOREACH_STATUS_OKAY(SILABS_SYSCLK_DEFINE)
