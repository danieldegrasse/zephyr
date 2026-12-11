/*
 * Copyright (c) 2026 Silicon Laboratories Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_CLOCK_MANAGEMENT_SILABS_SILABS_SERIES_H_
#define ZEPHYR_DRIVERS_CLOCK_MANAGEMENT_SILABS_SILABS_SERIES_H_

#include <zephyr/devicetree.h>

/** @cond INTERNAL_HIDDEN */

/* The configuration of a multiplexer is the index of its source */
#define Z_CLOCK_MANAGEMENT_DATA_DEFINE_silabs_series_clock_mux(node_id, prop, idx)
#define Z_CLOCK_MANAGEMENT_DATA_GET_silabs_series_clock_mux(node_id, prop, idx)                    \
	DT_PHA_BY_IDX(node_id, prop, idx, mux)

/*
 * The configuration of a gate is 1 for on and 0 for off. The flag tells a
 * gate configuration from a source index, for a multiplexer that is one clock
 * object with its gate.
 */
#define SILABS_GATE_CFG_FLAG 0x100U

#define Z_CLOCK_MANAGEMENT_DATA_DEFINE_silabs_series_clock_gate(node_id, prop, idx)
#define Z_CLOCK_MANAGEMENT_DATA_GET_silabs_series_clock_gate(node_id, prop, idx)                   \
	(SILABS_GATE_CFG_FLAG | DT_PHA_BY_IDX(node_id, prop, idx, enable))

/* The configuration of a prescaler is its divider */
#define Z_CLOCK_MANAGEMENT_DATA_DEFINE_silabs_series_clock_div(node_id, prop, idx)
#define Z_CLOCK_MANAGEMENT_DATA_GET_silabs_series_clock_div(node_id, prop, idx)                    \
	DT_PHA_BY_IDX(node_id, prop, idx, div)

/* The configuration of the system clock controller holds its three values */
#define SILABS_SYSCLK_CFG(source, hclk_div, pclk_div)                                              \
	((source) | ((hclk_div) << 8) | ((pclk_div) << 16))
#define SILABS_SYSCLK_CFG_SOURCE(cfg)   ((cfg) & 0xFFU)
#define SILABS_SYSCLK_CFG_HCLK_DIV(cfg) (((cfg) >> 8) & 0xFFU)
#define SILABS_SYSCLK_CFG_PCLK_DIV(cfg) (((cfg) >> 16) & 0xFFU)

#define Z_CLOCK_MANAGEMENT_DATA_DEFINE_silabs_series_sysclk(node_id, prop, idx)
#define Z_CLOCK_MANAGEMENT_DATA_GET_silabs_series_sysclk(node_id, prop, idx)                       \
	SILABS_SYSCLK_CFG(DT_PHA_BY_IDX(node_id, prop, idx, source),                               \
			  DT_PHA_BY_IDX(node_id, prop, idx, hclk_div),                             \
			  DT_PHA_BY_IDX(node_id, prop, idx, pclk_div))

/** @endcond */

#endif /* ZEPHYR_DRIVERS_CLOCK_MANAGEMENT_SILABS_SILABS_SERIES_H_ */
