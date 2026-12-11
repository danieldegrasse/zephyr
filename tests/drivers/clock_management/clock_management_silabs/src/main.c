/*
 * Copyright (c) 2026 Silicon Laboratories Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/devicetree.h>
#include <zephyr/drivers/clock_management/clock_driver.h>
#include <zephyr/drivers/clock_management/clock_helpers.h>
#include <zephyr/ztest.h>

#include <sl_clock_manager.h>

/*
 * A peripheral node names its gate and its clock branch for the clock
 * manager in the clocks property, and its clock output for clock management
 * in the clock-outputs property. Both must give the same rate.
 */
struct clock_pair {
	const char *name;
	/* Clock that supplies the clock output */
	const struct clk *clk;
	/* Clock branch of the clock manager, or SL_CLOCK_BRANCH_INVALID */
	uint8_t branch;
};

#define CLOCK_PAIR(node_id, prop, idx)                                                             \
	{                                                                                          \
		.name = DT_NODE_FULL_NAME(node_id),                                                \
		.clk = CLOCK_DT_GET(DT_PARENT(DT_PHANDLE_BY_IDX(node_id, prop, idx))),             \
		.branch = DT_CLOCKS_CELL_BY_IDX(node_id, idx, branch),                             \
	},

#define CLOCK_PAIRS(node_id)                                                                       \
	IF_ENABLED(UTIL_AND(DT_NODE_HAS_PROP(node_id, clock_outputs),                              \
			    DT_NODE_HAS_PROP(node_id, clocks)),                                    \
		   (DT_FOREACH_PROP_ELEM(node_id, clock_outputs, CLOCK_PAIR)))

ZTEST(clock_management_silabs, test_output_rates)
{
	static const struct clock_pair pairs[] = {DT_FOREACH_NODE(CLOCK_PAIRS)};

	zassert_true(ARRAY_SIZE(pairs) > 0, "No peripheral with a clock output");

	for (size_t i = 0; i < ARRAY_SIZE(pairs); i++) {
		clock_freq_t rate = clock_management_clk_rate(pairs[i].clk);
		uint32_t expected = 0;

		if (pairs[i].branch != SL_CLOCK_BRANCH_INVALID) {
			zassert_equal(sl_clock_manager_get_clock_branch_frequency(pairs[i].branch,
										 &expected),
				      SL_STATUS_OK, "%s: no rate from the clock manager",
				      pairs[i].name);
			zassert_true(expected > 0, "%s: clock branch is off", pairs[i].name);
		}
		TC_PRINT("%-24s %10d Hz\n", pairs[i].name, rate);
		zassert_equal(rate, (clock_freq_t)expected, "%s: rate is %d Hz, expected %u Hz",
			      pairs[i].name, rate, expected);
	}
}

ZTEST(clock_management_silabs, test_core_rates)
{
	uint32_t expected;

	zassert_equal(sl_clock_manager_get_clock_branch_frequency(SL_CLOCK_BRANCH_SYSCLK,
								 &expected),
		      SL_STATUS_OK);
	zassert_equal(clock_management_clk_rate(CLOCK_DT_GET(DT_NODELABEL(sysclk))),
		      (clock_freq_t)expected, "SYSCLK rate differs from the clock manager");
	zassert_equal(sl_clock_manager_get_clock_branch_frequency(SL_CLOCK_BRANCH_HCLK, &expected),
		      SL_STATUS_OK);
	zassert_equal(clock_management_clk_rate(CLOCK_DT_GET(DT_NODELABEL(hclk))),
		      (clock_freq_t)expected, "HCLK rate differs from the clock manager");
	zassert_equal(sl_clock_manager_get_clock_branch_frequency(SL_CLOCK_BRANCH_PCLK, &expected),
		      SL_STATUS_OK);
	zassert_equal(clock_management_clk_rate(CLOCK_DT_GET(DT_NODELABEL(pclk))),
		      (clock_freq_t)expected, "PCLK rate differs from the clock manager");
}

ZTEST_SUITE(clock_management_silabs, NULL, NULL, NULL, NULL, NULL);
