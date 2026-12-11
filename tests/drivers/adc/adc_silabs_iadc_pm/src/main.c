/*
 * Copyright (c) 2026 Silicon Laboratories Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/drivers/adc.h>
#include <zephyr/kernel.h>
#include <zephyr/pm/device.h>
#include <zephyr/pm/device_runtime.h>
#include <zephyr/ztest.h>

#include <em_device.h>

/*
 * The IADC driver holds its device active for the time of a read only. It
 * resumes the device in the thread that starts the read and suspends it in
 * the interrupt handler that completes the read, so the clock of the IADC
 * is turned on with a spinlock held and turned off in an interrupt handler.
 */

static const struct adc_dt_spec channel = ADC_DT_SPEC_GET(DT_PATH(zephyr_user));

static bool iadc_clock_is_on(void)
{
	return (CMU->CLKEN0 & CMU_CLKEN0_IADC0) != 0U;
}

static void *iadc_pm_setup(void)
{
	zassert_true(adc_is_ready_dt(&channel), "ADC device is not ready");
	zassert_true(pm_device_runtime_is_enabled(channel.dev),
		     "Runtime PM is not enabled for the ADC device");
	zassert_ok(adc_channel_setup_dt(&channel), "Failed to set up the channel");

	return NULL;
}

ZTEST(adc_silabs_iadc_pm, test_clock_follows_read)
{
	uint16_t sample;
	struct adc_sequence sequence = {
		.buffer = &sample,
		.buffer_size = sizeof(sample),
	};

	zassert_ok(adc_sequence_init_dt(&channel, &sequence));

	for (int i = 0; i < 3; i++) {
		sample = 0;
		zassert_false(iadc_clock_is_on(), "IADC clock is on before read %d", i);
		zassert_ok(adc_read_dt(&channel, &sequence), "Read %d failed", i);
		zassert_false(iadc_clock_is_on(), "IADC clock is on after read %d", i);
		/* The input is the I/O supply, the result cannot be zero */
		zassert_true(sample > 0, "Read %d gave no sample", i);
	}
}

ZTEST(adc_silabs_iadc_pm, test_clock_follows_repeated_sampling)
{
	uint16_t samples[4] = {0};
	const struct adc_sequence_options options = {
		.interval_us = 2000,
		.extra_samplings = ARRAY_SIZE(samples) - 1,
	};
	struct adc_sequence sequence = {
		.options = &options,
		.buffer = samples,
		.buffer_size = sizeof(samples),
	};

	zassert_ok(adc_sequence_init_dt(&channel, &sequence));

	zassert_false(iadc_clock_is_on(), "IADC clock is on before the read");
	zassert_ok(adc_read_dt(&channel, &sequence), "Read failed");
	zassert_false(iadc_clock_is_on(), "IADC clock is on after the read");
	for (size_t i = 0; i < ARRAY_SIZE(samples); i++) {
		zassert_true(samples[i] > 0, "Sampling %u gave no sample", i);
	}
}

ZTEST(adc_silabs_iadc_pm, test_clock_follows_async_read)
{
	static struct k_poll_signal done = K_POLL_SIGNAL_INITIALIZER(done);
	struct k_poll_event event =
		K_POLL_EVENT_INITIALIZER(K_POLL_TYPE_SIGNAL, K_POLL_MODE_NOTIFY_ONLY, &done);
	uint16_t sample = 0;
	struct adc_sequence sequence = {
		.buffer = &sample,
		.buffer_size = sizeof(sample),
	};

	zassert_ok(adc_sequence_init_dt(&channel, &sequence));

	zassert_false(iadc_clock_is_on(), "IADC clock is on before the read");
	zassert_ok(adc_read_async(channel.dev, &sequence, &done), "Read failed");
	zassert_ok(k_poll(&event, 1, K_MSEC(100)), "Read did not complete");
	zassert_false(iadc_clock_is_on(), "IADC clock is on after the read");
	zassert_true(sample > 0, "Read gave no sample");
}

ZTEST_SUITE(adc_silabs_iadc_pm, NULL, iadc_pm_setup, NULL, NULL, NULL);
