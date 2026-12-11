# Copyright (c) 2026 Silicon Laboratories Inc.
# SPDX-License-Identifier: Apache-2.0

zephyr_library_sources_ifdef(CONFIG_CLOCK_MANAGEMENT_SILABS_SERIES silabs_series.c)
add_clock_management_header_ifdef(CONFIG_CLOCK_MANAGEMENT_SILABS_SERIES silabs_series.h)
