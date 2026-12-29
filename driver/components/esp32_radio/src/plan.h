/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define PLAN_MIN_HZ 1845000000ull
#define PLAN_MAX_HZ 2780000000ull
#define PLAN_MAX_CRYSTAL_PPB 100000

struct plan {
	uint32_t word; /* final PLL word, the PLL runs at 30 MHz x (32 + word / 65536) */
	uint32_t vendor_word; /* the word that set_rf_freq_offset selects for mhz and khz */
	uint16_t mhz;
	int16_t khz;
	bool divided;
	int32_t error_hz;
};

/* The direct plan ends on the nearest PLL step, the other one on the nearest step that a request in whole kHz selects.
 * Returns false when the request is out of range. */
bool plan_make(uint64_t hz, int32_t crystal_ppb, bool direct, struct plan *p);
