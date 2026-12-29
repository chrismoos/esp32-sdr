/* SPDX-License-Identifier: Apache-2.0 */
#include "plan.h"

/* The PLL does not lock reliably below about 2180 MHz, so lower carriers use 6/5 of the frequency and a divider. */
#define DIVIDED_BELOW_HZ 2210000000ull
#define DIVIDER_PLL 6
#define DIVIDER_RF 5

#define WORD_ONE 65536ull
#define WORD_OFFSET (32 * WORD_ONE)
#define PLL_REFERENCE_KHZ 30000ull
#define BILLION 1000000000ll

/* 65536 steps per 30 MHz and the ppb scale of 1e9 reduce to this fraction. */
#define STEPS_NUM 6553600ull
#define STEPS_DEN 3ull

/* The vendor code truncates to the step at or below the request. */
static uint64_t vendor_steps(uint64_t pll_khz)
{
	return pll_khz * WORD_ONE / PLL_REFERENCE_KHZ;
}

static uint64_t distance(uint64_t a, uint64_t b)
{
	return a > b ? a - b : b - a;
}

bool plan_make(uint64_t hz, int32_t crystal_ppb, bool direct, struct plan *p)
{
	if (hz < PLAN_MIN_HZ || hz > PLAN_MAX_HZ || crystal_ppb < -PLAN_MAX_CRYSTAL_PPB ||
	    crystal_ppb > PLAN_MAX_CRYSTAL_PPB)
		return false;

	p->divided = hz < DIVIDED_BELOW_HZ;
	uint64_t mul = p->divided ? DIVIDER_PLL : 1;
	uint64_t div = p->divided ? DIVIDER_RF : 1;

	/* The wanted number of steps is wanted / den, and the products stay below 2^63. */
	uint64_t num = mul * STEPS_NUM;
	uint64_t den = div * STEPS_DEN * (uint64_t)(BILLION + crystal_ppb);
	uint64_t wanted = hz * num;
	uint64_t nearest = (wanted + den / 2) / den;

	uint64_t pll_khz = nearest * PLL_REFERENCE_KHZ / WORD_ONE;
	if (distance(vendor_steps(pll_khz + 1) * den, wanted) < distance(vendor_steps(pll_khz) * den, wanted))
		pll_khz++;
	uint64_t steps = direct ? nearest : vendor_steps(pll_khz);
	uint64_t actual_hz = (steps * den + num / 2) / num;

	p->word = (uint32_t)(steps - WORD_OFFSET);
	p->vendor_word = (uint32_t)(vendor_steps(pll_khz) - WORD_OFFSET);
	p->mhz = (uint16_t)(pll_khz / 1000);
	p->khz = (int16_t)(pll_khz % 1000);
	p->error_hz = (int32_t)((int64_t)actual_hz - (int64_t)hz);
	return true;
}
