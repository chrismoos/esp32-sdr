/* SPDX-License-Identifier: Apache-2.0 */
#include <math.h>

#include "check.h"
#include "plan.h"

#define HZ_STEP 99991
#define PPB_STEP 12500
#define PPB_LIMIT 50000
#define PLL_STEP_HZ (30e6 / 65536)
#define VENDOR_WORST_HZ 730.0

/* set_rf_freq_offset truncates to whole kHz and divides byte by byte. */
static uint32_t vendor_model(uint32_t mhz, int32_t khz)
{
	const int32_t unit = 40 * 3000;
	int32_t rest = (int32_t)(mhz * 1000 + (uint32_t)khz) * 4 - 32 * unit;
	uint32_t word = 0;
	for (int i = 0; i < 3; i++) {
		word = word << 8 | (uint8_t)(rest / unit);
		rest = rest % unit * 256;
	}
	return word;
}

static double rf_hz(const struct plan *p, double ppb)
{
	return 30e6 * (32 + p->word / 65536.0) * (1 + ppb * 1e-9) * (p->divided ? 5.0 / 6 : 1);
}

static void check_one(uint64_t hz, int32_t ppb, double *worst_vendor)
{
	struct plan exact, coarse;
	CHECK(plan_make(hz, ppb, true, &exact));
	CHECK(plan_make(hz, ppb, false, &coarse));
	double scale = (exact.divided ? 5.0 / 6 : 1) * (1 + ppb * 1e-9);

	CHECK(exact.divided == (hz < 2210000000ull));
	CHECK(fabs(rf_hz(&exact, ppb) - (double)hz) <= PLL_STEP_HZ * scale / 2 + 1e-3);
	CHECK(fabs(rf_hz(&exact, ppb) - (double)hz - exact.error_hz) <= 0.501);
	CHECK(fabs(rf_hz(&coarse, ppb) - (double)hz - coarse.error_hz) <= 0.501);
	double error = fabs(rf_hz(&coarse, ppb) - (double)hz) / scale;
	if (error > *worst_vendor)
		*worst_vendor = error;

	CHECK(coarse.word == coarse.vendor_word && exact.vendor_word == coarse.vendor_word);
	CHECK(vendor_model(coarse.mhz, coarse.khz) == coarse.vendor_word);
	CHECK(coarse.khz >= 0 && coarse.khz < 1000);
	for (int d = -2; d <= 2; d++) {
		struct plan other = coarse;
		other.word = vendor_model(coarse.mhz, coarse.khz + d);
		CHECK(fabs(rf_hz(&coarse, ppb) - (double)hz) <= fabs(rf_hz(&other, ppb) - (double)hz) + 1e-3);
	}
	double pll = 30e6 * (32 + exact.word / 65536.0);
	CHECK(pll > 2209.7e6 && pll < 2780.3e6);
}

int main(void)
{
	double worst = 0;
	unsigned long count = 0;
	for (int32_t ppb = -PPB_LIMIT; ppb <= PPB_LIMIT; ppb += PPB_STEP) {
		for (uint64_t hz = PLAN_MIN_HZ; hz <= PLAN_MAX_HZ; hz += HZ_STEP, count++)
			check_one(hz, ppb, &worst);
		for (uint64_t mhz = 1845; mhz <= 2780; mhz++, count++)
			check_one(mhz * 1000000, ppb, &worst);
		check_one(2209999999ull, ppb, &worst);
	}
	CHECK(worst < VENDOR_WORST_HZ);

	struct plan p;
	CHECK(!plan_make(PLAN_MIN_HZ - 1, 0, true, &p));
	CHECK(!plan_make(PLAN_MAX_HZ + 1, 0, true, &p));
	CHECK(!plan_make(1960000000, PLAN_MAX_CRYSTAL_PPB + 1, true, &p));
	CHECK(plan_make(1960000000, 0, true, &p));
	CHECK(p.word == 0x2e6666 && p.mhz == 2352 && p.khz == 0 && p.divided);
	/* A fast crystal needs a lower word. */
	CHECK(plan_make(1960000000, 20000, true, &p) && p.word < 0x2e6666);
	printf("plan: %lu tunings, worst whole-kHz error %.0f Hz at the PLL\n", count, worst);
	return 0;
}
