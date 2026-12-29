/* SPDX-License-Identifier: Apache-2.0 */
/* Filter tables, computed at start-up because they are cheaper to calculate than to store. */
#include <math.h>
#include <stdbool.h>

#include "iqb_dsp.h"

#define PI_F 3.14159265358979f
#define Q15  32768.0f

static float bessel_i0(float x)
{
	const float y = x * x / 4.0f;
	float term = 1.0f, sum = 1.0f;

	for (int k = 1; term > 1e-8f * sum; k++) {
		term *= y / (float)(k * k);
		sum += term;
	}
	return sum;
}

static float windowed_sinc(float at, float half_width, float cutoff, float beta)
{
	const float x = at / half_width, angle = 2.0f * PI_F * cutoff * at;
	const float sinc = fabsf(angle) < 1e-6f ? 1.0f : sinf(angle) / angle;

	return fabsf(x) >= 1.0f ? 0.0f : sinc * bessel_i0(beta * sqrtf(1.0f - x * x));
}

void iqb_fir_design(int16_t *table, uint32_t phases, uint32_t taps, float cutoff, float beta)
{
	const float half = (float)taps / 2.0f;

	for (uint32_t p = 0; p <= phases; p++) {
		const float center = (float)IQB_FIR_BEFORE(taps) + (float)p / (float)phases;
		int16_t *row = table + p * taps;
		float sum = 0.0f;

		for (uint32_t k = 0; k < taps; k++) sum += windowed_sinc((float)k - center, half, cutoff, beta);
		for (uint32_t k = 0; k < taps; k++) {
			row[k] = (int16_t)lrintf(windowed_sinc((float)k - center, half, cutoff, beta) / sum * (Q15 - 1.0f));
		}
	}
}

void iqb_tx1_design(int16_t *table)
{
	iqb_fir_design(table, IQB_TX1_PHASES, IQB_TX1_TAPS, 0.5f, 7.0f);
}

void iqb_tx2_design(struct iqb_tx2_table *table)
{
	const float cutoff = 0.45f, beta = 5.6f, half = 3.72f;

	for (uint32_t p = 0; p < IQB_TX2_PHASES; p++) {
		for (uint32_t lane = 0; lane < IQB_TX2_LANES; lane++) {
			const float at = (float)(p * (IQB_TX2_RATIO / IQB_TX2_PHASES) + 2U * lane + 1U) / (float)IQB_TX2_RATIO;
			float sum = 0.0f;

			for (uint32_t k = 0; k < IQB_TX2_SPAN; k++) {
				sum += windowed_sinc(at + (float)IQB_TX2_BEFORE - (float)k, half, cutoff, beta);
			}
			for (uint32_t k = 0; k < IQB_TX2_SPAN; k++) {
				const float h = windowed_sinc(at + (float)IQB_TX2_BEFORE - (float)k, half, cutoff, beta) / sum;

				table->taps[p][k][lane] = (int16_t)lrintf(h * (float)(1 << (IQB_TX2_SHIFT - 1)));
			}
		}
	}
}

void iqb_mix_design(int16_t *table, int32_t steps)
{
	const int32_t cycles = steps * (IQB_RX_MIX_HZ / (2 * (int32_t)IQB_RX_MID_HZ / (int32_t)IQB_RX_MIX_BLOCK));

	for (uint32_t n = 0; n < IQB_RX_MIX_BLOCK; n++) {
		const uint32_t at = ((uint32_t)cycles * n) % IQB_RX_MIX_BLOCK, lane = n / 8U * 16U + n % 8U;
		const float angle = 2.0f * PI_F * (float)at / (float)IQB_RX_MIX_BLOCK;

		table[lane] = (int16_t)lrintf(cosf(angle) * (Q15 - 1.0f));
		table[lane + 8U] = (int16_t)lrintf(sinf(angle) * (Q15 - 1.0f));
	}
}

void iqb_tx_mix_design(int16_t *table, int32_t steps)
{
	int16_t wave[2][IQB_TX_MIX_PERIOD];

	for (uint32_t n = 0; n < IQB_TX_MIX_PERIOD; n++) {
		const float angle = 2.0f * PI_F * (float)(-steps * (int32_t)n) / (float)IQB_TX_MIX_PERIOD;

		wave[0][n] = (int16_t)lrintf(cosf(angle) * (Q15 - 1.0f));
		wave[1][n] = (int16_t)lrintf(sinf(angle) * (Q15 - 1.0f));
	}
	for (uint32_t b = 0; b < 8U; b++) {
		for (uint32_t k = 0; k < IQB_TX_MIX_ROW; k++) {
			table[b * IQB_TX_MIX_ROW + k] = wave[k / 8U % 2U][(b + k / 16U * 8U + k % 8U) % IQB_TX_MIX_PERIOD];
		}
	}
}

struct iqb_rx2_size iqb_rx2_size(uint32_t wire_hz)
{
	switch (wire_hz) {
	case 500000U: return (struct iqb_rx2_size){88, 64};
	case 400000U: return (struct iqb_rx2_size){112, 48};
	case 320000U: return (struct iqb_rx2_size){136, 32};
	case 250000U: return (struct iqb_rx2_size){176, 32};
	case 125000U: return (struct iqb_rx2_size){344, 16};
	default: return (struct iqb_rx2_size){0, 0};
	}
}

/* The 6-tap halver falls by 0.5 dB at 200 kHz. This inverts it. */
static void sharpen(int16_t *row, uint32_t taps)
{
	const float side = -0.15625f;
	float before = 0.0f;

	for (uint32_t k = 0; k < taps; k++) {
		const float here = row[k], after = k + 1U < taps ? row[k + 1U] : 0.0f;

		row[k] = (int16_t)lrintf(here * (1.0f - 2.0f * side) + side * (before + after));
		before = here;
	}
}

void iqb_rx2_design(int16_t *table, uint32_t wire_hz)
{
	const struct iqb_rx2_size s = iqb_rx2_size(wire_hz);

	if (s.taps == 0) return;
	iqb_fir_design(table, s.phases, s.taps, 0.5f * (float)wire_hz / (float)IQB_RX_MID_HZ, 6.5f);
	for (uint32_t p = 0; p <= s.phases; p++) sharpen(table + p * s.taps, s.taps);
}
