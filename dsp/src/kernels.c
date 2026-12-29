/* SPDX-License-Identifier: Apache-2.0 */
/* Reference versions of the vector kernels. */
#include <string.h>

#include "iqb_dsp.h"

#define TX2_ROUND 16
#define FIR_SHIFT 15

_Static_assert(offsetof(struct iqb_tx2_rails, q) == 672U, "the vector kernel uses this offset");

static int16_t sat16(int64_t v)
{
	return v > INT16_MAX ? INT16_MAX : v < INT16_MIN ? INT16_MIN : (int16_t)v;
}

static int16_t dot(const int16_t *x, const int16_t *h, uint32_t taps)
{
	int64_t acc = 0;

	for (uint32_t k = 0; k < taps; k++) acc += (int32_t)x[k] * h[k];
	return sat16(acc >> FIR_SHIFT);
}

void iqb_fir_c(struct iqb_fir_job *job)
{
	const uint32_t taps = 8U * job->groups;
	uint64_t pos = ((uint64_t)job->pos.whole << 32) | job->pos.frac;
	const uint64_t step = ((uint64_t)job->step.whole << 32) | job->step.frac;

	for (uint32_t n = 0; n < job->nout; n++) {
		const uint32_t at = (uint32_t)(pos >> 32);
		const uint32_t phase = (uint32_t)((((uint64_t)(uint32_t)pos * (2U * job->phases)) >> 32) + 1U) >> 1;

		job->out_i[n] = dot(job->i + at, job->table + phase * taps, taps);
		job->out_q[n] = dot(job->q + at, job->table + phase * taps, taps);
		pos += step;
	}
	job->pos.whole = (uint32_t)(pos >> 32);
	job->pos.frac = (uint32_t)pos;
}

static struct iqb_tx2_step tx2_step(int32_t dac)
{
	/* Counted from one sample early, so that the block before the slot is not negative. */
	const uint32_t at = (uint32_t)(dac + (int32_t)IQB_TX2_RATIO);
	const uint32_t phase = at % IQB_TX2_RATIO / (IQB_TX2_RATIO / IQB_TX2_PHASES);

	return (struct iqb_tx2_step){
		.taps = (uint16_t)(phase * sizeof(((struct iqb_tx2_table *)0)->taps[0])),
		.input = (uint16_t)((IQB_TX2_HIST - 1U + at / IQB_TX2_RATIO - IQB_TX2_BEFORE) * sizeof(int16_t)),
	};
}

void iqb_tx2_plan(struct iqb_tx2_plan *plan, uint32_t half)
{
	const int32_t offset = half ? (int32_t)IQB_TX2_RATIO / 2 : 0;

	plan->before = tx2_step(offset - (int32_t)IQB_TX2_BLOCK);
	for (uint32_t b = 0; b < IQB_TX2_BLOCKS; b++) plan->block[b] = tx2_step(offset + (int32_t)(b * IQB_TX2_BLOCK));
}

/* Half-scale samples 2 DAC periods apart, six bits below the DAC's LSB. */
static void half_rate(int16_t out[IQB_TX2_LANES], const int16_t *rail, const struct iqb_tx2_table *table,
		      const struct iqb_tx2_step *step)
{
	const int16_t *x = rail + step->input / sizeof(int16_t);
	const int16_t *h = table->taps[0][0] + step->taps / sizeof(int16_t);

	for (uint32_t lane = 0; lane < IQB_TX2_LANES; lane++) {
		int64_t acc = 0;

		for (uint32_t k = 0; k < IQB_TX2_SPAN; k++) acc += (int32_t)x[k] * h[k * IQB_TX2_LANES + lane];
		out[lane] = sat16((int64_t)sat16(acc >> IQB_TX2_SHIFT) + TX2_ROUND);
	}
}

static uint32_t dac_word(int16_t i, int16_t q)
{
	return (((uint32_t)(i >> 6)) & 0x3ffU) | ((((uint32_t)(q >> 6)) & 0x3ffU) << 10);
}

void iqb_tx2_c(uint32_t *dst, const struct iqb_tx2_rails *rails, const struct iqb_tx2_step *steps, size_t blocks,
	       struct iqb_tx2_tail *tail, const struct iqb_tx2_table *table)
{
	for (size_t b = 0; b < blocks; b++) {
		int16_t hi[IQB_TX2_LANES], hq[IQB_TX2_LANES];

		half_rate(hi, rails->i, table, &steps[b]);
		half_rate(hq, rails->q, table, &steps[b]);
		for (uint32_t n = 0; n < IQB_TX2_LANES; n++) {
			const int16_t pi = n ? hi[n - 1] : tail->i[7], pq = n ? hq[n - 1] : tail->q[7];

			*dst++ = dac_word(sat16(pi + hi[n]), sat16(pq + hq[n]));
			*dst++ = dac_word(sat16(2 * hi[n]), sat16(2 * hq[n]));
		}
		memcpy(tail->i, hi, sizeof(hi));
		memcpy(tail->q, hq, sizeof(hq));
	}
}

void iqb_tx2_tail(struct iqb_tx2_tail *tail, const struct iqb_tx2_rails *rails, const struct iqb_tx2_table *table,
		  const struct iqb_tx2_step *step)
{
	half_rate(tail->i, rails->i, table, step);
	half_rate(tail->q, rails->q, table, step);
}

void iqb_unpack_c(const uint32_t *src, int16_t *i, int16_t *q, size_t n)
{
	for (size_t k = 0; k < n; k++) {
		i[k] = (int16_t)((int32_t)(src[k] << 12) >> 22);
		q[k] = (int16_t)((int32_t)(src[k] << 22) >> 22);
	}
}

void iqb_halve4_c(const int16_t *in, int16_t *out, size_t groups)
{
	for (size_t k = 0; k < 8U * groups; k++, in += 2) out[k] = sat16(in[0] + 3 * (in[1] + in[2]) + in[3]);
}

void iqb_halve6_c(const int16_t *in, int16_t *out, size_t groups)
{
	for (size_t k = 0; k < 8U * groups; k++, in += 2) {
		out[k] = sat16((in[0] + 5 * in[1] + 10 * in[2] + 10 * in[3] + 5 * in[4] + in[5]) >> 5);
	}
}

/* The vector sum of two products stops at -32767. */
static int16_t mix_sum(int32_t v)
{
	return v < -INT16_MAX ? -INT16_MAX : sat16(v);
}

void iqb_mix_c(int16_t *i, int16_t *q, const int16_t *table, size_t groups)
{
	for (size_t k = 0; k < 8U * groups; k++) {
		const int32_t c = table[k / 8U * 16U + k % 8U], s = table[k / 8U * 16U + 8U + k % 8U];
		const int32_t x = i[k], y = q[k];

		i[k] = mix_sum((x * c >> FIR_SHIFT) + (y * s >> FIR_SHIFT));
		q[k] = mix_sum((y * c >> FIR_SHIFT) - (x * s >> FIR_SHIFT));
	}
}
