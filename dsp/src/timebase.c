/* SPDX-License-Identifier: Apache-2.0 */
#include "iqb_timebase.h"

#include <string.h>

#define PPB 1000000000LL

struct iqb_ratio iqb_ratio(uint64_t a, uint64_t b, uint64_t c)
{
	const uint64_t al = (uint32_t)a, ah = a >> 32, bl = (uint32_t)b, bh = b >> 32;
	const uint64_t mid = ah * bl + (al * bl >> 32), mid2 = al * bh + (uint32_t)mid;
	const uint64_t high = ah * bh + (mid >> 32) + (mid2 >> 32), low = a * b;
	uint64_t rest = high % c;
	struct iqb_ratio r = {0};

	for (uint32_t n = 0; n < 128; n++) {
		const uint64_t next = n < 64 ? low >> (63U - n) & 1U : 0;
		const bool carry = rest >> 63;

		rest = rest << 1 | next;
		r.whole = r.whole << 1 | r.frac >> 63;
		r.frac <<= 1;
		if (carry || rest >= c) {
			rest -= c;
			r.frac |= 1U;
		}
	}
	return r;
}

void iqb_ratio_add(struct iqb_ratio *r, const struct iqb_ratio *step)
{
	r->frac += step->frac;
	r->whole += step->whole + (r->frac < step->frac);
}

uint64_t iqb_clock_extend(struct iqb_clock *clock, uint32_t count)
{
	clock->last += (uint64_t)(int64_t)(int32_t)(count - (uint32_t)clock->last);
	return clock->last;
}

uint64_t iqb_frame_cycle(uint64_t frame, int32_t ppb)
{
	const struct iqb_ratio r = iqb_ratio(frame * IQB_FRAME_CYCLES, (uint64_t)(PPB + ppb), PPB);

	return r.whole + (r.frac != 0);
}

uint64_t iqb_cycle_frame(uint64_t cycle, int32_t ppb)
{
	return iqb_ratio(cycle, PPB, (uint64_t)(PPB + ppb)).whole / IQB_FRAME_CYCLES;
}

#define RATE_LIMIT_Q32    ((int64_t)((IQB_FRAME_CYCLES / 10000) + 1) << 32)
#define WINDOW_ACQUIRE_Q16 ((int64_t)600 << 16)
#define WINDOW_TRACK_Q16   ((int64_t)48 << 16)
/* Added per frame since the last pulse, 100 ppb. A wider window would take a moved pulse for a change of the rate. */
#define WINDOW_DRIFT_Q16   ((int64_t)1 << 15)
/* The line is fitted to the pulses of 2 s. Their 12.5 ns steps then leave about 1 ppb of noise in the rate. */
#define WINDOW_PULSES     100
#define REJECTS_TO_RESET  10
#define MISSED_PULSES_MAX 50

void iqb_sync_reset(struct iqb_sync *sync)
{
	memset(sync, 0, sizeof(*sync));
}

bool iqb_sync_usable(const struct iqb_sync *sync, uint64_t local)
{
	return sync->good >= IQB_SYNC_LOCK_PULSES && sync->labeled &&
	       (int64_t)(local - sync->edge) < (int64_t)MISSED_PULSES_MAX * (int64_t)IQB_FRAME_CYCLES;
}

int32_t iqb_sync_ppb(const struct iqb_sync *sync)
{
	return (int32_t)((sync->rate_q32 / IQB_FRAME_CYCLES * PPB) >> 32);
}

int64_t iqb_sync_ppt(const struct iqb_sync *sync)
{
	return (sync->rate_q32 * 1000 / IQB_FRAME_CYCLES * PPB) >> 32;
}

static bool track(struct iqb_sync *sync, uint64_t cycle)
{
	uint64_t frames;
	int64_t error, predicted_frac, window;

	if (sync->good == 0) {
		iqb_sync_reset(sync);
		sync->edge = cycle;
		sync->good = 1;
		return true;
	}
	frames = (cycle - sync->edge + IQB_FRAME_CYCLES / 2) / IQB_FRAME_CYCLES;
	if (frames == 0 || frames > MISSED_PULSES_MAX) {
		sync->rejected++;
		if (++sync->run_rejected >= REJECTS_TO_RESET || frames > MISSED_PULSES_MAX) sync->good = 0;
		return false;
	}
	predicted_frac = sync->edge_frac + (((int64_t)frames * sync->rate_q32) >> 16);
	error = ((int64_t)(cycle - sync->edge - frames * IQB_FRAME_CYCLES) * 65536) - predicted_frac;
	window = sync->good < IQB_SYNC_LOCK_PULSES ? WINDOW_ACQUIRE_Q16 * (int64_t)frames
						   : WINDOW_TRACK_Q16 + WINDOW_DRIFT_Q16 * (int64_t)frames;
	if (error > window || error < -window) {
		sync->rejected++;
		if (++sync->run_rejected >= REJECTS_TO_RESET) sync->good = 0;
		return false;
	}
	{
		const int64_t n = sync->good < WINDOW_PULSES ? sync->good + 1 : WINDOW_PULSES;
		const int64_t den = n * (n + 1);
		const int64_t position = predicted_frac + error * 2 * (2 * n - 1) / den;

		sync->rate_q32 += (error * 6 / den / (int64_t)frames) * 65536;
		if (sync->rate_q32 > RATE_LIMIT_Q32) sync->rate_q32 = RATE_LIMIT_Q32;
		if (sync->rate_q32 < -RATE_LIMIT_Q32) sync->rate_q32 = -RATE_LIMIT_Q32;
		sync->edge += frames * IQB_FRAME_CYCLES + (uint64_t)(position >> 16);
		sync->edge_frac = (int32_t)(position & 0xffff);
	}
	sync->frame += frames;
	sync->run_rejected = 0;
	sync->good++;
	return true;
}

uint32_t iqb_label_width(uint64_t frame, uint32_t rest)
{
	const uint32_t index = (uint32_t)(frame & 15U), nibble = (uint32_t)(frame >> (4U * index)) & 15U;

	return IQB_LABEL_MIN_CYCLES + IQB_LABEL_STEP_CYCLES * (index << 4 | nibble) + IQB_LABEL_REST_CYCLES * rest +
	       IQB_LABEL_REST_CYCLES / 3U;
}

static void read_label(struct iqb_sync *sync, uint32_t code)
{
	const uint32_t index = code >> 4;

	if (index != sync->label_count || index > 15U) {
		sync->label_count = 0;
		if (index != 0) return;
	}
	if (index == 0) sync->label = 0;
	sync->label |= (uint64_t)(code & 15U) << (4U * index);
	if (++sync->label_count < 16U) return;
	sync->label_count = 0;
	sync->frame = sync->label + 15U;
	sync->labeled = true;
}

bool iqb_sync_pulse(struct iqb_sync *sync, uint64_t cycle, uint32_t width)
{
	const uint32_t code = (width - IQB_LABEL_MIN_CYCLES) / IQB_LABEL_STEP_CYCLES;
	const uint32_t rest = (width - IQB_LABEL_MIN_CYCLES) % IQB_LABEL_STEP_CYCLES / IQB_LABEL_REST_CYCLES;

	if (!track(sync, cycle + (rest < IQB_CYCLES_PER_PULSE_TICK ? rest : 0U))) return false;
	read_label(sync, code);
	return true;
}

int64_t iqb_sync_local_q16(const struct iqb_sync *sync, uint64_t tick, uint64_t from)
{
	const int64_t ahead = (int64_t)(tick - sync->frame * IQB_FRAME_CYCLES);
	/* The rate is below 2^41 and `ahead` below 2^33, so the product is taken in two parts. */
	const int64_t rate_q16 = sync->rate_q32 >> 16, rate_low = sync->rate_q32 & 0xffff;
	const int64_t drift_q16 = (ahead * rate_q16 + (ahead * rate_low >> 16)) / (int64_t)IQB_FRAME_CYCLES;

	return ((int64_t)(sync->edge - from) + ahead - (int64_t)IQB_PULSE_DELAY_CYCLES) * 65536 + sync->edge_frac + drift_q16;
}

uint64_t iqb_sync_tick(const struct iqb_sync *sync, uint64_t local)
{
	const uint64_t near = sync->frame * IQB_FRAME_CYCLES + local - sync->edge;

	return near - (uint64_t)(iqb_sync_local_q16(sync, near, local) >> 16);
}
