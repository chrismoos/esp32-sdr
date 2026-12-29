/* SPDX-License-Identifier: Apache-2.0 */
#include <string.h>

#include "iqb_rx.h"

#ifdef ESP_PLATFORM
#define UNPACK iqb_unpack_pie
#define HALVE4 iqb_halve4_pie
#define HALVE6 iqb_halve6_pie
#define FIR    iqb_fir_pie
#define MIX    iqb_mix_pie
#else
#define UNPACK iqb_unpack_c
#define HALVE4 iqb_halve4_c
#define HALVE6 iqb_halve6_c
#define FIR    iqb_fir_c
#define MIX    iqb_mix_c
#endif

#define GROUP 8U
/* The vector filter reads this many samples past its last tap. */
#define FIR_AHEAD 12U
#define LINE      256U
#define STEP_MIDS IQB_RX_BLOCK
/* Mid sample m has its center at sample 8 m - 97.5, counted from the ring's group of 8 that holds ADC sample 0. */
#define MID_CENTER_CYCLES_X2 (195 * (int64_t)IQB_CYCLES_PER_ADC)
#define CYCLES_PER_MID       (8U * IQB_CYCLES_PER_ADC)

_Static_assert(IQB_RX_FEED / 4U == IQB_RX_MIX_BLOCK, "a step mixes one block");
_Static_assert(IQB_RX_AHEAD == IQB_HALVE_AHEAD, "the filters read this far");

void iqb_rx_front_start(struct iqb_rx_front *f, uint32_t wire_hz, int32_t mix)
{
	if (f->wire_hz != wire_hz) iqb_rx2_design(f->table, wire_hz);
	f->wire_hz = wire_hz;
	if (f->mix != mix) iqb_mix_design(f->mixer, mix);
	f->mix = mix;
	f->size = iqb_rx2_size(wire_hz);
	memset(f->adc, 0, sizeof(f->adc));
	memset(f->half, 0, sizeof(f->half));
	memset(f->quarter, 0, sizeof(f->quarter));
	f->fill = f->mids = f->used = f->skew = f->line_left = 0;
	f->mid_first = 0;
}

static void keep_tail(int16_t *rail, uint32_t added)
{
	memcpy(rail, rail + added, IQB_RX_AHEAD * sizeof(*rail));
}

static void discard(struct iqb_rx_front *f, uint32_t least)
{
	const uint32_t used = f->used > least ? f->used / GROUP * GROUP : least, kept = f->mids - used;

	for (uint32_t r = 0; r < 2; r++) memmove(f->mid[r], f->mid[r] + used, kept * sizeof(int16_t));
	f->mid_first += used;
	f->mids = kept;
	f->used = 0;
}

static void step(struct iqb_rx_front *f)
{
	if (f->mids + STEP_MIDS > IQB_RX_MID) discard(f, STEP_MIDS);
	for (uint32_t r = 0; r < 2; r++) {
		HALVE4(f->adc[r], f->half[r] + IQB_RX_AHEAD, IQB_RX_FEED / 16U);
		HALVE4(f->half[r], f->quarter[r] + IQB_RX_AHEAD, IQB_RX_FEED / 32U);
	}
	if (f->mix) MIX(f->quarter[0] + IQB_RX_AHEAD, f->quarter[1] + IQB_RX_AHEAD, f->mixer, IQB_RX_MIX_BLOCK / GROUP);
	for (uint32_t r = 0; r < 2; r++) {
		HALVE6(f->quarter[r], f->mid[r] + f->mids, IQB_RX_FEED / 64U);
		keep_tail(f->adc[r], IQB_RX_FEED);
		keep_tail(f->half[r], IQB_RX_FEED / 2U);
		keep_tail(f->quarter[r], IQB_RX_FEED / 4U);
	}
	f->mids += STEP_MIDS;
	f->fill = 0;
}

static void feed(struct iqb_rx_front *f, const uint32_t *words, uint32_t count)
{
	while (count) {
		const uint32_t room = IQB_RX_FEED - f->fill, n = count < room ? count : room;

		UNPACK(words, f->adc[0] + IQB_RX_AHEAD + f->fill, f->adc[1] + IQB_RX_AHEAD + f->fill, n);
		f->fill += n;
		words += n;
		count -= n;
		if (f->fill == IQB_RX_FEED) step(f);
	}
}

void iqb_rx_front_add(struct iqb_rx_front *f, const uint32_t *ring, uint32_t ring_words, uint32_t start, uint32_t count,
		      uint64_t sample)
{
	uint32_t at = start, left = count;

	if (sample == 0) {
		f->skew = start % GROUP;
		memset(f->split, 0, sizeof(f->split));
	}
	discard(f, 0);
	while (left && at % GROUP) {
		f->split[at % GROUP] = ring[at];
		at = (at + 1U) % ring_words;
		left--;
		if (at % GROUP == 0) feed(f, f->split, GROUP);
	}
	while (left >= GROUP) {
		const uint32_t whole = left - left % GROUP, run = ring_words - at < whole ? ring_words - at : whole;

		feed(f, ring + at, run);
		at = (at + run) % ring_words;
		left -= run;
	}
	for (; left; left--, at++) f->split[at % GROUP] = ring[at];
}

static int64_t mid_position(const struct iqb_rx_front *f, const struct iqb_sync *sync, uint64_t epoch, uint64_t sample)
{
	const int64_t local = iqb_sync_local_q16(sync, sample * IQB_TICKS_PER_SAMPLE(f->wire_hz), epoch);
	const int64_t cycles = local + (((int64_t)f->skew * IQB_CYCLES_PER_ADC * 2 + MID_CENTER_CYCLES_X2) << 15);

	/* Q16 cycles to Q32 samples without overflow. */
	return (cycles / (int64_t)CYCLES_PER_MID << 16) + ((cycles % (int64_t)CYCLES_PER_MID << 16) / (int64_t)CYCLES_PER_MID);
}

uint64_t iqb_rx_front_first(const struct iqb_rx_front *f, const struct iqb_sync *sync, uint64_t epoch)
{
	const uint64_t settle = (uint64_t)(f->size.taps + 4U * IQB_RX_AHEAD) * CYCLES_PER_MID;
	const uint64_t tick = iqb_sync_tick(sync, epoch + settle);
	const uint64_t chunk = (uint64_t)IQB_RX_CHUNK * IQB_TICKS_PER_SAMPLE(f->wire_hz);

	return (tick + chunk - 1U) / chunk * IQB_RX_CHUNK;
}

static inline int32_t clamp8(int32_t v)
{
#ifdef ESP_PLATFORM
	__asm__("clamps %0, %0, 7" : "+a"(v));
	return v;
#else
	return v > INT8_MAX ? INT8_MAX : v < INT8_MIN ? INT8_MIN : v;
#endif
}

static void narrow(const int16_t *rail, int8_t *out, uint32_t count, uint32_t digital)
{
	const int32_t down = 8 - (int32_t)digital, half = 1 << (down - 1);

	for (uint32_t n = 0; n < count; n++) out[2U * n] = (int8_t)clamp8((rail[n] + half) >> down);
}

int iqb_rx_front_chunk(struct iqb_rx_front *f, const struct iqb_sync *sync, uint64_t epoch, uint64_t first, uint32_t digital,
		       int8_t *out)
{
	int16_t rails[2][IQB_RX_CHUNK] IQB_ALIGN16;
	const uint32_t taps = f->size.taps;
	struct iqb_fir_job job = {.i = f->mid[0], .q = f->mid[1], .out_i = rails[0], .out_q = rails[1], .table = f->table,
				  .nout = IQB_RX_CHUNK, .groups = taps / GROUP, .phases = f->size.phases};
	int64_t begin, end;

	if (f->line_left == 0 || f->line_next != first) {
		f->line_at = mid_position(f, sync, epoch, first);
		f->line_step = (mid_position(f, sync, epoch, first + LINE) - f->line_at) / (int64_t)LINE;
		f->line_next = first;
		f->line_left = LINE;
	}
	begin = f->line_at - (int64_t)((f->mid_first + IQB_FIR_BEFORE(taps)) << 32);
	end = begin + (int64_t)IQB_RX_CHUNK * f->line_step;
	if (begin < 0) return -1;
	f->used = begin >> 32 < f->mids ? (uint32_t)(begin >> 32) : f->mids;
	if ((end >> 32) + taps + FIR_AHEAD > f->mids) return 0;
	job.pos = (struct iqb_position){(uint32_t)(begin >> 32), (uint32_t)begin};
	job.step = (struct iqb_position){(uint32_t)(f->line_step >> 32), (uint32_t)f->line_step};
	f->line_at += (int64_t)IQB_RX_CHUNK * f->line_step;
	f->line_next += IQB_RX_CHUNK;
	f->line_left -= IQB_RX_CHUNK;
	FIR(&job);
	for (uint32_t r = 0; r < 2; r++) narrow(rails[r], out + r, IQB_RX_CHUNK, digital);
	return 1;
}

bool iqb_rx_front_block(struct iqb_rx_front *f, uint32_t digital, int8_t *out)
{
	if (f->used + IQB_RX_BLOCK > f->mids) return false;
	for (uint32_t r = 0; r < 2; r++) narrow(f->mid[r] + f->used, out + r, IQB_RX_BLOCK, digital);
	f->used += IQB_RX_BLOCK;
	return true;
}
