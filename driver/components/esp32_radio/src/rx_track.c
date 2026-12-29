/* SPDX-License-Identifier: Apache-2.0 */
#include "rx_track.h"

#define UNROLL 8

/* Planned changes are multiples of 2048 samples apart from index 0, so marked words never wrap. */
_Static_assert(TRACK_UNIT_WORDS % 2048 == 0 && TRACK_MARK_WORDS <= 2048, "marked words must not wrap");
_Static_assert(TRACK_MARK_WORDS % UNROLL == 0, "marked words must fill whole groups");

static inline __attribute__((always_inline)) void mark(uint32_t *p)
{
	for (const uint32_t *end = p + TRACK_MARK_WORDS; p != end; p += UNROLL) {
		/* The empty statement keeps the compiler from calling memset, which is outside the checked code. */
		__asm__("" : "+r"(p));
		p[0] = TRACK_MARKER;
		p[1] = TRACK_MARKER;
		p[2] = TRACK_MARKER;
		p[3] = TRACK_MARKER;
		p[4] = TRACK_MARKER;
		p[5] = TRACK_MARKER;
		p[6] = TRACK_MARKER;
		p[7] = TRACK_MARKER;
	}
}

void TRACK_TIMED track_prepare(const struct track *t, uint32_t unit, uint64_t planned)
{
	uint32_t *bank = t->bank[unit % TRACK_BANKS];
	mark(bank + track_index(planned));
	mark(bank + track_index(planned + TRACK_UNIT_WORDS));
}

/* Finds the first word whose marker state differs from the state before the seam. */
static inline __attribute__((always_inline)) uint32_t find(const uint32_t *w, bool marker_first)
{
	uint32_t n = 0;
#pragma GCC unroll 8
	while (n < TRACK_MAX_SEAM && (w[n] == TRACK_MARKER) == marker_first)
		n++;
	if (n == TRACK_MAX_SEAM)
		return TRACK_MARK_WORDS;
#pragma GCC unroll 8
	for (uint32_t i = 0; i < TRACK_GUARD_WORDS; i++) {
		if ((w[n + i] == TRACK_MARKER) == marker_first)
			return TRACK_MARK_WORDS;
	}
	return n;
}

uint32_t TRACK_TIMED track_find_end(const uint32_t *bank, uint32_t index)
{
	return find(bank + index, false);
}

uint32_t TRACK_TIMED track_find_start(const uint32_t *bank, uint32_t index)
{
	return find(bank + index, true);
}

bool TRACK_TIMED track_close_unit(struct track *t, struct track_unit *out)
{
	const uint32_t *bank = t->bank[t->unit % TRACK_BANKS];
	uint64_t next = t->planned + TRACK_UNIT_WORDS;

	t->found_start = track_find_start(bank, track_index(t->planned));
	if (t->found_start != t->start)
		return false;
	uint32_t end = track_find_end(bank, track_index(next));
	if (end == TRACK_MARK_WORDS) {
		/* The faulty change is the one that ends this unit. */
		t->unit++;
		t->planned = next;
		t->start = end;
		return false;
	}

	out->number = t->unit;
	out->bank = t->unit % TRACK_BANKS;
	out->sample = t->planned + t->start;
	out->first = track_index(out->sample);
	out->count = TRACK_UNIT_WORDS + end - t->start;
	t->unit++;
	t->planned = next;
	t->start = end;
	return true;
}
