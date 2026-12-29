/* SPDX-License-Identifier: Apache-2.0 */
#include <string.h>

#include "check.h"
#include "rx_track.h"

#define UNITS 4000
#define SAMPLE_MASK 0xfffffu

static uint32_t memory[TRACK_BANKS][TRACK_BANK_WORDS];
static uint32_t shadow[TRACK_BANKS][TRACK_BANK_WORDS]; /* sample number of each word */
static uint32_t seed = 1;

static uint32_t random_below(uint32_t limit)
{
	seed = seed * 1664525u + 1013904223u;
	return (uint32_t)(((uint64_t)seed * limit) >> 32);
}

enum fault {
	FAULT_NONE,
	FAULT_GAP, /* samples at the seam are lost */
	FAULT_REPEAT, /* samples at the seam go to both banks */
	FAULT_HOLE, /* one sample near the end of the old bank is lost */
	FAULT_TOO_LATE, /* the change comes after the marked words */
	FAULT_MARKER_SAMPLE, /* the word at the seam equals the marker */
	FAULT_MARKER_INSIDE, /* a word shortly before the seam equals the marker */
	FAULT_COUNT,
};

static struct track start_track(void)
{
	struct track t;
	memset(&t, 0, sizeof(t));
	for (unsigned i = 0; i < TRACK_BANKS; i++)
		t.bank[i] = memory[i];
	memset(memory, 0, sizeof(memory));
	track_prepare(&t, 0, 0);
	return t;
}

static void engine_write(uint32_t bank, uint64_t sample)
{
	/* Small sample values, as from a quiet receiver, and full-scale values both occur. */
	memory[bank][track_index(sample)] = random_below(4) ? random_below(64) : (TRACK_MARKER & SAMPLE_MASK);
	shadow[bank][track_index(sample)] = (uint32_t)sample;
}

/* Runs the engine until the faulty seam has been checked. Returns the unit whose close failed, or UNITS. */
static uint32_t run(enum fault fault, uint32_t fault_unit, uint32_t *length)
{
	struct track t = start_track();
	uint64_t sample = 0, expected = 0;

	for (uint32_t unit = 0; unit < UNITS; unit++) {
		uint64_t planned = (uint64_t)(unit + 1) * TRACK_UNIT_WORDS;
		uint32_t seam = random_below(TRACK_MAX_SEAM - 1) + 1;
		uint32_t bank = unit % TRACK_BANKS, next = (unit + 1) % TRACK_BANKS;
		bool faulty = fault != FAULT_NONE && unit + 1 == fault_unit;
		if (faulty && fault == FAULT_TOO_LATE)
			seam = TRACK_MARK_WORDS + random_below(200);
		if (faulty && seam < 40)
			seam += 40;

		track_prepare(&t, unit + 1, planned);
		for (; sample < planned + seam; sample++)
			engine_write(bank, sample);
		if (faulty) {
			uint32_t n = 1 + random_below(*length);
			if (fault == FAULT_GAP)
				sample += n;
			if (fault == FAULT_REPEAT)
				for (uint32_t i = 1; i <= n; i++)
					engine_write(next, sample - i);
			if (fault == FAULT_HOLE)
				memory[bank][track_index(sample - 1 - n)] = TRACK_MARKER;
			if (fault == FAULT_MARKER_SAMPLE)
				memory[bank][track_index(sample - 1)] = TRACK_MARKER;
			if (fault == FAULT_MARKER_INSIDE)
				memory[bank][track_index(sample - 1 - n)] = TRACK_MARKER;
		}

		struct track_unit u;
		if (!track_close_unit(&t, &u))
			return unit;
		CHECK(u.number == unit && u.bank == bank && u.sample == expected);
		CHECK(u.first == track_index(u.sample) && u.count < TRACK_BANK_WORDS);
		for (uint32_t i = 0; i < u.count; i++)
			CHECK(shadow[bank][(u.first + i) % TRACK_BANK_WORDS] == (uint32_t)(u.sample + i));
		expected += u.count;
		if (!faulty)
			CHECK(expected == sample);
	}
	return UNITS;
}

int main(void)
{
	uint32_t length = 1;
	CHECK(run(FAULT_NONE, 0, &length) == UNITS);

	unsigned long faults = 0;
	for (int fault = FAULT_GAP; fault < FAULT_COUNT; fault++) {
		for (uint32_t i = 0; i < 300; i++, faults++) {
			uint32_t unit = 1 + random_below(8);
			length = 1 + random_below(30);
			uint32_t failed = run((enum fault)fault, unit, &length);
			/* The fault shows either at the end of the old unit or at the start of the new one. */
			CHECK(failed == unit - 1 || failed == unit);
		}
	}
	printf("rx_track: %d seams joined, %lu faults reported\n", UNITS, faults);
	return 0;
}
