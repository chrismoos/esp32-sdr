/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef ESP_PLATFORM
#include "esp_attr.h"
#define TRACK_TIMED IRAM_ATTR
#else
#define TRACK_TIMED
#endif

#define TRACK_BANKS 3
#define TRACK_BANK_WORDS 16384u
#define TRACK_UNIT_WORDS 10240u
#define TRACK_MAX_LATE 512u
/* Words after a planned bank change that hold markers. Late changes and the reaction time must fit. */
#define TRACK_MARK_WORDS 1024u
/* Words that must be uniform on the far side of a seam. */
#define TRACK_GUARD_WORDS 64u
#define TRACK_MAX_SEAM (TRACK_MARK_WORDS - TRACK_GUARD_WORDS)
/* Receive words can have bits 31:27, 25 and 23 set above the sample. Bits 26, 24 and 21 of the marker were never seen. */
#define TRACK_MARKER 0xa5a80200u

/* A position inside the marked words is given in samples after the planned bank change. */
struct track_unit {
	uint32_t number;
	uint32_t bank;
	uint32_t first;
	uint32_t count;
	uint64_t sample;
};

struct track {
	uint32_t *bank[TRACK_BANKS];
	uint32_t unit; /* unit that the engine writes */
	uint32_t start; /* position at which that unit must start */
	uint64_t planned; /* sample number of its planned start */
	uint32_t found_start; /* result of the last seam check */
};

static inline uint32_t track_index(uint64_t sample)
{
	return (uint32_t)sample & (TRACK_BANK_WORDS - 1);
}

/* Writes the markers for a unit into its bank, which the CPU must own. */
void track_prepare(const struct track *t, uint32_t unit, uint64_t planned);

/* Position of the first marker in a bank, or TRACK_MARK_WORDS when no clean end exists. */
uint32_t track_find_end(const uint32_t *bank, uint32_t index);

/* Position of the first sample in a bank, or TRACK_MARK_WORDS when no clean start exists. */
uint32_t track_find_start(const uint32_t *bank, uint32_t index);

/* Closes the current unit after its bank belongs to the CPU again. The next unit becomes the current one.
 * Returns false when the start of the closed unit is not the end of the unit before it, or when its end is not clean. */
bool track_close_unit(struct track *t, struct track_unit *out);
