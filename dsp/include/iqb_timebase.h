/* SPDX-License-Identifier: Apache-2.0 */
#ifndef IQB_TIMEBASE_H_
#define IQB_TIMEBASE_H_

#include <stdbool.h>
#include <stdint.h>

#include "iqb_rates.h"

/* Time is counted in ticks of an exact 240 MHz since the transmit board booted. Its cycle counter runs fast by the
 * crystal's error, so tick = cycle / (1 + ppb / 10^9). Wire sample n belongs to tick n * IQB_TICKS_PER_SAMPLE(rate), and
 * frame n starts at tick n * IQB_FRAME_CYCLES. Both boards count both from tick 0. */
#define IQB_TICK_HZ                 IQB_CPU_HZ
#define IQB_TICKS_PER_SAMPLE(wire_hz) (IQB_TICK_HZ / (wire_hz))

/* a * b / c with the fraction in units of 2^-64. The quotient has to fit. */
struct iqb_ratio {
	uint64_t whole, frac;
};
struct iqb_ratio iqb_ratio(uint64_t a, uint64_t b, uint64_t c);
void iqb_ratio_add(struct iqb_ratio *r, const struct iqb_ratio *step);

/* Extends a wrapping 32-bit count. Call at least once per half period. */
struct iqb_clock {
	uint64_t last;
};
uint64_t iqb_clock_extend(struct iqb_clock *clock, uint32_t count);

/* First cycle of the transmit board at or after a frame's start, and the last frame that started by a cycle. */
uint64_t iqb_frame_cycle(uint64_t frame, int32_t ppb);
uint64_t iqb_cycle_frame(uint64_t cycle, int32_t ppb);

/* Follows the frame pulse on the receive board's own 240 MHz count. */
struct iqb_sync {
	uint64_t edge;    /* filtered local time of the last pulse, integer cycles */
	int32_t edge_frac; /* and the fraction, Q16 */
	int64_t rate_q32; /* local cycles per frame minus nominal, Q32 */
	uint64_t frame;   /* transmit frame number of the last pulse */
	uint32_t good;
	uint32_t rejected;
	uint32_t run_rejected;
	bool labeled;
	uint64_t label;
	uint32_t label_count;
};
#define IQB_SYNC_LOCK_PULSES 25

void iqb_sync_reset(struct iqb_sync *sync);
/* A pulse that rose at a local cycle. Call at its end. False when it was rejected. */
bool iqb_sync_pulse(struct iqb_sync *sync, uint64_t cycle, uint32_t width);

/* The pulse output has 80 MHz steps, so a pulse rises up to 2 cycles early. That rest and the frame number are in its
 * width: MIN + STEP * (index << 4 | nibble) + REST * rest + REST / 3, with index = frame & 15, and nibble = bits
 * 4 * index and up of the frame number. 16 pulses in a row (320 ms) give all 64 bits. */
#define IQB_CYCLES_PER_PULSE_TICK 3U
#define IQB_LABEL_MIN_CYCLES  2400U
#define IQB_LABEL_STEP_CYCLES 36U
#define IQB_LABEL_REST_CYCLES 9U
#define IQB_PULSE_DELAY_CYCLES 9600U
uint32_t iqb_label_width(uint64_t frame, uint32_t rest);
bool iqb_sync_usable(const struct iqb_sync *sync, uint64_t local);
/* The local crystal's error in parts per billion. */
int32_t iqb_sync_ppb(const struct iqb_sync *sync);
/* The same in parts per trillion. */
int64_t iqb_sync_ppt(const struct iqb_sync *sync);

/* Local time of a tick in cycles, Q16, relative to local cycle `from`. */
int64_t iqb_sync_local_q16(const struct iqb_sync *sync, uint64_t tick, uint64_t from);
uint64_t iqb_sync_tick(const struct iqb_sync *sync, uint64_t local);

#endif
