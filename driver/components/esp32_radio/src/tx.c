/* SPDX-License-Identifier: Apache-2.0 */
#include <string.h>

#include "radio.h"
#include "tx_arm.h"

#include "esp_attr.h"
#include "esp_cpu.h"
#include "xtensa/xtruntime.h"

#define TX_CONTROL_REG 0x60033d64
#define TX_CONTROL REG32(TX_CONTROL_REG)

#define MASKED_LEVEL 3
#define MASK_LEAD_CYCLES (10 * CPU_CYCLES_PER_US)
/* A slot that is not masked this long before its start stays silent. */
#define MIN_LEAD_CYCLES (2 * CPU_CYCLES_PER_US)
#define TRIGGER_CYCLES (20 * CPU_CYCLES_PER_US)
#define FIRST_SLOT_CYCLES (1000 * CPU_CYCLES_PER_US)
/* The bank changes this long before the start, inside the 84 cycles in which nothing plays. */
#define SWITCH_LEAD_CYCLES 72
#define END_MARGIN_CYCLES 24
/* The callback needs time between the trigger and its deadline. */
#define MIN_CALLBACK_CYCLES (20 * CPU_CYCLES_PER_US)
#define MIN_SLOT_CYCLES (TRIGGER_CYCLES + MIN_CALLBACK_CYCLES + MASK_LEAD_CYCLES)

/* The engine sees the arming write at its next 80 MHz clock edge. */
#define ENGINE_CLOCK_CYCLES 3
#define PHASE_SAMPLES 1200
#define PHASE_LOOKS 48
#define PHASE_AGREE 3
#define PHASE_ROUNDS_MAX 16
#define PHASE_VOTES 3
#define PHASE_LEAD_CYCLES 2000

/* The measurements leave the engine at bank 0, and run the arming code from another bank. */
#define MEASURE_BANK 0
#define MEASURE_CODE_BANK 1

/* Continuous mode. Each bank also holds the last samples of the unit before, so the bank may change at any time in this
 * window before the unit starts. */
#define OVERLAP_SAMPLES 1024
#define WINDOW_MARGIN_SAMPLES 64
#define WINDOW_CYCLES ((OVERLAP_SAMPLES - WINDOW_MARGIN_SAMPLES) * S3R_TX_CYCLES_PER_SAMPLE)
/* Zeros after each unit, which play when a change or the stop comes late. */
#define GUARD_SAMPLES 256
#define SEAM_FILL_CYCLES (30 * CPU_CYCLES_PER_US)
#define START_CODE_BANK 2
/* With a sample count of 0 the engine reads the bank round and round. */
#define RUN_ENDLESS ENGINE_RUN
_Static_assert(S3R_TX_UNIT_MAX == S3R_BANK_WORDS - OVERLAP_SAMPLES - GUARD_SAMPLES, "unit size");

#define EXACT_WAIT_TRIALS 128
#define EXACT_WAIT_TRIAL_LEAD 1000

static inline __attribute__((always_inline)) void wait_until(uint32_t cycle)
{
	while ((int32_t)(esp_cpu_get_cycle_count() - cycle) < 0) {
	}
}

static struct armed IRAM_ATTR NOINLINE_ATTR wait_on(uint32_t words[2], uint32_t cycle)
{
	const struct arming a = {
		.usage = &words[0],
		.control = &words[1],
		.switch_at = cycle - SWITCH_LEAD_CYCLES,
		.start_at = cycle,
		.row_end = arm_row(MEASURE_CODE_BANK),
	};
	return arm_code(MEASURE_CODE_BANK)(&a);
}

/* Runs the exact wait on two words in RAM. Returns its fixed delay, or a negative value when it varies. */
static int32_t IRAM_ATTR NOINLINE_ATTR exact_wait_measure(void)
{
	uint32_t words[2] = {0, 0};
	int32_t delay = -1;
	for (uint32_t i = 0; i < EXACT_WAIT_TRIALS; i++) {
		unsigned level = XTOS_SET_INTLEVEL(MASKED_LEVEL);
		uint32_t start = esp_cpu_get_cycle_count() + EXACT_WAIT_TRIAL_LEAD + i;
		int32_t measured = (int32_t)(wait_on(words, start).start - start);
		XTOS_RESTORE_INTLEVEL(level);
		if (measured < 0 || (i > 0 && measured != delay))
			return -1;
		delay = measured;
	}
	return delay;
}

/* The first cycle at or after the given one that is a whole number of engine clocks after the reference. The counter wraps
 * at a number that is not a multiple of 3, so its own remainder must not be used. */
static inline __attribute__((always_inline)) uint32_t engine_clock_after(uint32_t reference, uint32_t cycle)
{
	uint32_t rest = (cycle - reference) % ENGINE_CLOCK_CYCLES;
	return rest ? cycle + ENGINE_CLOCK_CYCLES - rest : cycle;
}

/* Plays PHASE_SAMPLES from a write at base + phase and tells whether the done bit is set at a fixed time after base.
 * The transmitter must be off. */
static bool IRAM_ATTR NOINLINE_ATTR done_seen(uint32_t usage, int32_t delay, uint32_t reference,
					     uint32_t phase, uint32_t look)
{
	uint32_t words[2] = {0, 0};
	for (;;) {
		unsigned level = XTOS_SET_INTLEVEL(MASKED_LEVEL);
		uint32_t base = engine_clock_after(reference, esp_cpu_get_cycle_count() + PHASE_LEAD_CYCLES);
		const struct arming a = {
			.usage = &REG32(BANK_USAGE_REG),
			.control = &TX_CONTROL,
			.owner = usage,
			.run = ENGINE_RUN | PHASE_SAMPLES,
			.switch_at = base + phase - SWITCH_LEAD_CYCLES,
			.start_at = base + phase - (uint32_t)delay,
			.row_end = arm_row(MEASURE_CODE_BANK),
		};
		uint32_t started = arm_code(MEASURE_CODE_BANK)(&a).start;
		wait_until(base + TRIGGER_CYCLES);
		TX_CONTROL = ENGINE_RUN | PHASE_SAMPLES | ENGINE_TRIGGER;
		TX_CONTROL = ENGINE_RUN | PHASE_SAMPLES;
		uint32_t at = base + PHASE_SAMPLES * S3R_TX_CYCLES_PER_SAMPLE - PHASE_LOOKS / 2 + look;
		uint32_t looked = wait_on(words, at - (uint32_t)delay).start;
		bool done = TX_CONTROL & ENGINE_DONE;
		XTOS_RESTORE_INTLEVEL(level);
		if (started == base + phase && looked == at)
			return done;
	}
}

/* A bus conflict can delay the read of the done bit, so the majority counts. */
static bool done_voted(uint32_t usage, int32_t delay, uint32_t reference, uint32_t phase, uint32_t look)
{
	uint32_t votes = 0;
	for (uint32_t i = 0; i < PHASE_VOTES; i++)
		votes += done_seen(usage, delay, reference, phase, look);
	return votes > PHASE_VOTES / 2;
}

/* Returns the distance from the reference to the cycle after the next clock edge of the engine, or a negative value.
 * An arming write at this phase may come up to two cycles late without an effect on the start. */
static int32_t engine_phase_measure(uint32_t usage, int32_t delay, uint32_t reference)
{
	int32_t phase = -1;
	for (uint32_t look = 0; look < PHASE_LOOKS && phase < 0; look++) {
		if (!done_voted(usage, delay, reference, 0, look))
			continue;
		if (look == 0)
			break;
		phase = 0;
		for (int32_t p = ENGINE_CLOCK_CYCLES - 1; p > 0; p--) {
			if (!done_voted(usage, delay, reference, (uint32_t)p, look))
				phase = p;
		}
	}
	return phase;
}

/* The measurement counts only when several rounds in a row agree. */
static int32_t engine_phase_find(uint32_t usage, int32_t delay, uint32_t reference)
{
	int32_t phase = -1;
	uint32_t agree = 0;
	for (uint32_t i = 0; i < PHASE_ROUNDS_MAX && agree < PHASE_AGREE; i++) {
		int32_t found = engine_phase_measure(usage, delay, reference);
		agree = found == phase ? agree + 1 : 1;
		phase = found;
	}
	return agree == PHASE_AGREE ? phase : -1;
}

/* Inlining would move this code to flash. One call plays the whole stream. */
static void IRAM_ATTR NOINLINE_ATTR play_slots(const struct s3r_tx_stream *s, uint32_t usage_saved,
					       int32_t delay, uint32_t clock_edge, struct s3r_tx_stats *stats)
{
	const uint32_t usage_free = usage_saved & ~BANK_USAGE_MASK;
	const uint32_t played_cycles = s->samples * S3R_TX_CYCLES_PER_SAMPLE;
	uint32_t start = engine_clock_after(clock_edge, esp_cpu_get_cycle_count() + FIRST_SLOT_CYCLES);
	enum s3r_tx_action action = S3R_TX_PLAY;
	bool playing = false;

	stats->start_cycle = start;
	for (uint32_t slot = 0; action == S3R_TX_PLAY || action == S3R_TX_SILENT; slot++) {
		uint32_t run = action == S3R_TX_PLAY ? ENGINE_RUN | s->samples : 0;
		uint32_t trigger = action == S3R_TX_PLAY ? run | ENGINE_TRIGGER : 0;
		struct arming a = {
			.usage = &REG32(BANK_USAGE_REG),
			.control = &TX_CONTROL,
			.owner = usage_free | 1u << slot % S3R_BANKS,
			.run = run,
			.switch_at = start - SWITCH_LEAD_CYCLES,
			.start_at = start - (uint32_t)delay,
			.row_end = arm_row((slot + 1) % S3R_BANKS),
		};
		arm_function *arm = arm_code((slot + 1) % S3R_BANKS);

		wait_until(start - MASK_LEAD_CYCLES);
		unsigned level = XTOS_SET_INTLEVEL(MASKED_LEVEL);
		if ((int32_t)(start - esp_cpu_get_cycle_count()) >= MIN_LEAD_CYCLES) {
			struct armed armed = arm(&a);
			wait_until(start + TRIGGER_CYCLES);
			TX_CONTROL = trigger;
			TX_CONTROL = run;
			XTOS_RESTORE_INTLEVEL(level);

			int32_t error = (int32_t)(armed.start - start);
			if (error < stats->start_error_min)
				stats->start_error_min = error;
			if (error > stats->start_error_max)
				stats->start_error_max = error;
			if (error < 0 || error >= ENGINE_CLOCK_CYCLES)
				stats->shifted++;
			if (playing && !(armed.status & ENGINE_DONE))
				stats->unfinished++;
			playing = action == S3R_TX_PLAY;
			if (playing)
				stats->played++;
			else
				stats->silent++;
		} else {
			XTOS_RESTORE_INTLEVEL(level);
			/* The slot before this one has ended by now, and its bank must be free for the callback. */
			wait_until(start);
			TX_CONTROL = 0;
			REG32(BANK_USAGE_REG) = usage_free;
			playing = false;
			stats->late++;
		}
		action = s->callback(s->arg, slot, start + s->slot_cycles - MASK_LEAD_CYCLES);
		start += s->slot_cycles;
	}
	if (playing)
		wait_until(start - s->slot_cycles + played_cycles + END_MARGIN_CYCLES);
	TX_CONTROL = 0;
	REG32(BANK_USAGE_REG) = usage_saved;
}

/* Adds the end of the unit before and the zeros after the unit. */
static void IRAM_ATTR NOINLINE_ATTR seam_fill(uint32_t unit, uint32_t samples)
{
	uint32_t *bank = radio_bank(unit % S3R_BANKS);
	const uint32_t *before = radio_bank((unit + S3R_BANKS - 1) % S3R_BANKS);
	uint32_t start = (uint32_t)((uint64_t)unit * samples % S3R_BANK_WORDS);
	for (uint32_t i = 1; i <= OVERLAP_SAMPLES; i++) {
		uint32_t index = (start - i) % S3R_BANK_WORDS;
		bank[index] = unit ? before[index] : 0;
	}
	for (uint32_t i = 0; i < GUARD_SAMPLES; i++)
		bank[(start + samples + i) % S3R_BANK_WORDS] = 0;
}

static bool IRAM_ATTR NOINLINE_ATTR unit_fill(const struct s3r_tx_continuous *s, uint32_t unit, uint32_t deadline)
{
	uint32_t first = (uint32_t)((uint64_t)unit * s->unit_samples % S3R_BANK_WORDS);
	if (!s->fill(s->arg, unit, radio_bank(unit % S3R_BANKS), first, deadline))
		return false;
	seam_fill(unit, s->unit_samples);
	return true;
}

/* Unit 0 is ready, and unit 1 too when more is set. */
static void IRAM_ATTR NOINLINE_ATTR play_continuous(const struct s3r_tx_continuous *s, uint32_t usage_saved,
						    int32_t delay, uint32_t clock_edge, bool more,
						    struct s3r_tx_continuous_stats *stats)
{
	const uint32_t usage_free = usage_saved & ~BANK_USAGE_MASK;
	const uint32_t unit_cycles = s->unit_samples * S3R_TX_CYCLES_PER_SAMPLE;
	uint32_t start = engine_clock_after(clock_edge, esp_cpu_get_cycle_count() + FIRST_SLOT_CYCLES);
	const struct arming a = {
		.usage = &REG32(BANK_USAGE_REG),
		.control = &TX_CONTROL,
		.owner = usage_free | 1,
		.run = RUN_ENDLESS,
		.switch_at = start - SWITCH_LEAD_CYCLES,
		.start_at = start - (uint32_t)delay,
		.row_end = arm_row(START_CODE_BANK),
	};
	arm_function *arm = arm_code(START_CODE_BANK);

	if (s->start_cycle)
		*s->start_cycle = start;
	wait_until(start - MASK_LEAD_CYCLES);
	unsigned level = XTOS_SET_INTLEVEL(MASKED_LEVEL);
	arm(&a);
	XTOS_RESTORE_INTLEVEL(level);

	uint32_t end = start + unit_cycles;
	stats->units = 1;
	for (uint32_t unit = 1; more; unit++) {
		uint32_t change = end - OVERLAP_SAMPLES * S3R_TX_CYCLES_PER_SAMPLE;
		more = unit_fill(s, unit + 1, change - SEAM_FILL_CYCLES);
		wait_until(change);
		REG32(BANK_USAGE_REG) = usage_free | 1u << unit % S3R_BANKS;
		uint32_t late = esp_cpu_get_cycle_count() - change;
		if (late > stats->max_late)
			stats->max_late = late;
		if (late > WINDOW_CYCLES)
			stats->late++;
		stats->units++;
		end += unit_cycles;
	}
	wait_until(end);
	TX_CONTROL = 0;
	REG32(BANK_USAGE_REG) = usage_saved;
}

/* Finds the fixed delay of the exact wait and a clock edge of the engine. The transmitter must be off. */
static esp_err_t timing_find(uint32_t usage_saved, int32_t *delay, uint32_t *clock_edge)
{
	uint32_t usage_free = usage_saved & ~BANK_USAGE_MASK;
	REG32(BANK_USAGE_REG) = usage_free;
	arm_load();
	uint32_t reference = esp_cpu_get_cycle_count();
	*delay = exact_wait_measure();
	int32_t phase = *delay < 0 ? -1 : engine_phase_find(usage_free | 1u << MEASURE_BANK, *delay, reference);
	TX_CONTROL = 0;
	*clock_edge = reference + (uint32_t)phase;
	return phase < 0 ? S3R_ERR_TIMING : ESP_OK;
}

esp_err_t s3r_tx_open(const struct s3r_tuning *t, unsigned step, int32_t *error_hz)
{
	return radio_open_tx(t, step, error_hz);
}

uint32_t *s3r_tx_bank(unsigned bank)
{
	return bank < S3R_BANKS ? radio_bank(bank) : NULL;
}

esp_err_t s3r_tx_run(const struct s3r_tx_stream *stream, struct s3r_tx_stats *stats)
{
	if (radio_state != RADIO_TX || xTaskGetCoreID(NULL) == tskNO_AFFINITY)
		return ESP_ERR_INVALID_STATE;
	/* The converter takes a sample every 6 cycles, so other slot lengths would shift the start by part of a sample. */
	if (!stream->callback || stream->samples == 0 || stream->samples > S3R_TX_MAX_SAMPLES ||
	    stream->slot_cycles % S3R_TX_CYCLES_PER_SAMPLE != 0 || stream->slot_cycles < MIN_SLOT_CYCLES ||
	    stream->slot_cycles > INT32_MAX ||
	    stream->slot_cycles < stream->samples * S3R_TX_CYCLES_PER_SAMPLE + S3R_TX_MIN_HOLE_CYCLES)
		return ESP_ERR_INVALID_ARG;

	uint32_t usage_saved = REG32(BANK_USAGE_REG);
	uint32_t clock_edge;
	int32_t delay;
	esp_err_t err = timing_find(usage_saved, &delay, &clock_edge);
	REG32(BANK_USAGE_REG) = usage_saved;
	if (err != ESP_OK)
		return err;

	struct s3r_tx_stats local;
	memset(&local, 0, sizeof(local));
	local.start_error_min = INT32_MAX;
	local.start_error_max = INT32_MIN;
	radio_transmitter_on();
	play_slots(stream, usage_saved, delay, clock_edge, &local);
	radio_transmitter_off();
	if (stats)
		*stats = local;
	return ESP_OK;
}

esp_err_t s3r_tx_run_continuous(const struct s3r_tx_continuous *stream, struct s3r_tx_continuous_stats *stats)
{
	if (radio_state != RADIO_TX || xTaskGetCoreID(NULL) == tskNO_AFFINITY)
		return ESP_ERR_INVALID_STATE;
	if (!stream->fill || stream->unit_samples < S3R_TX_UNIT_MIN || stream->unit_samples > S3R_TX_UNIT_MAX)
		return ESP_ERR_INVALID_ARG;

	struct s3r_tx_continuous_stats local = {0};
	uint32_t usage_saved = REG32(BANK_USAGE_REG);
	uint32_t clock_edge;
	int32_t delay;
	esp_err_t err = timing_find(usage_saved, &delay, &clock_edge);
	/* The measurement needs the end of banks 0 and 1, so the first units are written after it. */
	REG32(BANK_USAGE_REG) = usage_saved & ~BANK_USAGE_MASK;
	uint32_t no_deadline = esp_cpu_get_cycle_count() + INT32_MAX;
	if (err == ESP_OK && unit_fill(stream, 0, no_deadline)) {
		bool more = unit_fill(stream, 1, no_deadline);
		radio_transmitter_on();
		play_continuous(stream, usage_saved, delay, clock_edge, more, &local);
		radio_transmitter_off();
	}
	REG32(BANK_USAGE_REG) = usage_saved;
	if (stats)
		*stats = local;
	return err;
}

void s3r_tx_close(void)
{
	if (radio_state == RADIO_TX)
		radio_close();
}
