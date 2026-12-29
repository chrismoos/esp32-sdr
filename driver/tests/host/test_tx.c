/* SPDX-License-Identifier: Apache-2.0 */
/* Runs tx.c against a model of the transmit engine and a simulated cycle counter. */
#include "sim.h"
#include "tx_arm.h"

#define CONTROL REG32(0x60033d64)
#define SAMPLES 12486
#define SLOT_CYCLES 75000
#define WAIT_DELAY 9
#define ENGINE_CLOCK 3
#define READ_CYCLES 7

static uint32_t now = 0xfff00000u; /* the counter wraps early in the test */
static uint64_t elapsed, first_elapsed;
static uint32_t end_of_play;
static bool playing, transmitter;
static unsigned armed;
static uint32_t first_start, last_start;

static uint32_t slots, late_slot, late_cycles, silent_slot;
static unsigned calls;
static uint32_t engine_phase; /* position of the clock edges of the engine */
static uint32_t conflict_every, conflict_cycles, writes;

static void step(uint32_t cycles)
{
	now += cycles;
	elapsed += cycles;
	if (playing && (int32_t)(now - end_of_play) >= 0) {
		playing = false;
		CONTROL |= ENGINE_DONE;
	}
}

uint32_t esp_cpu_get_cycle_count(void)
{
	step(READ_CYCLES);
	return now;
}

struct armed arm_slot(const struct arming *a)
{
	CHECK(sim_masked == 3);
	CHECK((int32_t)(a->switch_at - now) > 0);
	step(a->switch_at - now);
	struct armed result = {.status = *a->control};
	/* The copy that runs must be in a bank that the engine neither owns nor gets. */
	if (a->control == &CONTROL)
		CHECK(!((*a->usage | a->owner) & 1u << (a->row_end - 1)));
	*a->usage = a->owner;
	*a->control = 0;
	step(a->start_at + WAIT_DELAY - now);
	if (transmitter && conflict_every && ++writes % conflict_every == 0)
		step(conflict_cycles);
	*a->control = a->run;
	result.start = now;
	if (a->control != &CONTROL)
		return result;
	CHECK(!playing);
	uint32_t wait = (engine_phase + ENGINE_CLOCK - 1 + ENGINE_CLOCK - elapsed % ENGINE_CLOCK) % ENGINE_CLOCK;
	if (a->run) {
		playing = true;
		end_of_play = now + wait + (a->run & ENGINE_COUNT_MAX) * 6;
	}
	CHECK((a->owner & ~BANK_USAGE_MASK) == SIM_USAGE_OTHER);
	if (!transmitter)
		return result;
	/* The engine must see every start at the same distance, also after a short bus conflict. */
	uint64_t seen = elapsed + wait;
	if (armed++ == 0) {
		first_start = now;
		first_elapsed = seen;
		CHECK(wait == ENGINE_CLOCK - 1);
	}
	if (conflict_cycles < ENGINE_CLOCK)
		CHECK((seen - first_elapsed) % SLOT_CYCLES == 0);
	last_start = now;
	if (a->run) {
		CHECK(a->run == (ENGINE_RUN | SAMPLES));
		CHECK(a->owner == (SIM_USAGE_OTHER | 1u << (seen - first_elapsed) / SLOT_CYCLES % 3));
	}
	return result;
}

static bool loaded;

void arm_load(void)
{
	CHECK((SIM_USAGE & BANK_USAGE_MASK) == 0);
	loaded = true;
}

arm_function *arm_code(unsigned bank)
{
	CHECK(loaded && bank < S3R_BANKS);
	return arm_slot;
}

uint32_t arm_row(unsigned bank)
{
	return bank + 1;
}

void radio_transmitter_on(void)
{
	transmitter = true;
}

void radio_transmitter_off(void)
{
	CHECK(!playing && CONTROL == 0 && SIM_USAGE == (SIM_USAGE_OTHER | 1));
	transmitter = false;
}

esp_err_t radio_open_tx(const struct s3r_tuning *t, unsigned step_number, int32_t *error_hz)
{
	(void)t, (void)step_number, (void)error_hz;
	radio_state = RADIO_TX;
	return ESP_OK;
}

static enum s3r_tx_action callback(void *arg, uint32_t slot, uint32_t deadline)
{
	CHECK(arg == &slots && slot == calls++);
	CHECK(sim_masked == 0);
	/* The bank for slot + 2 must belong to the CPU, and the slot must have started. */
	CHECK((SIM_USAGE & 1u << (slot + 2) % 3) == 0);
	CHECK(armed == 0 || (int32_t)(now - (first_start + slot * SLOT_CYCLES)) >= 0);
	CHECK(deadline == first_start + (slot + 1) * SLOT_CYCLES - 2400);
	step(slot == late_slot ? late_cycles : 50000);
	if (slot + 1 == slots)
		return S3R_TX_STOP;
	return slot == silent_slot ? S3R_TX_SILENT : S3R_TX_PLAY;
}

static struct s3r_tx_stats play(uint32_t count, uint32_t late_at, uint32_t late, uint32_t silent_at)
{
	const struct s3r_tx_stream stream = {SAMPLES, SLOT_CYCLES, callback, &slots};
	struct s3r_tx_stats stats;
	slots = count, late_slot = late_at, late_cycles = late, silent_slot = silent_at;
	calls = armed = writes = 0;
	SIM_USAGE = SIM_USAGE_OTHER | 1;
	CHECK(s3r_tx_open(NULL, 0, NULL) == ESP_OK);
	CHECK(s3r_tx_run(&stream, &stats) == ESP_OK);
	CHECK(!transmitter && calls == count);
	CHECK(stats.start_cycle == first_start);
	CHECK(stats.start_error_min == 0 && stats.start_error_max == (int32_t)conflict_cycles && stats.unfinished == 0);
	CHECK((stats.shifted > 0) == (conflict_cycles >= ENGINE_CLOCK));
	CHECK(stats.played + stats.silent + stats.late == count);
	s3r_tx_close();
	CHECK(radio_state == RADIO_IDLE);
	return stats;
}

int main(void)
{
	const uint32_t never = UINT32_MAX;
	sim_memory();

	/* Long enough for the counter to wrap once more. */
	struct s3r_tx_stats s = play(70000, never, 0, never);
	CHECK(s.played == 70000);
	for (engine_phase = 0; engine_phase < ENGINE_CLOCK; engine_phase++) {
		conflict_every = 7;
		for (conflict_cycles = 0; conflict_cycles <= 3; conflict_cycles++)
			play(100, never, 0, never);
		conflict_cycles = 0;
	}
	s = play(1, never, 0, never);
	CHECK(s.played == 1);
	s = play(100, never, 0, 40);
	CHECK(s.silent == 1 && s.late == 0);

	/* The callback of slot 50 starts about 5000 cycles into the slot. */
	s = play(100, 50, 69000, never);
	CHECK(s.late == 0);
	s = play(100, 50, 69900, never);
	CHECK(s.late == 1);
	s = play(100, 50, 160000, never);
	CHECK(s.late > 1 && last_start == first_start + 99 * SLOT_CYCLES);

	struct s3r_tx_stream bad = {SAMPLES, SLOT_CYCLES + 1, callback, &slots};
	CHECK(s3r_tx_run(&bad, NULL) == ESP_ERR_INVALID_STATE);
	CHECK(s3r_tx_open(NULL, 0, NULL) == ESP_OK);
	CHECK(s3r_tx_run(&bad, NULL) == ESP_ERR_INVALID_ARG);
	bad.slot_cycles = SAMPLES * 6 + 78;
	CHECK(s3r_tx_run(&bad, NULL) == ESP_ERR_INVALID_ARG);
	bad.slot_cycles = SLOT_CYCLES, bad.samples = 0;
	CHECK(s3r_tx_run(&bad, NULL) == ESP_ERR_INVALID_ARG);
	CHECK(!transmitter);
	printf("tx: slot times, late, silent and stop\n");
	return 0;
}
