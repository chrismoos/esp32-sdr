/* SPDX-License-Identifier: Apache-2.0 */
/* Runs the continuous mode of tx.c against a model that reads the sample banks like the engine. */
#include "sim.h"
#include "tx_arm.h"

#define CONTROL REG32(0x60033d64)
#define WAIT_DELAY 9
#define READ_CYCLES 7
#define ENGINE_CLOCK 3
#define VALUES 1000003u /* a prime, so a repeat of a bank cannot look right */

static uint32_t now = 0xfff00000u;
static uint32_t end_of_count;
static bool counting, endless, transmitter;
static uint32_t started, consumed;
static unsigned bank, reaction; /* the engine changes the bank this many samples after the write */
static unsigned pending;

static uint32_t samples, units, asked, late_unit, late_cycles;
static uint32_t wrong, zeros, fill_cycles;

static uint32_t value(uint64_t n)
{
	return (uint32_t)(n % VALUES) + 1;
}

static void consume(void)
{
	while (endless && (int32_t)(now - (started + consumed * 6)) >= 0) {
		uint32_t usage = SIM_USAGE & BANK_USAGE_MASK;
		CHECK(usage == 1 || usage == 2 || usage == 4);
		unsigned owner = (unsigned)__builtin_ctz(usage);
		if (owner == bank)
			pending = reaction;
		else if (pending == 0)
			bank = owner, pending = reaction;
		else
			pending--;
		uint32_t got = radio_bank(bank)[consumed % S3R_BANK_WORDS];
		if (consumed < units * samples) {
			wrong += got != value(consumed);
			zeros += got == 0;
		} else {
			CHECK(got == 0);
		}
		consumed++;
	}
}

static void step(uint32_t cycles)
{
	now += cycles;
	consume();
	if (counting && (int32_t)(now - end_of_count) >= 0) {
		counting = false;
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
	CHECK(sim_masked == 3 && (int32_t)(a->switch_at - now) > 0);
	step(a->switch_at - now);
	struct armed result = {.status = *a->control};
	if (a->control == &CONTROL)
		CHECK(!((*a->usage | a->owner) & 1u << (a->row_end - 1)));
	*a->usage = a->owner;
	*a->control = 0;
	step(a->start_at + WAIT_DELAY - now);
	*a->control = a->run;
	result.start = now;
	if (a->control != &CONTROL || !a->run)
		return result;
	uint32_t count = a->run & ENGINE_COUNT_MAX;
	CHECK(transmitter == (count == 0));
	if (count) {
		uint32_t wait = (ENGINE_CLOCK - (uint32_t)((now - 0xfff00000u) % ENGINE_CLOCK)) % ENGINE_CLOCK;
		counting = true;
		end_of_count = now + wait + count * 6;
	} else {
		endless = true;
		started = now, consumed = 0, bank = 0, pending = reaction;
	}
	return result;
}

void arm_load(void)
{
	/* The copies overwrite the end of each bank. */
	for (unsigned b = 0; b < S3R_BANKS; b++)
		memset(radio_bank(b) + S3R_BANK_WORDS - ARM_CODE_WORDS, 0xff, ARM_CODE_WORDS * 4);
}

arm_function *arm_code(unsigned b)
{
	CHECK(b < S3R_BANKS);
	return arm_slot;
}

uint32_t arm_row(unsigned b)
{
	return b + 1;
}

void radio_transmitter_on(void)
{
	transmitter = true;
}

void radio_transmitter_off(void)
{
	CHECK(CONTROL == 0 && SIM_USAGE == (SIM_USAGE_OTHER | 1));
	endless = transmitter = false;
}

esp_err_t radio_open_tx(const struct s3r_tuning *t, unsigned step_number, int32_t *error_hz)
{
	(void)t, (void)step_number, (void)error_hz;
	radio_state = RADIO_TX;
	return ESP_OK;
}

static bool fill(void *arg, uint32_t unit, uint32_t *to, uint32_t first, uint32_t deadline)
{
	CHECK(arg == &samples && unit == asked++ && sim_masked == 0);
	CHECK(to == radio_bank(unit % S3R_BANKS) && first == (uint64_t)unit * samples % S3R_BANK_WORDS);
	CHECK((SIM_USAGE & 1u << unit % S3R_BANKS) == 0);
	if (endless) {
		CHECK((int32_t)(deadline - now) > (int32_t)(samples * 6 / 2));
		step(unit == late_unit ? late_cycles : fill_cycles);
	}
	if (unit >= units)
		return false;
	for (uint32_t i = 0; i < samples; i++)
		to[(first + i) % S3R_BANK_WORDS] = value((uint64_t)unit * samples + i);
	return true;
}

static struct s3r_tx_continuous_stats play(uint32_t count, uint32_t size, uint32_t late_at, uint32_t late)
{
	volatile uint32_t start = 0;
	const struct s3r_tx_continuous stream = {size, fill, &samples, &start};
	struct s3r_tx_continuous_stats stats;
	units = count, samples = size, late_unit = late_at, late_cycles = late;
	asked = wrong = zeros = consumed = 0;
	fill_cycles = size * 3;
	SIM_USAGE = SIM_USAGE_OTHER | 1;
	CHECK(s3r_tx_open(NULL, 0, NULL) == ESP_OK);
	CHECK(s3r_tx_run_continuous(&stream, &stats) == ESP_OK);
	CHECK(!transmitter && stats.units == count && SIM_USAGE == (SIM_USAGE_OTHER | 1));
	CHECK(count == 0 || start == started);
	/* The stream ends with its last sample and within a few more. */
	CHECK(consumed >= count * size && consumed <= count * size + (count ? 8 : 0));
	s3r_tx_close();
	return stats;
}

int main(void)
{
	const uint32_t never = UINT32_MAX;
	sim_memory();
	for (reaction = 0; reaction <= 40; reaction += 8) {
		const uint32_t sizes[] = {S3R_TX_UNIT_MIN, 10240, 12500, 12530, S3R_TX_UNIT_MAX};
		for (unsigned i = 0; i < 5; i++) {
			struct s3r_tx_continuous_stats s = play(200, sizes[i], never, 0);
			CHECK(wrong == 0 && s.late == 0);
		}
	}
	reaction = 2;
	/* Long enough for the counter to wrap. */
	play(60000, 12500, never, 0);
	CHECK(wrong == 0);
	for (uint32_t count = 0; count < 5; count++) {
		play(count, 12500, never, 0);
		CHECK(wrong == 0);
	}

	/* A change inside the window has no effect. A later one plays zeros and old samples until the change, and then the
	 * stream is in step again. */
	struct s3r_tx_continuous_stats s = play(100, 12500, 50, 75000 + 4500);
	CHECK(wrong == 0 && s.late == 0 && s.max_late > 4000);
	s = play(100, 12500, 50, 75000 + 5900);
	CHECK(wrong == 0 && s.late == 1);
	s = play(100, 12500, 50, 75000 + 12000);
	CHECK(s.late == 1 && wrong > 900 && wrong < 1100 && zeros == 256);

	struct s3r_tx_continuous bad = {12500, fill, &samples, NULL};
	CHECK(s3r_tx_run_continuous(&bad, NULL) == ESP_ERR_INVALID_STATE);
	CHECK(s3r_tx_open(NULL, 0, NULL) == ESP_OK);
	bad.unit_samples = S3R_TX_UNIT_MAX + 1;
	CHECK(s3r_tx_run_continuous(&bad, NULL) == ESP_ERR_INVALID_ARG);
	bad.unit_samples = S3R_TX_UNIT_MIN - 1;
	CHECK(s3r_tx_run_continuous(&bad, NULL) == ESP_ERR_INVALID_ARG);
	bad.unit_samples = 12500, bad.fill = NULL;
	CHECK(s3r_tx_run_continuous(&bad, NULL) == ESP_ERR_INVALID_ARG);
	CHECK(!transmitter);
	printf("tx continuous: every sample in order, late changes, stop\n");
	return 0;
}
