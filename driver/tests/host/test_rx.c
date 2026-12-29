/* SPDX-License-Identifier: Apache-2.0 */
/* Runs rx.c against a model of the receive engine, the cycle timer and a consumer. */
#include "esp_cpu.h"
#include "esp_intr_alloc.h"
#include "sim.h"

#include <cycle_timer.h>

#define CONTROL REG32(0x60033d5c)
#define INDEX REG32(0x60033d60)
#define SOURCE REG32(0x60033d90)
#define SOURCE_BEFORE 0x1234u
#define CONTROL_VALUE 0x80034000u
#define READ_CYCLES 9
#define WRITE_DELAY_WORDS 6

static uint32_t now = 0xffff0000u; /* the counter wraps early in the test */
static uint32_t compare, usage_seen, bank, reaction;
static uint64_t written, start_time, elapsed;
static uint64_t switch_at_word;
static bool engine_runs, change_pending, installed, in_interrupt;
static void (*interrupt)(void *);
static uint32_t lap_words;

static volatile bool stop;
static uint32_t stop_after, stall_after, delay_unit, delay_cycles, hold_unit, units;
static uint64_t next_sample;

static uint32_t sample_word(uint64_t n)
{
	return (uint32_t)(n * 2654435761u) >> 12;
}

static void advance(uint32_t cycles)
{
	now += cycles;
	elapsed += cycles;
	if (!engine_runs && CONTROL == CONTROL_VALUE) {
		CHECK(SOURCE == 0x000c2040 && (SIM_USAGE & BANK_USAGE_MASK) == 1);
		engine_runs = true;
		start_time = elapsed - cycles;
		written = 0, bank = 0, change_pending = false, usage_seen = SIM_USAGE;
	}
	if (engine_runs && CONTROL == 0)
		engine_runs = false;
	if (!engine_runs)
		return;
	uint64_t taken = (elapsed - start_time) / 15;
	if (stall_after && taken > stall_after)
		taken = stall_after;
	INDEX = (uint32_t)(taken % lap_words);
	if (SIM_USAGE != usage_seen) {
		CHECK((SIM_USAGE & ~BANK_USAGE_MASK) == SIM_USAGE_OTHER);
		usage_seen = SIM_USAGE;
		change_pending = true;
		switch_at_word = taken + reaction;
	}
	while (written + WRITE_DELAY_WORDS < taken) {
		if (change_pending && written >= switch_at_word) {
			change_pending = false;
			bank = (uint32_t)__builtin_ctz(usage_seen & BANK_USAGE_MASK);
		}
		radio_bank(bank)[written % lap_words] = sample_word(written);
		written++;
	}
}

uint32_t esp_cpu_get_cycle_count(void)
{
	advance(READ_CYCLES);
	return now;
}

void timer_set(uint32_t cycle)
{
	compare = cycle;
}

uint32_t timed_write(uint32_t address, uint32_t value)
{
	/* The mode and the bank must be set before the run bit. */
	CHECK(CONTROL == (CONTROL_VALUE & ~ENGINE_RUN) && (SIM_USAGE & BANK_USAGE_MASK) == 1);
	uint32_t cycle = esp_cpu_get_cycle_count();
	REG32(address) = value;
	return cycle;
}

esp_err_t esp_intr_alloc(int source, int flags, void (*handler)(void *), void *arg, intr_handle_t *handle)
{
	(void)arg;
	CHECK(source == ETS_INTERNAL_TIMER1_INTR_SOURCE && flags == (ESP_INTR_FLAG_LEVEL3 | ESP_INTR_FLAG_IRAM));
	interrupt = handler;
	installed = true;
	*handle = &interrupt;
	return ESP_OK;
}

esp_err_t esp_intr_free(intr_handle_t handle)
{
	(void)handle;
	installed = false;
	return ESP_OK;
}

esp_err_t esp_intr_disable(intr_handle_t handle)
{
	return esp_intr_free(handle);
}

void vTaskNotifyGiveFromISR(TaskHandle_t task, BaseType_t *woken)
{
	(void)task, (void)woken;
	CHECK(in_interrupt);
	units++;
}

static void consume(void)
{
	const struct s3r_rx_unit *u;
	while ((u = s3r_rx_next()) && !(hold_unit && units >= hold_unit)) {
		CHECK(u->sample == next_sample && u->first == u->sample % S3R_BANK_WORDS);
		for (uint32_t i = 0; lap_words == S3R_BANK_WORDS && i < u->count; i++)
			CHECK(u->bank[(u->first + i) % S3R_BANK_WORDS] == sample_word(u->sample + i));
		next_sample += u->count;
		s3r_rx_release();
	}
}

/* One tick of 1 ms, with the timer interrupt at its cycle. */
void vTaskDelay(int ticks)
{
	uint64_t end = elapsed + (uint64_t)ticks * 240000;
	while (elapsed < end && installed) {
		uint32_t wait = compare - now;
		if (wait > end - elapsed && (int32_t)wait > 0) {
			advance((uint32_t)(end - elapsed));
			break;
		}
		if ((int32_t)wait > 0)
			advance(wait);
		advance(300);
		if (delay_unit && units >= delay_unit) {
			delay_unit = 0;
			for (uint32_t i = 0; i < delay_cycles; i += 100)
				advance(100);
		}
		in_interrupt = true;
		interrupt(NULL);
		in_interrupt = false;
		consume();
		if (units >= stop_after)
			stop = true;
	}
}

esp_err_t radio_open_rx(const struct s3r_tuning *t, unsigned gain, int32_t *error_hz)
{
	(void)t, (void)gain, (void)error_hz;
	radio_state = RADIO_RX;
	return ESP_OK;
}

static esp_err_t receive(struct s3r_rx_stats *stats)
{
	uint32_t start;
	const struct s3r_rx_stream stream = {.stop = &stop, .notify = &units, .start_cycle = &start, .stats = stats};
	stop = false;
	units = 0;
	next_sample = 0;
	SIM_USAGE = SIM_USAGE_OTHER | 2;
	SOURCE = SOURCE_BEFORE;
	CONTROL = 0;
	INDEX = 0;
	engine_runs = false;
	CHECK(s3r_rx_open(NULL, 0, NULL) == ESP_OK);
	esp_err_t err = s3r_rx_run(&stream);
	CHECK(CONTROL == 0 && SOURCE == SOURCE_BEFORE && SIM_USAGE == (SIM_USAGE_OTHER | 2) && !installed);
	CHECK(stats->units == units);
	s3r_rx_close();
	CHECK(radio_state == RADIO_IDLE);
	if (getenv("SIM_VERBOSE")) {
		const struct s3r_rx_error *e = s3r_rx_last_error();
		printf("result 0x%x units %u late %u seam %u error unit %u index %u end %u start %u\n", err, stats->units,
		       stats->max_late, stats->max_seam, e->unit, e->index, e->old_end, e->new_start);
	}
	return err;
}

static void defaults(void)
{
	lap_words = S3R_BANK_WORDS;
	reaction = 200;
	stop_after = 60;
	stall_after = delay_unit = delay_cycles = hold_unit = 0;
}

int main(void)
{
	struct s3r_rx_stats s;
	sim_memory();

	defaults();
	stop_after = 3000;
	CHECK(receive(&s) == ESP_OK && s.units >= 3000 && s.max_late < 8 && s.max_seam < 220);

	/* An interrupt that comes about 400 samples late must not cost a sample, for any reaction time. */
	for (uint32_t r = 0; r <= 440; r += 20) {
		defaults();
		reaction = r;
		delay_unit = 20;
		delay_cycles = 16 * 240 + 400 * 15;
		CHECK(receive(&s) == ESP_OK && s.max_late > 300);
	}
	defaults();
	delay_unit = 20;
	delay_cycles = 16 * 240 + 600 * 15;
	CHECK(receive(&s) == S3R_ERR_LATE && s3r_rx_last_error()->unit >= 20);
	defaults();
	delay_unit = 20;
	delay_cycles = 16384 * 15 + 3000;
	CHECK(receive(&s) != ESP_OK);

	defaults();
	hold_unit = 20;
	CHECK(receive(&s) == S3R_ERR_OVERRUN);
	defaults();
	stall_after = 200000;
	CHECK(receive(&s) == S3R_ERR_ENGINE);
	/* An engine that wraps one word early drifts from the cycle counter, which ends the run after about 64 laps. */
	defaults();
	lap_words = S3R_BANK_WORDS - 1;
	stop_after = 3000;
	CHECK(receive(&s) == S3R_ERR_ENGINE && s.units < 200);
	/* A reaction beyond the marked words is reported as a seam error. */
	defaults();
	reaction = 1100;
	CHECK(receive(&s) == S3R_ERR_SEAM && s3r_rx_last_error()->unit == 1);
	printf("rx: %u units joined, late, held, stalled and faulty runs reported\n", 3000);
	return 0;
}
