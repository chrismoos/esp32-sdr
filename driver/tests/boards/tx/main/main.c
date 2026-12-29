/* SPDX-License-Identifier: Apache-2.0 */
/* Transmit board: a tone in the slot layout of the modem. It radiates only during a command, and never above step 8 or
 * outside 1960 MHz +/- 1 MHz. */
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bench.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_private/regi2c_ctrl.h"
#include "radio.h"
#include "tx_arm.h"
#include "xtensa/xtruntime.h"

#define PROGRAM_LIMIT_SECONDS (55 * 60)
#define STREAM_LIMIT_SECONDS (31 * 60)
#define HOLD_LIMIT_SECONDS 30
#define STOP_MARGIN_SECONDS 5

#define BAND_CENTER_HZ 1960000000ll
#define BAND_HALF_HZ 1000000ll
#define STEP_LIMIT 8

#define SLOT_CYCLES 75000
#define SLOT_SAMPLES 12486
#define SLOTS_PER_SECOND (CPU_CYCLES_PER_US * 1000000 / SLOT_CYCLES)
/* The slot length is a whole number of tone periods, so the phase continues over the hole. */
#define TONE_PERIOD 100
#define TONE_HZ (40000000 / TONE_PERIOD)
#define TONE_AMPLITUDE 300

#define LATE_FIRST_SLOT 1000
#define LATE_EVERY 100
#define LATE_MASK_CYCLES (SLOT_CYCLES / 2 * 3)

#define RUN_PRIORITY 20
#define STACK_BYTES 4096

struct job {
	struct s3r_tx_stream stream;
	uint32_t slots;
	bool make_late;
	bool gap; /* asks for silent slots */
	esp_err_t result;
	struct s3r_tx_stats stats;
	TaskHandle_t owner;
};

static DRAM_ATTR uint32_t tone[TONE_PERIOD];

static void IRAM_ATTR fill(uint32_t *bank)
{
	for (uint32_t i = 0; i < SLOT_SAMPLES; i += TONE_PERIOD) {
		uint32_t n = SLOT_SAMPLES - i < TONE_PERIOD ? SLOT_SAMPLES - i : TONE_PERIOD;
		for (uint32_t k = 0; k < n; k++)
			bank[i + k] = tone[k];
	}
}

static enum s3r_tx_action IRAM_ATTR slot_callback(void *arg, uint32_t slot, uint32_t deadline)
{
	struct job *job = arg;
	(void)deadline;
	fill(s3r_tx_bank((slot + 2) % S3R_BANKS));
	if (job->make_late && slot >= LATE_FIRST_SLOT && slot % LATE_EVERY == 0) {
		uint32_t begin = esp_cpu_get_cycle_count();
		while (esp_cpu_get_cycle_count() - begin < LATE_MASK_CYCLES) {
		}
	}
	if (slot + 1 >= job->slots)
		return S3R_TX_STOP;
	return job->gap && (slot & 1) ? S3R_TX_SILENT : S3R_TX_PLAY;
}

static void run_task(void *arg)
{
	struct job *job = arg;
	fill(s3r_tx_bank(0));
	fill(s3r_tx_bank(1));
	job->result = s3r_tx_run(&job->stream, &job->stats);
	xTaskNotifyGive(job->owner);
	vTaskDelete(NULL);
}

static esp_err_t run(struct job *job)
{
	job->owner = xTaskGetCurrentTaskHandle();
	job->stream.callback = slot_callback;
	job->stream.arg = job;
	if (xTaskCreatePinnedToCore(run_task, "transmit", STACK_BYTES, job, RUN_PRIORITY, NULL, BENCH_RADIO_CORE) !=
	    pdPASS)
		return ESP_ERR_NO_MEM;
	ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
	return job->result;
}

static esp_err_t open_checked(int64_t hz, unsigned step)
{
	int64_t offset = hz - BAND_CENTER_HZ;
	if (step > STEP_LIMIT || offset < -BAND_HALF_HZ || offset + TONE_HZ > BAND_HALF_HZ)
		return ESP_ERR_INVALID_ARG;
	const struct s3r_tuning tuning = {.hz = (uint64_t)hz};
	int32_t error_hz = 0;
	esp_err_t err = s3r_tx_open(&tuning, step, &error_hz);
	printf("OPEN result 0x%x error_hz %" PRId32 " tone_hz %d vco %u\n", err, error_hz, TONE_HZ, radio_pll_status.vco);
	fflush(stdout);
	return err;
}

static bool stats_exact(const struct s3r_tx_stats *s)
{
	return s->start_error_min == 0 && s->start_error_max == 0 && s->shifted == 0 && s->unfinished == 0;
}

static const char *command_play(const char *mode, int64_t hz, unsigned step, uint32_t seconds)
{
	if (seconds == 0 || seconds > STREAM_LIMIT_SECONDS || open_checked(hz, step) != ESP_OK)
		return "FAIL";
	static struct job job;
	memset(&job, 0, sizeof(job));
	job.stream.samples = SLOT_SAMPLES;
	job.stream.slot_cycles = SLOT_CYCLES;
	job.slots = seconds * SLOTS_PER_SECOND;
	job.make_late = !strcmp(mode, "late");
	job.gap = !strcmp(mode, "silent");

	bench_guard_begin(seconds + STOP_MARGIN_SECONDS);
	bench_load_start(BENCH_OTHER_CORE);
	esp_err_t err = run(&job);
	s3r_tx_close();
	bench_load_stop();
	bench_guard_end();

	const struct s3r_tx_stats *s = &job.stats;
	printf("SLOTS result 0x%x planned %" PRIu32 " played %" PRIu32 " silent %" PRIu32 " late %" PRIu32
	       " unfinished %" PRIu32 " shifted %" PRIu32 " start_error %" PRId32 " %" PRId32 "\n",
	       err, job.slots, s->played, s->silent, s->late, s->unfinished, s->shifted, s->start_error_min, s->start_error_max);
	bool counts = s->played + s->silent + s->late == job.slots;
	bool expected = job.make_late ? s->late > 0 : s->late == 0;
	if (job.gap)
		expected = expected && s->silent > 0;
	return err == ESP_OK && counts && expected && stats_exact(s) ? "PASS" : "FAIL";
}

#define ANALOG_FIRST_BLOCK 0x60
#define ANALOG_LAST_BLOCK 0x6d
#define ANALOG_HOSTS 2
#define ANALOG_REGS 32
#define FRONT_END_START 0x60006000
#define FRONT_END_BYTES 0x400
#define WORDS_PER_LINE 8

uint8_t rom_chip_i2c_readReg(uint8_t block, uint8_t host, uint8_t reg);

/* Prints the analog registers and the digital front end after an open, with the transmitter off. */
static const char *command_regs(int64_t hz, unsigned step)
{
	if (open_checked(hz, step) != ESP_OK)
		return "FAIL";
	for (int host = 0; host < ANALOG_HOSTS; host++) {
		for (int block = ANALOG_FIRST_BLOCK; block <= ANALOG_LAST_BLOCK; block++) {
			printf("REGS analog %02x/%d", block, host);
			for (int reg = 0; reg < ANALOG_REGS; reg++) {
				regi2c_enter_critical();
				uint8_t value = rom_chip_i2c_readReg(block, host, reg);
				regi2c_exit_critical();
				printf(" %02x", value);
			}
			printf("\n");
		}
	}
	for (uint32_t a = FRONT_END_START; a < FRONT_END_START + FRONT_END_BYTES; a += WORDS_PER_LINE * 4) {
		printf("REGS front %08" PRIx32, a);
		for (int i = 0; i < WORDS_PER_LINE; i++)
			printf(" %08" PRIx32, REG32(a + i * 4));
		printf("\n");
	}
	s3r_tx_close();
	return "PASS";
}

#define STARTS_LIMIT 500
#define STARTS_SLOTS 8

/* Many very short streams at step 0, to find a start that fails. */
static const char *command_starts(uint32_t count)
{
	static struct job job;
	uint32_t failed = 0, shifted = 0;
	if (count > STARTS_LIMIT || open_checked(BAND_CENTER_HZ, 0) != ESP_OK)
		return "FAIL";
	bench_load_start(BENCH_OTHER_CORE);
	for (uint32_t i = 0; i < count; i++) {
		memset(&job, 0, sizeof(job));
		job.stream.samples = SLOT_SAMPLES;
		job.stream.slot_cycles = SLOT_CYCLES;
		job.slots = STARTS_SLOTS;
		failed += run(&job) != ESP_OK;
		shifted += job.stats.shifted;
		if (job.stats.shifted)
			printf("START %" PRIu32 " shifted %" PRIu32 " error %" PRId32 " %" PRId32 "\n", i, job.stats.shifted,
			       job.stats.start_error_min, job.stats.start_error_max);
	}
	s3r_tx_close();
	bench_load_stop();
	printf("STARTS count %" PRIu32 " failed %" PRIu32 " shifted %" PRIu32 "\n", count, failed, shifted);
	return failed ? "FAIL" : "PASS";
}

/* Leaves the radio in a state in which no carrier is allowed, so that the receive board can look. */
static const char *command_quiet(const char *mode, int64_t hz, unsigned step, uint32_t seconds)
{
	if (seconds > HOLD_LIMIT_SECONDS || open_checked(hz, step) != ESP_OK)
		return "FAIL";
	bool ok = true;
	if (!strcmp(mode, "error")) {
		static struct job job;
		memset(&job, 0, sizeof(job));
		job.stream.samples = SLOT_SAMPLES;
		job.stream.slot_cycles = SLOT_CYCLES + 1;
		ok = run(&job) == ESP_ERR_INVALID_ARG;
	} else if (!strcmp(mode, "stopped") || !strcmp(mode, "closed")) {
		static struct job job;
		memset(&job, 0, sizeof(job));
		job.stream.samples = SLOT_SAMPLES;
		job.stream.slot_cycles = SLOT_CYCLES;
		job.slots = SLOTS_PER_SECOND / 10;
		ok = run(&job) == ESP_OK;
		if (!strcmp(mode, "closed"))
			s3r_tx_close();
	}
	printf("QUIET %s\n", mode);
	fflush(stdout);
	vTaskDelay(pdMS_TO_TICKS(seconds * 1000));
	s3r_tx_close();
	return ok ? "PASS" : "FAIL";
}

/* A tone without holes. The unit is no whole number of tone periods, so every wrong bank change shows in the phase. */
#define UNIT_SAMPLES 12530
#define UNIT_CYCLES (UNIT_SAMPLES * S3R_TX_CYCLES_PER_SAMPLE)

struct continuous_job {
	struct s3r_tx_continuous stream;
	uint32_t units;
	int32_t least_spare; /* cycles from the end of the fill to its deadline */
	esp_err_t result;
	struct s3r_tx_continuous_stats stats;
	TaskHandle_t owner;
};

static bool IRAM_ATTR unit_callback(void *arg, uint32_t unit, uint32_t *bank, uint32_t first, uint32_t deadline)
{
	struct continuous_job *job = arg;
	if (unit >= job->units)
		return false;
	uint32_t phase = (uint32_t)((uint64_t)unit * UNIT_SAMPLES % TONE_PERIOD);
	uint32_t at = first;
	for (uint32_t left = UNIT_SAMPLES; left;) {
		uint32_t count = TONE_PERIOD - phase;
		count = count < left ? count : left;
		count = count < S3R_BANK_WORDS - at ? count : S3R_BANK_WORDS - at;
		memcpy(bank + at, tone + phase, count * sizeof(uint32_t));
		at = (at + count) % S3R_BANK_WORDS;
		phase = (phase + count) % TONE_PERIOD;
		left -= count;
	}
	int32_t spare = (int32_t)(deadline - esp_cpu_get_cycle_count());
	if (unit >= S3R_BANKS - 1 && spare < job->least_spare)
		job->least_spare = spare;
	return true;
}

static void continuous_task(void *arg)
{
	struct continuous_job *job = arg;
	job->result = s3r_tx_run_continuous(&job->stream, &job->stats);
	xTaskNotifyGive(job->owner);
	vTaskDelete(NULL);
}

static const char *command_continuous(int64_t hz, unsigned step, uint32_t seconds)
{
	if (seconds == 0 || seconds > STREAM_LIMIT_SECONDS || open_checked(hz, step) != ESP_OK)
		return "FAIL";
	static struct continuous_job job;
	job = (struct continuous_job){.stream = {.unit_samples = UNIT_SAMPLES, .fill = unit_callback, .arg = &job},
				      .units = (uint64_t)seconds * CPU_CYCLES_PER_US * 1000000 / UNIT_CYCLES,
				      .least_spare = INT32_MAX,
				      .result = ESP_ERR_NO_MEM,
				      .owner = xTaskGetCurrentTaskHandle()};
	bench_guard_begin(seconds + STOP_MARGIN_SECONDS);
	bench_load_start(BENCH_OTHER_CORE);
	if (xTaskCreatePinnedToCore(continuous_task, "transmit", STACK_BYTES, &job, RUN_PRIORITY, NULL,
				    BENCH_RADIO_CORE) == pdPASS)
		ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
	s3r_tx_close();
	bench_load_stop();
	bench_guard_end();
	printf("CONTINUOUS result 0x%x planned %" PRIu32 " units %" PRIu32 " late %" PRIu32 " max_late_cycles %" PRIu32
	       " least_spare_cycles %" PRId32 "\n", job.result, job.units, job.stats.units, job.stats.late,
	       job.stats.max_late, job.least_spare);
	return job.result == ESP_OK && job.stats.units == job.units && job.stats.late == 0 ? "PASS" : "FAIL";
}

#define WAIT_LEADS 64
#define WAIT_ROUNDS 8000
#define WAIT_BINS 32
#define WAIT_SWITCH_LEAD 72
#define WAIT_BANK 1

/* Counts the delays of the exact wait on words in RAM. */
static void IRAM_ATTR NOINLINE_ATTR wait_measure(uint32_t bins[WAIT_BINS])
{
	uint32_t words[2] = {0, 0};
	arm_function *arm = arm_code(WAIT_BANK);
	for (uint32_t round = 0; round < WAIT_ROUNDS; round++) {
		for (uint32_t lead = 0; lead < WAIT_LEADS; lead++) {
			unsigned level = XTOS_SET_INTLEVEL(3);
			uint32_t start = esp_cpu_get_cycle_count() + 1000 + lead;
			struct arming a = {&words[0], &words[1], 0, 0, start - WAIT_SWITCH_LEAD, start, arm_row(WAIT_BANK)};
			int32_t delay = (int32_t)(arm(&a).start - start);
			XTOS_RESTORE_INTLEVEL(level);
			bins[delay < 0 ? 0 : delay >= WAIT_BINS ? WAIT_BINS - 1 : delay]++;
		}
	}
}

struct wait_job {
	uint32_t bins[WAIT_BINS];
	TaskHandle_t owner;
};

static void wait_task(void *arg)
{
	struct wait_job *job = arg;
	wait_measure(job->bins);
	xTaskNotifyGive(job->owner);
	vTaskDelete(NULL);
}

static const char *command_wait(bool load)
{
	static struct wait_job job;
	memset(&job, 0, sizeof(job));
	job.owner = xTaskGetCurrentTaskHandle();
	arm_load();
	if (load)
		bench_load_start(BENCH_OTHER_CORE);
	xTaskCreatePinnedToCore(wait_task, "wait", STACK_BYTES, &job, RUN_PRIORITY, NULL, BENCH_RADIO_CORE);
	ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
	if (load)
		bench_load_stop();
	int used = 0;
	for (int bin = 0; bin < WAIT_BINS; bin++) {
		if (job.bins[bin]) {
			used++;
			printf("WAIT delay %d count %" PRIu32 "\n", bin, job.bins[bin]);
		}
	}
	return used == 1 ? "PASS" : "FAIL";
}

void app_main(void)
{
	char line[BENCH_LINE_BYTES];
	char *args[BENCH_MAX_ARGS];

	for (int i = 0; i < TONE_PERIOD; i++) {
		float phase = 2.0f * (float)M_PI * (float)i / TONE_PERIOD;
		tone[i] = s3r_tx_word((int)lrintf(TONE_AMPLITUDE * cosf(phase)),
				      (int)lrintf(TONE_AMPLITUDE * sinf(phase)));
	}
	ESP_ERROR_CHECK(s3r_init());
	bench_start("tx", PROGRAM_LIMIT_SECONDS);
	for (;;) {
		int n = bench_read(line, args);
		if (n == 0)
			continue;
		const char *result = "UNKNOWN";
		if (n == 5 && !strcmp(args[0], "play"))
			result = command_play(args[1], strtoll(args[2], NULL, 10), strtoul(args[3], NULL, 10),
					      strtoul(args[4], NULL, 10));
		else if (n == 5 && !strcmp(args[0], "quiet"))
			result = command_quiet(args[1], strtoll(args[2], NULL, 10), strtoul(args[3], NULL, 10),
					       strtoul(args[4], NULL, 10));
		else if (n == 4 && !strcmp(args[0], "continuous"))
			result = command_continuous(strtoll(args[1], NULL, 10), strtoul(args[2], NULL, 10),
						    strtoul(args[3], NULL, 10));
		else if (n == 3 && !strcmp(args[0], "cap")) {
			radio_tx_cap.fixed = strcmp(args[1], "calibrated") != 0;
			radio_tx_cap.first = strtoul(args[1], NULL, 0) & 0x0f;
			radio_tx_cap.second = strtoul(args[2], NULL, 0) & 0x7f;
			result = "PASS";
		} else if (n == 3 && !strcmp(args[0], "bus")) {
			radio_tx_bus.first = strtoul(args[1], NULL, 10);
			radio_tx_bus.second = strtoul(args[2], NULL, 10);
			result = "PASS";
		} else if (n == 3 && !strcmp(args[0], "regs")) {
			result = command_regs(strtoll(args[1], NULL, 10), strtoul(args[2], NULL, 10));
		} else if (n == 2 && !strcmp(args[0], "starts")) {
			result = command_starts(strtoul(args[1], NULL, 10));
		} else if (n == 2 && !strcmp(args[0], "wait")) {
			result = command_wait(!strcmp(args[1], "load"));
		} else if (n == 2 && !strcmp(args[0], "direct")) {
			radio_pll_direct = strtoul(args[1], NULL, 10);
			result = "PASS";
		}
		printf("DONE %s %s\n", args[0], result);
		fflush(stdout);
	}
}
