/* SPDX-License-Identifier: Apache-2.0 */
/* Receive board: PLL check, sample capture and the long receive test. This program never transmits. */
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bench.h"
#include "esp_attr.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "radio.h"

#define PROGRAM_LIMIT_SECONDS (55 * 60)
#define SOAK_LIMIT_SECONDS (31 * 60)
#define STOP_MARGIN_SECONDS 5

#define CAPTURE_WORDS 8192
#define CAPTURE_SKIP_UNITS 4
#define WORDS_PER_LINE 64
#define SAMPLE_UNUSED_BITS 0xfff00000u

#define PLL_MIN_MHZ 1845
#define PLL_MAX_MHZ 2780
#define PLL_FRACTIONS 3
#define PLL_FRACTION_HZ 333457
#define PLL_CRYSTAL_PPB 7300

#define RUN_PRIORITY 20
#define CONSUMER_PRIORITY 10
#define STACK_BYTES 4096

/* The plain capture runs the engine in one bank for a little more than one lap. */
#define PLAIN_CONTROL REG32(0x60033d5c)
#define PLAIN_SOURCE REG32(0x60033d90)
#define PLAIN_SOURCE_RECEIVER 0x000c2040
#define PLAIN_US 1100

enum capture_mode {
	CAPTURE_UNIT, /* from the start of a unit */
	CAPTURE_SEAM, /* centered on a bank change */
	CAPTURE_PLAIN, /* one bank, without the driver's stream */
};

static uint32_t capture[CAPTURE_WORDS];
static volatile bool stop;
static volatile bool run_done;
static esp_err_t run_result;
static struct s3r_rx_stats run_stats;
static TaskHandle_t consumer;

static void run_task(void *arg)
{
	(void)arg;
	const struct s3r_rx_stream stream = {.stop = &stop, .notify = consumer, .stats = &run_stats};
	run_result = s3r_rx_run(&stream);
	run_done = true;
	xTaskNotifyGive(consumer);
	vTaskDelete(NULL);
}

static bool run_begin(void)
{
	stop = false;
	run_done = false;
	consumer = xTaskGetCurrentTaskHandle();
	ulTaskNotifyTake(pdTRUE, 0);
	return xTaskCreatePinnedToCore(run_task, "receive", STACK_BYTES, NULL, RUN_PRIORITY, NULL, BENCH_RADIO_CORE) ==
	       pdPASS;
}

static void run_end(void)
{
	stop = true;
	while (!run_done)
		vTaskDelay(1);
}

static void print_error(void)
{
	const struct s3r_rx_error *e = s3r_rx_last_error();
	printf("ERROR code 0x%x unit %" PRIu32 " index %" PRIu32 " old_end %" PRIu32 " new_start %" PRIu32 "\n", e->code,
	       e->unit, e->index, e->old_end, e->new_start);
	for (int i = 0; i < S3R_RX_ERROR_WORDS; i++)
		printf("ERROR word %d old %08" PRIx32 " new %08" PRIx32 "\n", i, e->old_words[i], e->new_words[i]);
}

static void capture_plain(void)
{
	const uint32_t saved = REG32(BANK_USAGE_REG);
	const uint32_t mode = ENGINE_CIRCULAR | ENGINE_16_MSPS;
	PLAIN_CONTROL = 0;
	PLAIN_SOURCE = PLAIN_SOURCE_RECEIVER;
	PLAIN_CONTROL = mode;
	REG32(BANK_USAGE_REG) = (saved & ~BANK_USAGE_MASK) | 1;
	PLAIN_CONTROL = mode | ENGINE_RUN;
	esp_rom_delay_us(PLAIN_US);
	PLAIN_CONTROL = 0;
	REG32(BANK_USAGE_REG) = saved;
	/* The newest words are at the start of the bank, so the second half is one piece. */
	memcpy(capture, radio_bank(0) + S3R_BANK_WORDS - CAPTURE_WORDS, sizeof(capture));
}

/* Copies from one unit, or from the end of one unit and the start of the next. Returns true when the capture is full. */
static bool capture_unit(const struct s3r_rx_unit *u, enum capture_mode mode, bool *half)
{
	uint32_t count = mode == CAPTURE_SEAM ? CAPTURE_WORDS / 2 : CAPTURE_WORDS;
	uint32_t skip = mode == CAPTURE_SEAM && !*half ? u->count - count : 0;
	uint32_t *to = capture + (*half ? count : 0);
	for (uint32_t i = 0; i < count; i++)
		to[i] = u->bank[(u->first + skip + i) % S3R_BANK_WORDS];
	if (mode == CAPTURE_SEAM && !*half) {
		*half = true;
		return false;
	}
	return true;
}

static const char *command_capture(uint64_t hz, unsigned gain, enum capture_mode mode)
{
	const struct s3r_tuning tuning = {.hz = hz};
	int32_t error_hz;
	esp_err_t err = s3r_rx_open(&tuning, gain, &error_hz);
	if (err != ESP_OK) {
		printf("open 0x%x vco %u\n", err, radio_pll_status.vco);
		return "FAIL";
	}
	bool filled = mode == CAPTURE_PLAIN, half = false;
	if (filled)
		capture_plain();
	bool started = !filled && run_begin();
	for (unsigned units = 0; started && !filled && !run_done;) {
		ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
		const struct s3r_rx_unit *u;
		while (!filled && (u = s3r_rx_next())) {
			if (units++ >= CAPTURE_SKIP_UNITS)
				filled = capture_unit(u, mode, &half);
			s3r_rx_release();
		}
	}
	if (started)
		run_end();
	s3r_rx_close();
	if (!filled) {
		print_error();
		return "FAIL";
	}
	uint32_t unused = 0;
	for (unsigned i = 0; i < CAPTURE_WORDS; i++)
		unused |= capture[i] & SAMPLE_UNUSED_BITS;
	printf("CAPTURE words %d error_hz %" PRId32 " unused %08" PRIx32 "\n", CAPTURE_WORDS, error_hz, unused);
	for (unsigned i = 0; i < CAPTURE_WORDS; i += WORDS_PER_LINE) {
		printf("W ");
		for (unsigned k = 0; k < WORDS_PER_LINE; k++)
			printf("%05" PRIx32, capture[i + k] & ~SAMPLE_UNUSED_BITS);
		printf("\n");
	}
	return "PASS";
}

static const char *command_soak(uint32_t seconds, uint64_t hz, unsigned gain)
{
	const struct s3r_tuning tuning = {.hz = hz};
	int32_t error_hz;
	if (seconds > SOAK_LIMIT_SECONDS || s3r_rx_open(&tuning, gain, &error_hz) != ESP_OK)
		return "FAIL";
	bench_load_start(BENCH_OTHER_CORE);
	bench_load_start(BENCH_RADIO_CORE);
	bench_guard_begin(seconds + STOP_MARGIN_SECONDS);

	int64_t begin = esp_timer_get_time();
	int64_t end = begin + (int64_t)seconds * 1000000;
	uint64_t next_sample = 0;
	uint32_t order_errors = 0, sum = 0;
	bool started = run_begin();
	while (started && !run_done && esp_timer_get_time() < end) {
		ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
		const struct s3r_rx_unit *u;
		while ((u = s3r_rx_next())) {
			if (u->sample != next_sample || u->first != u->sample % S3R_BANK_WORDS)
				order_errors++;
			next_sample = u->sample + u->count;
			/* Reading every word is the memory load of a real consumer. */
			for (uint32_t i = 0; i < u->count; i++)
				sum += u->bank[(u->first + i) % S3R_BANK_WORDS];
			s3r_rx_release();
		}
	}
	int64_t elapsed = esp_timer_get_time() - begin;
	if (started)
		run_end();
	s3r_rx_close();
	bench_guard_end();
	bench_load_stop();

	uint64_t cycles = (uint64_t)run_stats.units * 10240 * S3R_RX_CYCLES_PER_SAMPLE;
	printf("SOAK result 0x%x seconds %" PRId64 " units %" PRIu32 " order_errors %" PRIu32 " max_late %" PRIu32
	       " max_seam %" PRIu32 " load_permille %" PRIu64 " sum %" PRIu32 "\n",
	       run_result, elapsed / 1000000, run_stats.units, order_errors, run_stats.max_late, run_stats.max_seam,
	       cycles ? run_stats.busy_cycles * 1000 / cycles : 0, sum);
	bool pass = started && run_result == ESP_OK && order_errors == 0 && elapsed >= (int64_t)seconds * 1000000;
	if (!pass)
		print_error();
	return pass ? "PASS" : "FAIL";
}

/* Compares the planned words with the PLL registers after the vendor call and after the direct write. */
static const char *command_pll(void)
{
	unsigned count = 0, vendor_bad = 0, final_bad = 0, unlocked = 0, other = 0;
	for (unsigned direct = 0; direct <= 1; direct++) {
		radio_pll_direct = direct;
		for (uint64_t mhz = PLL_MIN_MHZ; mhz <= PLL_MAX_MHZ; mhz++) {
			for (unsigned f = 0; f < PLL_FRACTIONS; f++) {
				const struct s3r_tuning t = {.hz = mhz * 1000000 + f * PLL_FRACTION_HZ,
							     .crystal_ppb = f == 2 ? PLL_CRYSTAL_PPB : 0};
				struct plan p;
				if (!plan_make(t.hz, t.crystal_ppb, direct, &p))
					continue;
				esp_err_t err = s3r_rx_open(&t, 0, NULL);
				s3r_rx_close();
				count++;
				vendor_bad += radio_pll_status.vendor_word != p.vendor_word;
				final_bad += radio_pll_status.word != p.word;
				unlocked += err == S3R_ERR_PLL_RANGE;
				other += err != ESP_OK && err != S3R_ERR_PLL_RANGE;
				if (err != ESP_OK || radio_pll_status.vendor_word != p.vendor_word)
					printf("PLL hz %" PRIu64 " err 0x%x vendor %06" PRIx32 " planned %06" PRIx32
					       " final %06" PRIx32 " planned %06" PRIx32 " vco %u\n",
					       t.hz, err, radio_pll_status.vendor_word, p.vendor_word,
					       radio_pll_status.word, p.word, radio_pll_status.vco);
			}
		}
	}
	radio_pll_direct = true;
	printf("PLL count %u vendor_bad %u final_bad %u unlocked %u other %u\n", count, vendor_bad, final_bad, unlocked,
	       other);
	return count && !vendor_bad && !final_bad && !unlocked && !other ? "PASS" : "FAIL";
}

void app_main(void)
{
	char line[BENCH_LINE_BYTES];
	char *args[BENCH_MAX_ARGS];

	vTaskPrioritySet(NULL, CONSUMER_PRIORITY);
	ESP_ERROR_CHECK(s3r_init());
	bench_start("rx", PROGRAM_LIMIT_SECONDS);
	for (;;) {
		int n = bench_read(line, args);
		if (n == 0)
			continue;
		const char *result = "UNKNOWN";
		if (n == 3 && !strcmp(args[0], "capture"))
			result = command_capture(strtoull(args[1], NULL, 10), strtoul(args[2], NULL, 10), CAPTURE_UNIT);
		else if (n == 3 && !strcmp(args[0], "seam"))
			result = command_capture(strtoull(args[1], NULL, 10), strtoul(args[2], NULL, 10), CAPTURE_SEAM);
		else if (n == 3 && !strcmp(args[0], "plain"))
			result = command_capture(strtoull(args[1], NULL, 10), strtoul(args[2], NULL, 10), CAPTURE_PLAIN);
		else if (n == 4 && !strcmp(args[0], "soak"))
			result = command_soak(strtoul(args[1], NULL, 10), strtoull(args[2], NULL, 10),
					      strtoul(args[3], NULL, 10));
		else if (n == 1 && !strcmp(args[0], "pll"))
			result = command_pll();
		else if (n == 1 && !strcmp(args[0], "gain")) {
			printf("GAIN max %u\n", s3r_rx_max_gain());
			result = "PASS";
		}
		printf("DONE %s %s\n", args[0], result);
		fflush(stdout);
	}
}
