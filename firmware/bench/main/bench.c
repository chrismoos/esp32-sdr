/* SPDX-License-Identifier: Apache-2.0 */
/* Checks the vector kernels against the C kernels and prints their cost as a share of one core. */
#include <stdio.h>
#include <string.h>

#include "bench.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_rom_crc.h"
#include "freertos/FreeRTOS.h"
#include "iqb_dsp.h"

#define TRIALS 20
#define CALIBRATION_LOOPS 100000

static uint32_t seed = 1;
uint32_t bench_overhead;
/* Counter ticks per instruction. 1 on the chip. The emulator's counter follows its instruction count at another ratio,
 * so there the results are instructions, without pipeline or memory stalls. */
static double ticks_each;

uint32_t bench_random(void)
{
	seed ^= seed << 13;
	seed ^= seed >> 17;
	seed ^= seed << 5;
	return seed;
}

static IRAM_ATTR void calibrate(void)
{
	uint32_t t0 = esp_cpu_get_cycle_count();

	bench_overhead = esp_cpu_get_cycle_count() - t0;
	t0 = esp_cpu_get_cycle_count();
	__asm__ volatile("loopnez %0, 1f\n .rept 16\n _nop\n .endr\n 1:\n" : : "a"(CALIBRATION_LOOPS));
	ticks_each = (double)(esp_cpu_get_cycle_count() - t0 - bench_overhead) / (16.0 * CALIBRATION_LOOPS);
}

void bench_report(const char *name, uint32_t ticks, double per_second, int bad)
{
	const double cycles = ticks / ticks_each;

	printf("%-22s %8.0f cycles, %5.1f %% of a core, %s\n", name, cycles, 100.0 * cycles * per_second / IQB_CPU_HZ,
	       bad ? "MISMATCH" : "bit-exact");
}

void *bench_buffer(size_t bytes)
{
	void *p = heap_caps_aligned_alloc(16, bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);

	configASSERT(p);
	memset(p, 0, bytes);
	return p;
}

static void noise(int16_t *x, size_t n, int peak)
{
	for (size_t k = 0; k < n; k++) x[k] = (int16_t)((int)(bench_random() % (2U * peak + 1U)) - peak);
}

static void bench_tx2(void)
{
	struct iqb_tx2_table *table = bench_buffer(sizeof(*table));
	struct iqb_tx2_rails *rails = bench_buffer(sizeof(*rails));
	uint32_t *a = bench_buffer(IQB_TX2_WORDS * 4), *b = bench_buffer(IQB_TX2_WORDS * 4), cost = 0;
	static struct iqb_tx2_plan plan;
	int bad = 0;

	iqb_tx2_design(table);
	for (int t = 0; t < TRIALS; t++) {
		struct iqb_tx2_tail ta, tb;

		noise(rails->i, 2 * IQB_TX2_HELD, t < 4 ? 32767 : 12000);
		iqb_tx2_plan(&plan, t & 1U);
		iqb_tx2_tail(&ta, rails, table, &plan.before);
		tb = ta;
		iqb_tx2_c(a, rails, plan.block, IQB_TX2_BLOCKS, &ta, table);
		COST(cost, iqb_tx2_pie(b, rails, plan.block, IQB_TX2_BLOCKS, &tb, table));
		bad += memcmp(a, b, IQB_TX2_WORDS * 4) != 0 || memcmp(&ta, &tb, sizeof(ta)) != 0;
	}
	bench_report("tx 1 to 40 MS/s", cost, 3200, bad);
	free(table);
	free(rails);
	free(a);
	free(b);
}

static void bench_fir(const char *name, const int16_t *table, uint32_t taps, uint32_t phases, double in_hz, double out_hz)
{
	enum { OUT = 64 };
	const uint64_t step = (uint64_t)(in_hz / out_hz * 4294967296.0);
	const size_t held = (size_t)(OUT * in_hz / out_hz) + taps + 32;
	int16_t *x = bench_buffer(2 * held * 2), *a = bench_buffer(4 * OUT), *b = bench_buffer(4 * OUT);
	uint32_t cost = 0;
	int bad = 0;

	for (int t = 0; t < TRIALS; t++) {
		struct iqb_fir_job ja = {.i = x, .q = x + held, .out_i = a, .out_q = a + OUT, .table = table, .nout = OUT,
					 .groups = taps / 8, .phases = phases, .pos = {bench_random() % 8, bench_random()},
					 .step = {(uint32_t)(step >> 32), (uint32_t)step + bench_random() % 65536}};
		struct iqb_fir_job jb = ja;

		if (t == 1) ja.pos.frac = jb.pos.frac = 0xffffffffU;
		noise(x, 2 * held, t < 4 ? 32767 : 9000);
		jb.out_i = b;
		jb.out_q = b + OUT;
		iqb_fir_c(&ja);
		COST(cost, iqb_fir_pie(&jb));
		bad += memcmp(a, b, 4 * OUT) != 0 || memcmp(&ja.pos, &jb.pos, sizeof(ja.pos)) != 0;
	}
	bench_report(name, cost, out_hz / OUT, bad);
	free(x);
	free(a);
	free(b);
}

static void bench_front_end(void)
{
	enum { WORDS = 512 };
	uint32_t *words = bench_buffer(WORDS * 4), cu = 0, c4 = 0, c6 = 0;
	int16_t *a = bench_buffer(4 * WORDS), *b = bench_buffer(4 * WORDS), *x = bench_buffer(2 * WORDS + 32);
	int16_t *mixer = bench_buffer(2 * IQB_RX_MIX_TABLE);
	uint32_t cm = 0, cd = 0;
	int bu = 0, b4 = 0, b6 = 0, bm = 0;

	for (int t = 0; t < TRIALS; t++) {
		for (size_t k = 0; k < WORDS; k++) words[k] = bench_random();
		iqb_unpack_c(words, a, a + WORDS, WORDS);
		COST(cu, iqb_unpack_pie(words, b, b + WORDS, WORDS));
		bu += memcmp(a, b, 4 * WORDS) != 0;
		noise(x, WORDS + 16, 4096);
		iqb_halve4_c(x, a, WORDS / 16);
		COST(c4, iqb_halve4_pie(x, b, WORDS / 16));
		b4 += memcmp(a, b, WORDS) != 0;
		noise(x, WORDS + 16, 32767);
		iqb_halve6_c(x, a, WORDS / 16);
		COST(c6, iqb_halve6_pie(x, b, WORDS / 16));
		b6 += memcmp(a, b, WORDS) != 0;
		COST(cd, iqb_mix_design(mixer, t - TRIALS / 2));
		noise(a, 2 * WORDS, 32767);
		memcpy(b, a, 4 * WORDS);
		iqb_mix_c(a, a + WORDS, mixer, WORDS / 8);
		COST(cm, iqb_mix_pie(b, b + WORDS, mixer, WORDS / 8));
		bm += memcmp(a, b, 4 * WORDS) != 0;
	}
	bench_report("rx unpack", cu, 16e6 / WORDS, bu);
	bench_report("rx 16 to 8 MS/s", c4, 2 * 16e6 / WORDS, b4);
	bench_report("rx 8 to 4 MS/s", c4, 2 * 8e6 / WORDS, b4);
	bench_report("rx mixer design", cd, 0, 0);
	bench_report("rx mixer at 4 MS/s", cm, 4e6 / WORDS, bm);
	bench_report("rx 4 to 2 MS/s", c6, 2 * 4e6 / WORDS, b6);
	free(words);
	free(mixer);
	free(a);
	free(b);
	free(x);
}

void app_main(void)
{
	static const uint32_t rates[] = IQB_WIRE_RATES;
	int16_t *table = bench_buffer(2 * IQB_FIR_TABLE(IQB_TX1_PHASES, IQB_TX1_TAPS));
	uint8_t *bytes = bench_buffer(1024);
	uint32_t cost;

	calibrate();
	printf("counter: %.4f ticks per instruction\n", ticks_each);
	bench_tx2();
	COST(cost, iqb_tx1_design(table));
	bench_report("tx filter design", cost, 0, 0);
	bench_fir("tx 500 kS/s to 1 MS/s", table, IQB_TX1_TAPS, IQB_TX1_PHASES, 500e3, 1e6);
	bench_front_end();
	for (size_t r = 0; r < IQB_WIRE_RATES_NUM; r++) {
		const struct iqb_rx2_size s = iqb_rx2_size(rates[r]);
		int16_t *rx = bench_buffer(2 * IQB_RX2_TABLE_MAX);
		char name[40];

		COST(cost, iqb_rx2_design(rx, rates[r]));
		bench_report("rx filter design", cost, 0, 0);
		snprintf(name, sizeof(name), "rx 2 MS/s to %lu kS/s", (unsigned long)rates[r] / 1000);
		bench_fir(name, rx, s.taps, s.phases, 2e6, rates[r]);
		free(rx);
	}
	COST(cost, esp_rom_crc32_le(0, bytes, 1024));
	bench_report("crc, 1 MB/s", cost, 1e6 / 1024, 0);
	bench_streams();
	printf("bench done\n");
}
