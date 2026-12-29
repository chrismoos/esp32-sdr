/* SPDX-License-Identifier: Apache-2.0 */
#ifndef BENCH_H_
#define BENCH_H_

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>

#include "esp_cpu.h"

extern uint32_t bench_overhead;
#define COST(var, call)                                                 \
	do {                                                            \
		uint32_t t0_ = esp_cpu_get_cycle_count();               \
		call;                                                   \
		var = esp_cpu_get_cycle_count() - t0_ - bench_overhead; \
	} while (0)

void bench_report(const char *name, uint32_t ticks, double per_second, int bad);
uint32_t bench_random(void);
void *bench_buffer(size_t bytes);
void bench_streams(void);

#endif
