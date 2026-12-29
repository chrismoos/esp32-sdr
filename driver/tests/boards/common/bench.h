/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define BENCH_LINE_BYTES 128
#define BENCH_MAX_ARGS 8
#define BENCH_RADIO_CORE 1
#define BENCH_OTHER_CORE 0

/* Starts the console and the time limit of the whole program. The board restarts when the limit passes, which turns the
 * radio off. A started program never transmits without a command. */
void bench_start(const char *name, uint32_t limit_seconds);

/* Reads one command and splits it. Returns the number of words. */
int bench_read(char line[BENCH_LINE_BYTES], char *args[BENCH_MAX_ARGS]);

/* Restarts the board when bench_guard_end does not come in time. */
void bench_guard_begin(uint32_t seconds);
void bench_guard_end(void);

/* Keeps a core busy with memory, flash code and short critical sections until bench_load_stop. */
void bench_load_start(int core);
void bench_load_stop(void);
