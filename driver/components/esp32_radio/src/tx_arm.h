/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

#include <stdint.h>

struct arming {
	volatile uint32_t *usage;
	volatile uint32_t *control;
	uint32_t owner;
	uint32_t run;
	uint32_t switch_at;
	uint32_t start_at;
	uint32_t row_end; /* address of the arming write in the copy that runs */
};

struct armed {
	uint32_t status; /* control register before the bank change */
	uint32_t start; /* cycle count at the arming write */
};

/* Words at the end of each bank that hold a copy of arm_slot. They cannot hold samples. */
#define ARM_CODE_WORDS 64

typedef struct armed arm_function(const struct arming *a);

/* Copies arm_slot into the banks, which the CPU must own. */
void arm_load(void);

/* The copy in a bank. A fetch waits when something else uses the same bank of RAM, so the timing is exact only in a bank
 * that is idle. While slot k is armed, bank (k + 1) % 3 is idle. */
arm_function *arm_code(unsigned bank);
/* The value of row_end for that copy. */
uint32_t arm_row(unsigned bank);

/* Waits until switch_at, gives the bank to the engine, and writes run to the control register a fixed number of cycles
 * after start_at. Interrupts must be masked. */
arm_function arm_slot;
