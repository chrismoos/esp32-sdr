/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

#include <stdint.h>
#include <string.h>
#include <sys/mman.h>

#include "check.h"
#include "radio.h"

#define SIM_PAGE 0x1000
#define SIM_USAGE REG32(BANK_USAGE_REG)
/* Bits outside the three banks, which the driver must preserve. */
#define SIM_USAGE_OTHER 0x18u

int sim_masked;
enum radio_state radio_state;

static void sim_map(uintptr_t address, size_t bytes)
{
	void *p = mmap((void *)address, bytes, PROT_READ | PROT_WRITE,
		       MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0);
	CHECK(p == (void *)address);
}

/* Maps the registers and the sample banks at their real addresses. */
static void sim_memory(void)
{
	sim_map(SAMPLE_BANK_START, SAMPLE_BANKS_END - SAMPLE_BANK_START);
	sim_map(0x60033000, SIM_PAGE);
	sim_map(BANK_USAGE_REG & ~(SIM_PAGE - 1), SIM_PAGE);
}

void radio_close(void)
{
	radio_state = RADIO_IDLE;
}
