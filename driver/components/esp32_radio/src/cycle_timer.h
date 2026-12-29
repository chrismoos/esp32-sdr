/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

#include <stdint.h>

/* CPU timer 1 interrupts at level 3 when the cycle counter reaches this value. The write also clears the interrupt. */
static inline __attribute__((always_inline)) void timer_set(uint32_t cycle)
{
	__asm__ volatile("wsr.ccompare1 %0\n\tesync" : : "r"(cycle));
}

/* Returns the cycle count directly before the write. Earlier writes finish first, so the distance is fixed. */
static inline __attribute__((always_inline)) uint32_t timed_write(uint32_t address, uint32_t value)
{
	uint32_t cycle;
	__asm__ volatile("memw\n\trsr.ccount %0\n\ts32i %1, %2, 0\n\tmemw"
			 : "=&r"(cycle) : "r"(value), "r"(address) : "memory");
	return cycle;
}
