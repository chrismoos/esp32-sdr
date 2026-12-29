/* SPDX-License-Identifier: Apache-2.0 */
#include "tx_arm.h"

#include "esp_attr.h"
#include "radio.h"
#include "xtensa/xtruntime.h"

#define EXACT_WAIT_MAX 32
/* The second loop ends this long before start_at, so that few instruction fetches follow the last counter read. */
#define EXACT_WAIT_LEAD 16
/* The cycle count is read one cycle after the arming write. */
#define READ_AFTER_WRITE 1

#define STRINGIFY_(x) #x
#define STRINGIFY(x) STRINGIFY_(x)

extern const char arm_row_end[];

static uint32_t IRAM_ATTR copy_start(unsigned bank)
{
	return (uint32_t)(radio_bank(bank) + S3R_BANK_WORDS - ARM_CODE_WORDS) + (uint32_t)arm_slot % sizeof(uint32_t);
}

void arm_load(void)
{
	const uint32_t *from = (const uint32_t *)((uint32_t)arm_slot & ~(sizeof(uint32_t) - 1));
	for (unsigned bank = 0; bank < S3R_BANKS; bank++) {
		volatile uint32_t *to = radio_bank(bank) + S3R_BANK_WORDS - ARM_CODE_WORDS;
		for (unsigned i = 0; i < ARM_CODE_WORDS; i++)
			to[i] = from[i];
	}
	__asm__ volatile("memw\n\tisync");
}

arm_function *IRAM_ATTR arm_code(unsigned bank)
{
	return (arm_function *)(copy_start(bank) + SOC_DIRAM_IRAM_LOW - SOC_DIRAM_DRAM_LOW);
}

uint32_t IRAM_ATTR arm_row(unsigned bank)
{
	return (uint32_t)arm_code(bank) + (uint32_t)arm_row_end - (uint32_t)arm_slot;
}

/* This function must not contain literals or absolute addresses, because copies of it run. After the second loop the only
 * jump goes into the row of one-cycle instructions, so every slot takes the same path. */
struct armed IRAM_ATTR __attribute__((noinline, noclone)) arm_slot(const struct arming *a)
{
	uint32_t status, time, target;
	__asm__ volatile(
		"	mov	%[target], %[row_end]\n"
		".Lwait%=:\n"
		"	rsr.ccount	%[time]\n"
		"	sub	%[time], %[switch_at], %[time]\n"
		"	bgez	%[time], .Lwait%=\n"
		"	memw\n"
		"	l32i	%[status], %[control], 0\n"
		"	memw\n"
		"	s32i	%[owner], %[usage], 0\n"
		"	memw\n"
		"	s32i	%[zero], %[control], 0\n"
		"	memw\n"
		".Lnear%=:\n"
		"	rsr.ccount	%[time]\n"
		"	sub	%[time], %[near_at], %[time]\n"
		"	bgez	%[time], .Lnear%=\n"
		"	rsr.ccount	%[time]\n"
		"	sub	%[time], %[start_at], %[time]\n"
		"	max	%[time], %[time], %[zero]\n"
		"	min	%[time], %[time], %[limit]\n"
		"	add	%[time], %[time], %[time]\n"
		"	sub	%[target], %[target], %[time]\n"
		"	jx	%[target]\n"
		"	.align	4\n"
		"	.rept	" STRINGIFY(EXACT_WAIT_MAX) "\n"
		"	_nop.n\n"
		"	.endr\n"
		".global	arm_row_end\n"
		"arm_row_end:\n"
		"	s32i	%[run], %[control], 0\n"
		"	rsr.ccount	%[time]\n"
		: [status] "=&r"(status), [time] "=&r"(time), [target] "=&r"(target)
		: [switch_at] "r"(a->switch_at), [start_at] "r"(a->start_at), [control] "r"(a->control),
		  [near_at] "r"(a->start_at - EXACT_WAIT_LEAD),
		  [usage] "r"(a->usage), [owner] "r"(a->owner), [run] "r"(a->run), [zero] "r"(0),
		  [row_end] "r"(a->row_end),
		  [limit] "r"(EXACT_WAIT_MAX)
		: "memory");
	return (struct armed){.status = status, .start = time - READ_AFTER_WRITE};
}
