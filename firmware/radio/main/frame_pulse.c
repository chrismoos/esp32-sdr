/* SPDX-License-Identifier: Apache-2.0 */
#include "frame_pulse.h"

#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_private/periph_ctrl.h"
#include "esp_rom_gpio.h"
#include "hal/rmt_ll.h"
#include "iqb_timebase.h"
#include "soc/gpio_sig_map.h"
#include "xtensa/xtruntime.h"

#define PULSE_LEAD_MIN_CYCLES 100
/* The pulse peripheral is started this long before the slot, so that the caller does not wait for the pulse. The driver
 * asks for the next slot 6144 cycles before this one starts. */
#define START_LEAD_CYCLES     4200U
#define PULSE_CHANNEL         0
#define MASKED_LEVEL          3

#define WAIT_ROW      32
#define WAIT_ROW_TEXT "32"

_Static_assert((START_LEAD_CYCLES + IQB_PULSE_DELAY_CYCLES) % IQB_CYCLES_PER_PULSE_TICK == 0, "whole ticks");
_Static_assert((START_LEAD_CYCLES + IQB_PULSE_DELAY_CYCLES + IQB_SLOT_CYCLES) / IQB_CYCLES_PER_PULSE_TICK < 1U << 15,
	       "RMT duration");

extern volatile uint32_t RMTMEM[];

void frame_pulse_init(void)
{
	PERIPH_RCC_ATOMIC() {
		rmt_ll_enable_bus_clock(0, true);
		rmt_ll_reset_register(0);
		rmt_ll_mem_force_power_on(&RMT);
		rmt_ll_enable_mem_access_nonfifo(&RMT, true);
		rmt_ll_set_group_clock_src(&RMT, PULSE_CHANNEL, RMT_CLK_SRC_APB, 1, 1, 0);
		rmt_ll_enable_group_clock(&RMT, true);
	}
	rmt_ll_tx_set_channel_clock_div(&RMT, PULSE_CHANNEL, 1);
	rmt_ll_tx_reset_channels_clock_div(&RMT, 1U << PULSE_CHANNEL);
	rmt_ll_tx_set_mem_blocks(&RMT, PULSE_CHANNEL, 1);
	rmt_ll_tx_enable_carrier_modulation(&RMT, PULSE_CHANNEL, false);
	rmt_ll_tx_enable_loop(&RMT, PULSE_CHANNEL, false);
	rmt_ll_tx_enable_wrap(&RMT, PULSE_CHANNEL, false);
	rmt_ll_tx_fix_idle_level(&RMT, PULSE_CHANNEL, 0, true);
	RMT.chnconf0[PULSE_CHANNEL].conf_update_chn = 1;
}

void frame_pulse_drive(int gpio, bool on)
{
	const gpio_config_t pin = {.pin_bit_mask = 1ULL << gpio, .mode = on ? GPIO_MODE_OUTPUT : GPIO_MODE_DISABLE};

	ESP_ERROR_CHECK(gpio_config(&pin));
	if (on) esp_rom_gpio_connect_out_signal(gpio, RMT_SIG_OUT0_IDX + PULSE_CHANNEL, false, false);
}

/* The same number of cycles after `cycle` each time. A polling loop alone would end up to 6 cycles apart, and the receive
 * board times the pulse. The jump goes into a row of one-cycle instructions of two bytes. */
static IRAM_ATTR __attribute__((noinline)) void wait_exactly(uint32_t cycle)
{
	int32_t left;
	uint32_t target;

	while ((int32_t)(cycle - WAIT_ROW / 2 - esp_cpu_get_cycle_count()) > 0) {
	}
	__asm__ volatile("	movi	%[target], .Lrow_end%=\n"
			 "	rsr.ccount	%[left]\n"
			 "	sub	%[left], %[cycle], %[left]\n"
			 "	max	%[left], %[left], %[zero]\n"
			 "	min	%[left], %[left], %[limit]\n"
			 "	add	%[left], %[left], %[left]\n"
			 "	sub	%[target], %[target], %[left]\n"
			 "	jx	%[target]\n"
			 "	.align	4\n"
			 "	.rept	" WAIT_ROW_TEXT "\n"
			 "	_nop.n\n"
			 "	.endr\n"
			 ".Lrow_end%=:\n"
			 : [left] "=&r"(left), [target] "=&r"(target)
			 : [cycle] "r"(cycle), [zero] "r"(0), [limit] "r"(WAIT_ROW));
}

IRAM_ATTR bool frame_pulse(uint32_t slot_cycle, uint32_t into, uint64_t frame)
{
	/* A duration of 0 ends the sequence, so the low part has one more tick. */
	const uint32_t start = slot_cycle - START_LEAD_CYCLES - IQB_CYCLES_PER_PULSE_TICK;
	const uint32_t low = (START_LEAD_CYCLES + IQB_PULSE_DELAY_CYCLES + into) / IQB_CYCLES_PER_PULSE_TICK + 1U;
	const uint32_t rest = into % IQB_CYCLES_PER_PULSE_TICK;
	const uint32_t high = iqb_label_width(frame, rest) / IQB_CYCLES_PER_PULSE_TICK;
	unsigned level;

	if ((int32_t)(start - esp_cpu_get_cycle_count()) < PULSE_LEAD_MIN_CYCLES) return false;
	RMTMEM[0] = low | high << 16 | 1U << 31;
	RMTMEM[1] = 0;
	rmt_ll_tx_reset_pointer(&RMT, PULSE_CHANNEL);
	level = XTOS_SET_INTLEVEL(MASKED_LEVEL);
	wait_exactly(start);
	rmt_ll_tx_start(&RMT, PULSE_CHANNEL);
	XTOS_RESTORE_INTLEVEL(level);
	return true;
}
