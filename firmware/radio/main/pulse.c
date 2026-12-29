/* SPDX-License-Identifier: Apache-2.0 */
#include "pulse.h"

#include "driver/gpio.h"
#include "driver/mcpwm_cap.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "hal/mcpwm_ll.h"

#define CYCLES_PER_TICK IQB_CYCLES_PER_PULSE_TICK
#define TICK_HZ         (IQB_CPU_HZ / CYCLES_PER_TICK)

struct edge {
	uint32_t ticks;
	bool rising;
};

/* The software-triggered channel. The driver hands out channels in order. */
#define SOFT_CHANNEL 1

static QueueHandle_t edges;
static portMUX_TYPE soft_lock = portMUX_INITIALIZER_UNLOCKED;
static mcpwm_cap_channel_handle_t soft;
static volatile uint32_t soft_value;
static volatile bool soft_done;
static struct iqb_clock clock_ext;

static IRAM_ATTR bool on_edge(mcpwm_cap_channel_handle_t ch, const mcpwm_capture_event_data_t *e, void *user)
{
	const struct edge edge = {.ticks = e->cap_value, .rising = e->cap_edge == MCPWM_CAP_EDGE_POS};
	BaseType_t woken = pdFALSE;

	(void)ch;
	(void)user;
	xQueueSendFromISR(edges, &edge, &woken);
	return woken == pdTRUE;
}

static IRAM_ATTR bool on_soft(mcpwm_cap_channel_handle_t ch, const mcpwm_capture_event_data_t *e, void *user)
{
	(void)ch;
	(void)user;
	soft_value = e->cap_value;
	soft_done = true;
	return false;
}

/* The capture timer wraps every 53 s. Ticks are widened before scaling so the wrap is taken in tick units. */
static uint64_t extend(uint32_t ticks)
{
	return iqb_clock_extend(&clock_ext, ticks) * CYCLES_PER_TICK;
}

void pulse_init(int gpio)
{
	const mcpwm_capture_timer_config_t timer_config = {.clk_src = MCPWM_CAPTURE_CLK_SRC_APB, .group_id = 0};
	const mcpwm_capture_channel_config_t edge_config = {.gpio_num = gpio, .prescale = 1, .flags.pos_edge = 1,
							      .flags.neg_edge = 1};
	const mcpwm_capture_channel_config_t soft_config = {.gpio_num = -1, .prescale = 1, .flags.pos_edge = 1};
	const mcpwm_capture_event_callbacks_t edge_cb = {.on_cap = on_edge}, soft_cb = {.on_cap = on_soft};
	mcpwm_cap_timer_handle_t timer;
	mcpwm_cap_channel_handle_t edge;
	uint32_t hz;

	edges = xQueueCreate(64, sizeof(struct edge));
	configASSERT(edges);
	ESP_ERROR_CHECK(mcpwm_new_capture_timer(&timer_config, &timer));
	ESP_ERROR_CHECK(mcpwm_capture_timer_get_resolution(timer, &hz));
	configASSERT(hz == TICK_HZ);
	ESP_ERROR_CHECK(mcpwm_new_capture_channel(timer, &edge_config, &edge));
	/* The transmit board only drives the wire during a stream. */
	ESP_ERROR_CHECK(gpio_pulldown_en(gpio));
	ESP_ERROR_CHECK(mcpwm_new_capture_channel(timer, &soft_config, &soft));
	ESP_ERROR_CHECK(mcpwm_capture_channel_register_event_callbacks(edge, &edge_cb, NULL));
	ESP_ERROR_CHECK(mcpwm_capture_channel_register_event_callbacks(soft, &soft_cb, NULL));
	ESP_ERROR_CHECK(mcpwm_capture_channel_enable(edge));
	ESP_ERROR_CHECK(mcpwm_capture_channel_enable(soft));
	ESP_ERROR_CHECK(mcpwm_capture_timer_enable(timer));
	ESP_ERROR_CHECK(mcpwm_capture_timer_start(timer));
}

uint64_t pulse_local_time(uint32_t ccount)
{
	uint32_t before, after, best = UINT32_MAX, at = 0, ticks = 0;

	/* The trigger lies between two counter reads. The tightest of several tries bounds the error. */
	for (int n = 0; n < 8; n++) {
		soft_done = false;
		/* A register write, because the driver call around it takes about a microsecond. */
		portENTER_CRITICAL(&soft_lock);
		before = esp_cpu_get_cycle_count();
		mcpwm_ll_trigger_soft_capture(&MCPWM0, SOFT_CHANNEL);
		after = esp_cpu_get_cycle_count();
		portEXIT_CRITICAL(&soft_lock);
		while (!soft_done) {
		}
		if (after - before < best) {
			best = after - before;
			at = before + best / 2;
			ticks = soft_value;
		}
	}
	return extend(ticks) + (int64_t)(int32_t)(ccount - at);
}

void pulse_poll(struct iqb_sync *sync)
{
	static uint32_t rise;
	static bool risen;
	struct edge edge;

	while (xQueueReceive(edges, &edge, 0) == pdTRUE) {
		if (edge.rising) {
			rise = edge.ticks;
		} else if (risen) {
			iqb_sync_pulse(sync, extend(rise), (edge.ticks - rise) * CYCLES_PER_TICK);
		}
		risen = edge.rising;
	}
}
