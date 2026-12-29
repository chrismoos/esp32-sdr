/* SPDX-License-Identifier: Apache-2.0 */
/* Transmit board: plays samples from the host at their times, and sends the pulse that the receive board follows.
 *
 * Core 1 runs the DAC stream. The driver asks for slot k + 2 shortly before slot k plays. Then both cores filter a part of
 * it, and core 0 also prepares the 1 MS/s samples of slot k + 3. Core 0 serves the host below that priority. */
#include <string.h>

#include "board.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp32_radio.h"
#include "esp_timer.h"
#include "frame_pulse.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "iqb_tx.h"
#include "iqb_usb.h"
#include "xtensa/xtruntime.h"

#define SPLIT_BLOCK   240U
#define SPLIT_WORDS   (SPLIT_BLOCK * IQB_TX2_BLOCK)
/* The driver asks for the first two slots before the stream has a start time. */
#define UNTIMED_SLOTS 2U
/* The first slot with samples. Core 0 prepares it during the silent ones, because that takes longer than a slot. */
#define FIRST_SLOT    8U
#define MASKED_LEVEL  3
#define SECOND_PART_CYCLES 48000U
#define WORKERS_IDLE_MS 2U
#define STREAM_PRIORITY   (configMAX_PRIORITIES - 2)

_Static_assert(IQB_TX_RING == S3R_BANK_WORDS, "sample bank");
_Static_assert(IQB_SLOT_DAC >= S3R_TX_UNIT_MIN && IQB_SLOT_DAC <= S3R_TX_UNIT_MAX, "slot length");

portMUX_TYPE iqb_tx_lock = portMUX_INITIALIZER_UNLOCKED;

static struct iqb_tx_board *const board = &role_memory.tx.board;
static struct iqb_tx_render *const render = &role_memory.tx.render;
static struct iqb_tx_slot *const slots = role_memory.tx.slots;
static struct iqb_tx2_plan *plans;
static struct iqb_tx_config stream_config;
static struct iqb_tx2_table table;

static volatile uint32_t released, rendered, half0_done;
static volatile bool prepare;
static volatile uint32_t stream_start; /* on core 1's counter */
static uint64_t stream_cycle;  /* on the board's time */
static uint64_t pulse_frame, pulse_cycle;
static uint8_t applied;
static int32_t crystal_ppb;
static uint32_t core1_minus_core0;
static TaskHandle_t renderer, streamer;
static struct iqb_clock clock0;
static struct s3r_tx_continuous_stats stats;

static uint64_t now_core0(void)
{
	uint64_t now;

	portENTER_CRITICAL(&iqb_tx_lock);
	now = iqb_clock_extend(&clock0, esp_cpu_get_cycle_count());
	portEXIT_CRITICAL(&iqb_tx_lock);
	return now;
}

static IRAM_ATTR void render_slot(uint32_t slot)
{
	iqb_tx_render_slot(render, &board->queue, &slots[slot & 1U]);
	rendered = slot + 1;
}

static IRAM_ATTR uint32_t ring_index(uint32_t slot, uint32_t word)
{
	return (uint32_t)(((uint64_t)slot * IQB_SLOT_DAC + word) % IQB_TX_RING);
}

static IRAM_ATTR void filter_first_part(uint32_t slot)
{
	const struct iqb_tx_slot *in = &slots[slot & 1U];
	const struct iqb_tx2_plan *plan = &plans[in->half];
	struct iqb_tx2_tail tail;

	iqb_tx2_tail(&tail, &in->rails, &table, &plan->before);
	iqb_tx2_ring(s3r_tx_bank(slot % S3R_BANKS), ring_index(slot, 0), &in->rails, plan->block, SPLIT_WORDS, &tail, &table);
	half0_done = slot + 1;
}

static IRAM_ATTR void filter_second_part(uint32_t slot, uint32_t *bank)
{
	const struct iqb_tx_slot *in = &slots[slot & 1U];
	const struct iqb_tx2_plan *plan = &plans[in->half];
	struct iqb_tx2_tail tail;

	iqb_tx2_tail(&tail, &in->rails, &table, &plan->block[SPLIT_BLOCK - 1U]);
	iqb_tx2_ring(bank, ring_index(slot, SPLIT_WORDS), &in->rails, plan->block + SPLIT_BLOCK, IQB_SLOT_DAC - SPLIT_WORDS,
		     &tail, &table);
}

static void prepare_stream(void)
{
	iqb_tx_render_start(render, &board->queue, &stream_config, stream_cycle + (uint64_t)FIRST_SLOT * IQB_SLOT_CYCLES);
	render_slot(FIRST_SLOT);
	board->applied = stream_config.stream;
	__atomic_store_n(&board->state, IQB_TX_RUNNING, __ATOMIC_RELEASE);
}

static IRAM_ATTR void render_task(void *arg)
{
	uint32_t slot = FIRST_SLOT;

	(void)arg;
	for (;;) {
		ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
		if (prepare) {
			prepare = false;
			prepare_stream();
			slot = FIRST_SLOT;
		}
		while ((int32_t)(released - slot) > 0) {
			uint32_t t0 = esp_cpu_get_cycle_count();

			filter_first_part(slot);
			render_slot(++slot);
			t0 = esp_cpu_get_cycle_count() - t0;
			if (t0 > board->worst[0]) board->worst[0] = t0;
		}
	}
}

static IRAM_ATTR void send_pulse(uint32_t k)
{
	const uint64_t slot = stream_cycle + (uint64_t)k * IQB_SLOT_CYCLES;

	if (pulse_cycle >= slot + IQB_SLOT_CYCLES) return;
	if (!frame_pulse(stream_start + k * IQB_SLOT_CYCLES, (uint32_t)(pulse_cycle - slot), pulse_frame)) board->missed_pulses++;
	pulse_cycle = iqb_frame_cycle(++pulse_frame, crystal_ppb);
}

static uint64_t time_on_core1(uint32_t count)
{
	uint64_t near;

	portENTER_CRITICAL(&iqb_tx_lock);
	near = clock0.last;
	portEXIT_CRITICAL(&iqb_tx_lock);
	return near + (uint64_t)(int64_t)(int32_t)(count - core1_minus_core0 - (uint32_t)near);
}

static void begin_stream(void)
{
	stream_cycle = time_on_core1(stream_start);
	/* This function may take longer than the time to a pulse in slot 0. */
	pulse_frame = iqb_cycle_frame(stream_cycle + IQB_SLOT_CYCLES, crystal_ppb) + 1U;
	pulse_cycle = iqb_frame_cycle(pulse_frame, crystal_ppb);
	prepare = true;
	xTaskNotifyGive(renderer);
}

static IRAM_ATTR void write_zeros(uint32_t *bank, uint32_t slot)
{
	const uint32_t at = ring_index(slot, 0), room = IQB_TX_RING - at, first = room < IQB_SLOT_DAC ? room : IQB_SLOT_DAC;

	memset(bank + at, 0, first * sizeof(*bank));
	memset(bank, 0, (IQB_SLOT_DAC - first) * sizeof(*bank));
}

static IRAM_ATTR bool in_time(uint32_t deadline)
{
	return (int32_t)(deadline - esp_cpu_get_cycle_count()) > 0;
}

static IRAM_ATTR bool fill_with_samples(uint32_t slot, uint32_t *bank, uint32_t deadline)
{
	released = slot + 1U;
	xTaskNotifyGive(renderer);
	while (rendered <= slot && in_time(deadline - SECOND_PART_CYCLES)) {
	}
	if (rendered <= slot) {
		write_zeros(bank, slot);
		return false;
	}
	filter_second_part(slot, bank);
	while (half0_done <= slot && in_time(deadline)) {
	}
	return half0_done > slot;
}

static IRAM_ATTR bool on_fill(void *user, uint32_t slot, uint32_t *bank, uint32_t first, uint32_t deadline)
{
	uint32_t t0 = esp_cpu_get_cycle_count();

	(void)user;
	(void)first;
	if (slot < UNTIMED_SLOTS) {
		write_zeros(bank, slot);
		return true;
	}
	if (!board->wanted || board->request != applied) return false;
	if (slot == UNTIMED_SLOTS) begin_stream();
	send_pulse(slot - UNTIMED_SLOTS);
	if (slot < FIRST_SLOT) {
		write_zeros(bank, slot);
	} else if (!fill_with_samples(slot, bank, deadline)) {
		board->skipped++;
	}
	t0 = esp_cpu_get_cycle_count() - t0;
	if (t0 > board->worst[1]) board->worst[1] = t0;
	return true;
}

/* The calling core's cycle count at esp_timer time 0, exact to about 1 us. The difference between the cores is only
 * measured once, because a change of it would move the frame pulses against the frames before. */
static uint32_t cycle_origin(void)
{
	const unsigned level = XTOS_SET_INTLEVEL(MASKED_LEVEL);
	const uint32_t cycle = esp_cpu_get_cycle_count(), us = (uint32_t)esp_timer_get_time();

	XTOS_RESTORE_INTLEVEL(level);
	return cycle - us * (IQB_CPU_HZ / 1000000U);
}

static int stream(void)
{
	const struct s3r_tx_continuous stream = {.unit_samples = IQB_SLOT_DAC, .fill = on_fill, .start_cycle = &stream_start};
	struct s3r_tuning tuning;
	int ret;

	portENTER_CRITICAL(&iqb_tx_lock);
	stream_config = board->config;
	applied = board->request;
	portEXIT_CRITICAL(&iqb_tx_lock);
	crystal_ppb = stream_config.crystal_ppb;
	tuning = (struct s3r_tuning){.hz = stream_config.on_air ? stream_config.carrier_hz : IQB_TX_PARK_HZ,
				     .crystal_ppb = crystal_ppb};
	released = rendered = half0_done = 0;
	prepare = false;
	frame_pulse_drive(CONFIG_IQB_SYNC_GPIO, true);
	ret = s3r_tx_open(&tuning, stream_config.on_air ? stream_config.power_step : 0, &board->lo_offset_hz);
	if (ret == ESP_OK) ret = s3r_tx_run_continuous(&stream, &stats);
	s3r_tx_close();
	frame_pulse_drive(CONFIG_IQB_SYNC_GPIO, false);
	board->late_slots += stats.late;
	return ret;
}

static void stream_task(void *arg)
{
	core1_minus_core0 = cycle_origin() - *(const uint32_t *)arg;
	frame_pulse_init();
	for (;;) {
		ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
		stats = (struct s3r_tx_continuous_stats){0};
		board->result = stream();
		vTaskDelay(pdMS_TO_TICKS(WORKERS_IDLE_MS));
		if (board->result != 0 && board->request == applied) board->wanted = false;
		__atomic_store_n(&board->state, IQB_TX_STOPPED, __ATOMIC_RELEASE);
	}
}

static void serve(void)
{
	static struct iqb_parser parser;
	static uint8_t in[2048], out[IQB_FRAME_MAX];
	const uint8_t *next = in;
	size_t bytes = iqb_usb_read(in, sizeof(in));
	struct iqb_message m;
	bool room;

	if (bytes == 0 && !board->speed.sending) vTaskDelay(1);
	while (iqb_parse(&parser, &next, &bytes, &m)) {
		send_frame(out, iqb_tx_message(board, now_core0(), parser.errors, &m, out));
	}
	room = iqb_usb_send_room() >= sizeof(out) + IQB_USB_REPLY_ROOM;
	send_frame(out, iqb_tx_poll(board, now_core0(), parser.errors, room, out));
	if (board->wanted && __atomic_load_n(&board->state, __ATOMIC_ACQUIRE) == IQB_TX_STOPPED) {
		board->state = IQB_TX_STARTING;
		xTaskNotifyGive(streamer);
	}
}

void tx_run(const struct iqb_board *identity)
{
	static uint32_t core0_origin;

	board->board = *identity;
	clock0.last = esp_cpu_get_cycle_count();
	iqb_tx1_design(render->table);
	iqb_tx2_design(&table);
	plans = heap_caps_malloc(2U * sizeof(*plans), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
	configASSERT(plans);
	iqb_tx2_plan(&plans[0], 0);
	iqb_tx2_plan(&plans[1], 1);
	core0_origin = cycle_origin();
	configASSERT(xTaskCreatePinnedToCore(render_task, "render", 4096, NULL, STREAM_PRIORITY, &renderer, 0) == pdPASS);
	configASSERT(xTaskCreatePinnedToCore(stream_task, "stream", 6144, &core0_origin, STREAM_PRIORITY, &streamer, 1) ==
		     pdPASS);
	while (!board->board.leaving || __atomic_load_n(&board->state, __ATOMIC_ACQUIRE) != IQB_TX_STOPPED) serve();
}
