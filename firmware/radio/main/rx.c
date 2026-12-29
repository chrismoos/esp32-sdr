/* SPDX-License-Identifier: Apache-2.0 */
/* Receive board: sends samples to the host, numbered and timed by the transmit board's frame pulse.
 *
 * The driver changes its sample banks on core 1. Core 0 does everything else in one loop. */
#include <errno.h>
#include <string.h>

#include "board.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp32_radio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "iqb_rx.h"
#include "iqb_usb.h"
#include "pulse.h"

#define CAPTURE_PRIORITY (configMAX_PRIORITIES - 2)
#define FIRST_UNIT_WAIT  pdMS_TO_TICKS(10)

static struct iqb_rx_board board;
static struct iqb_rx_front *const front = &role_memory.rx.front;
static struct iqb_sync sync_state;
static struct iqb_clock clock0;
static struct iqb_parser parser;
static bool capturing;
static uint64_t epoch;

static volatile bool stop, ended;
static volatile esp_err_t capture_result;
static volatile uint32_t start_ccount;
static TaskHandle_t main_task;
/* Cycle counters differ between cores, so core 1 relates its own to local time before the capture starts. */
static uint64_t core1_local;
static uint32_t core1_ccount;

static uint64_t now(void)
{
	return iqb_clock_extend(&clock0, esp_cpu_get_cycle_count());
}

static uint64_t local_now(void)
{
	return pulse_local_time(esp_cpu_get_cycle_count());
}

static void capture_task(void *arg)
{
	const struct s3r_rx_stream stream = {.stop = &stop, .notify = main_task, .start_cycle = &start_ccount};

	(void)arg;
	core1_ccount = esp_cpu_get_cycle_count();
	core1_local = pulse_local_time(core1_ccount);
	capture_result = s3r_rx_run(&stream);
	ended = true;
	vTaskDelete(NULL);
}

static void close_capture(void)
{
	stop = true;
	while (!ended || s3r_rx_next() != NULL) {
		if (s3r_rx_next() != NULL) s3r_rx_release();
	}
	s3r_rx_close();
	capturing = false;
	board.state = IQB_RX_STOPPED;
}

static int tune(void)
{
	const struct iqb_rx_config *c = &board.config;
	const unsigned gain_max = s3r_rx_max_gain();
	struct s3r_tuning tuning = {.hz = c->lo_hz};

	tuning.crystal_ppb = board.applied_ppb = iqb_sync_ppb(&sync_state);
	return s3r_rx_open(&tuning, c->gain < gain_max ? c->gain : gain_max, &board.lo_offset_hz);
}

static void open_capture(void)
{
	int ret;

	board.state = IQB_RX_STARTING;
	if (!iqb_sync_usable(&sync_state, local_now())) return;
	board.changed = false;
	ret = tune();
	if (ret != 0) {
		board.result = ret;
		board.wanted = false;
		board.state = IQB_RX_STOPPED;
		return;
	}
	iqb_rx_front_start(front, board.config.wire_hz, board.config.mix);
	pulse_poll(&sync_state);
	stop = ended = false;
	ulTaskNotifyTake(pdTRUE, 0);
	if (xTaskCreatePinnedToCore(capture_task, "capture", 4096, NULL, CAPTURE_PRIORITY, NULL, 1) != pdPASS) {
		s3r_rx_close();
		board.result = -ENOMEM;
		board.wanted = false;
		return;
	}
	/* The driver's queue is only valid once the first unit has been announced. */
	while (ulTaskNotifyTake(pdTRUE, FIRST_UNIT_WAIT) == 0 && !ended) {
	}
	epoch = core1_local + (uint64_t)(int64_t)(int32_t)(start_ccount - core1_ccount);
	iqb_rx_begin(&board, front, &sync_state, epoch);
	capturing = true;
}

static void restart(int result)
{
	close_capture();
	board.result = result;
	board.restarts++;
}

static void receive(void)
{
	const uint32_t t0 = esp_cpu_get_cycle_count();
	uint32_t bytes, cycles;
	const struct s3r_rx_unit *u;
	const int ret = iqb_rx_work(&board, front, &sync_state, epoch, &bytes);

	if (bytes) {
		if (iqb_usb_send_room() >= bytes + IQB_USB_REPLY_ROOM) {
			iqb_usb_send(board.frame, bytes);
		} else {
			board.dropped++;
		}
	}
	if (ret < 0) {
		restart(ret);
	} else if (ret == 0) {
		u = s3r_rx_next();
		if (u != NULL) {
			iqb_rx_front_add(front, u->bank, S3R_BANK_WORDS, u->first, u->count, u->sample);
			s3r_rx_release();
			cycles = esp_cpu_get_cycle_count() - t0;
			if (cycles > board.worst) board.worst = cycles;
		} else if (ended) {
			restart(capture_result);
		}
	}
}

static void serve(void)
{
	static uint8_t in[256], out[IQB_FRAME_MAX];
	const uint8_t *next = in;
	size_t bytes = iqb_usb_read(in, sizeof(in));
	struct iqb_message m;

	while (iqb_parse(&parser, &next, &bytes, &m)) {
		send_frame(out, iqb_rx_message(&board, &sync_state, now(), parser.errors, &m, out));
	}
	iqb_rx_poll(&board, now());
	if (!board.wanted && iqb_usb_send_room() >= sizeof(out) + IQB_USB_REPLY_ROOM) {
		const uint32_t uploaded = iqb_rx_upload(&board, out);

		send_frame(out, uploaded ? uploaded : iqb_speed_next(&board.speed, now(), out));
	}
}

void rx_run(const struct iqb_board *identity)
{
	uint64_t checked = 0;

	board.board = *identity;
	iqb_usb_enlarge_send(role_memory.rx.send_buffer, SAMPLE_BYTES);
	clock0.last = esp_cpu_get_cycle_count();
	board.store = heap_caps_malloc(2U * IQB_RECORD_SAMPLES_MAX, MALLOC_CAP_SPIRAM);
	main_task = xTaskGetCurrentTaskHandle();
	pulse_init(CONFIG_IQB_SYNC_GPIO);
	iqb_sync_reset(&sync_state);
	while (!board.board.leaving || capturing) {
		pulse_poll(&sync_state);
		serve();
		if (capturing && (!board.wanted || board.changed)) close_capture();
		if (capturing && now() - checked > IQB_FRAME_CYCLES) {
			checked = now();
			if (!iqb_sync_usable(&sync_state, local_now())) restart(-ETIMEDOUT);
		}
		if (!capturing && board.wanted) open_capture();
		if (capturing) {
			receive();
		} else {
			board.state = board.wanted ? IQB_RX_STARTING : IQB_RX_STOPPED;
			if (!board.speed.sending && !board.uploading) vTaskDelay(1);
		}
	}
}
