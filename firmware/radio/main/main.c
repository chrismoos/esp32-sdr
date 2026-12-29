/* SPDX-License-Identifier: Apache-2.0 */
/* The board starts without a role and leaves the frame pulse pin alone until the host chooses one. */
#include <string.h>

#include "board.h"
#include "driver/temperature_sensor.h"
#include "esp32_radio.h"
#include "esp_app_desc.h"
#include "esp_cpu.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "iqb_timebase.h"
#include "iqb_usb.h"
#include "nvs_flash.h"

#define REPLY_SENT pdMS_TO_TICKS(50)

#define FLASH_NAMESPACE "sdr_hal"
#define FLASH_CRYSTAL   "crystal_ppb"

union role_memory role_memory;

static temperature_sensor_handle_t sensor;

static void start_sensor(void)
{
	/* The range with the smallest error, 1 degree. */
	const temperature_sensor_config_t config = TEMPERATURE_SENSOR_CONFIG_DEFAULT(-10, 80);

	if (temperature_sensor_install(&config, &sensor) == ESP_OK) temperature_sensor_enable(sensor);
}

static int16_t temperature(void)
{
	float celsius;

	return sensor && temperature_sensor_get_celsius(sensor, &celsius) == ESP_OK ? (int16_t)(celsius * 10.0f)
										    : IQB_TEMPERATURE_UNKNOWN;
}

static bool load_crystal(int32_t *ppb)
{
	nvs_handle_t flash;
	bool found = false;

	if (nvs_flash_init() != ESP_OK) return false;
	if (nvs_open(FLASH_NAMESPACE, NVS_READONLY, &flash) == ESP_OK) {
		found = nvs_get_i32(flash, FLASH_CRYSTAL, ppb) == ESP_OK;
		nvs_close(flash);
	}
	nvs_flash_deinit();
	return found;
}

static bool save_crystal(int32_t ppb)
{
	esp_err_t err = nvs_flash_init();
	nvs_handle_t flash;

	if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
		err = nvs_flash_erase();
		if (err == ESP_OK) err = nvs_flash_init();
	}
	if (err != ESP_OK) return false;
	err = nvs_open(FLASH_NAMESPACE, NVS_READWRITE, &flash);
	if (err == ESP_OK) {
		err = nvs_set_i32(flash, FLASH_CRYSTAL, ppb);
		if (err == ESP_OK) err = nvs_commit(flash);
		nvs_close(flash);
	}
	nvs_flash_deinit();
	return err == ESP_OK;
}

void send_frame(const uint8_t *frame, uint32_t bytes)
{
	if (bytes && iqb_usb_send_room() >= bytes) iqb_usb_send(frame, bytes);
}

static void await_role(struct iqb_board *board)
{
	struct iqb_parser *parser = &role_memory.idle.parser;
	struct iqb_speed *speed = &role_memory.idle.speed;
	uint8_t *in = role_memory.idle.in, *out = role_memory.idle.out;
	struct iqb_clock clock = {.last = esp_cpu_get_cycle_count()};

	while (board->role == IQB_ROLE_NONE) {
		const uint64_t now = iqb_clock_extend(&clock, esp_cpu_get_cycle_count());
		const uint8_t *next = in;
		size_t bytes = iqb_usb_read(in, sizeof(role_memory.idle.in));
		struct iqb_message m;

		if (bytes == 0 && !speed->sending) vTaskDelay(1);
		while (iqb_parse(parser, &next, &bytes, &m)) {
			send_frame(out, iqb_idle_message(board, speed, now, parser->errors, &m, out));
		}
		if (iqb_usb_send_room() >= IQB_FRAME_MAX + IQB_USB_REPLY_ROOM) send_frame(out, iqb_speed_next(speed, now, out));
	}
	memset(&role_memory, 0, sizeof(role_memory));
}

void app_main(void)
{
	static struct iqb_board board = {.role = IQB_ROLE_NONE, .save_crystal = save_crystal, .temperature = temperature};

	ESP_ERROR_CHECK(esp_read_mac(board.serial, ESP_MAC_BASE));
	strlcpy(board.firmware, esp_app_get_description()->version, sizeof(board.firmware));
	board.crystal_known = load_crystal(&board.crystal_ppb);
	ESP_ERROR_CHECK(s3r_init());
	start_sensor();
	/* Log text would split the frames. */
	esp_log_level_set("*", ESP_LOG_NONE);
	iqb_usb_init(RECEIVE_BYTES, SEND_BYTES);
	await_role(&board);
	if (board.role == IQB_ROLE_TX) {
		tx_run(&board);
	} else {
		rx_run(&board);
	}
	vTaskDelay(REPLY_SENT);
	/* Both roles set up interrupts, tasks and the pin for the life of the program. */
	esp_restart();
}
