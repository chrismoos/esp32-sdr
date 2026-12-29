/* SPDX-License-Identifier: Apache-2.0 */
#include "bench.h"

#include <stdio.h>
#include <string.h>

#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_err.h"
#include "esp_mac.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define USB_BUFFER_BYTES 4096
#define MICROSECONDS 1000000ull
#define LOAD_PRIORITY 1
#define LOAD_STACK 3072
#define LOAD_WORDS 1024
#define LOAD_ROUNDS_PER_PAUSE 200

static esp_timer_handle_t program_timer, guard_timer;
static volatile bool load_stop;
static volatile int load_running;

static void restart(void *arg)
{
	(void)arg;
	esp_restart();
}

void bench_start(const char *name, uint32_t limit_seconds)
{
	usb_serial_jtag_driver_config_t config = {.tx_buffer_size = USB_BUFFER_BYTES, .rx_buffer_size = USB_BUFFER_BYTES};
	ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&config));
	usb_serial_jtag_vfs_use_driver();
	setvbuf(stdin, NULL, _IONBF, 0);

	const esp_timer_create_args_t program = {.callback = restart, .name = "program"};
	const esp_timer_create_args_t guard = {.callback = restart, .name = "guard"};
	ESP_ERROR_CHECK(esp_timer_create(&program, &program_timer));
	ESP_ERROR_CHECK(esp_timer_create(&guard, &guard_timer));
	ESP_ERROR_CHECK(esp_timer_start_once(program_timer, limit_seconds * MICROSECONDS));
	uint8_t mac[6];
	ESP_ERROR_CHECK(esp_efuse_mac_get_default(mac));
	printf("READY %s mac %02X:%02X:%02X:%02X:%02X:%02X limit %lu\n", name, mac[0], mac[1], mac[2], mac[3], mac[4],
	       mac[5], (unsigned long)limit_seconds);
	fflush(stdout);
}

int bench_read(char line[BENCH_LINE_BYTES], char *args[BENCH_MAX_ARGS])
{
	size_t n = 0;
	for (;;) {
		int c = getchar();
		if (c == EOF) {
			vTaskDelay(1);
			continue;
		}
		if (c == '\n' || c == '\r')
			break;
		if (n < BENCH_LINE_BYTES - 1)
			line[n++] = (char)c;
	}
	line[n] = 0;
	int count = 0;
	char *save;
	for (char *word = strtok_r(line, " ", &save); word && count < BENCH_MAX_ARGS; word = strtok_r(NULL, " ", &save))
		args[count++] = word;
	return count;
}

void bench_guard_begin(uint32_t seconds)
{
	ESP_ERROR_CHECK(esp_timer_start_once(guard_timer, seconds * MICROSECONDS));
}

void bench_guard_end(void)
{
	esp_timer_stop(guard_timer);
}

static void load_task(void *arg)
{
	static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
	static uint32_t words[2][LOAD_WORDS];
	uint32_t *w = words[(int)arg];
	uint32_t sum = 1;
	while (!load_stop) {
		for (int round = 0; round < LOAD_ROUNDS_PER_PAUSE && !load_stop; round++) {
			for (int i = 0; i < LOAD_WORDS; i++) {
				sum = sum * 1664525u + w[i];
				w[i] = sum;
			}
			portENTER_CRITICAL(&lock);
			for (int i = 0; i < 64; i++)
				sum += w[i];
			portEXIT_CRITICAL(&lock);
		}
		/* The idle task needs a moment to free deleted tasks. */
		vTaskDelay(1);
	}
	__atomic_sub_fetch(&load_running, 1, __ATOMIC_SEQ_CST);
	vTaskDelete(NULL);
}

void bench_load_start(int core)
{
	load_stop = false;
	if (xTaskCreatePinnedToCore(load_task, "load", LOAD_STACK, (void *)core, LOAD_PRIORITY, NULL, core) == pdPASS)
		__atomic_add_fetch(&load_running, 1, __ATOMIC_SEQ_CST);
}

void bench_load_stop(void)
{
	load_stop = true;
	while (load_running > 0)
		vTaskDelay(1);
}
