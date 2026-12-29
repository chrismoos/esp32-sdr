/* SPDX-License-Identifier: Apache-2.0 */
/* Measures the USB throughput in both directions. The radio is not used. */
#include <string.h>

#include "esp_app_desc.h"
#include "esp_cpu.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "iqb_link.h"
#include "iqb_timebase.h"
#include "iqb_usb.h"

#define USB_BUFFER_BYTES 16384U

static struct iqb_board board = {.role = IQB_ROLE_SPEED_TEST};
static struct iqb_parser parser;
static struct iqb_speed speed;
static struct iqb_clock cpu_clock;
static uint8_t in[1024], out[IQB_FRAME_MAX];

static uint64_t now(void)
{
	return iqb_clock_extend(&cpu_clock, esp_cpu_get_cycle_count());
}

static void send(uint32_t bytes)
{
	while (iqb_usb_send_room() < bytes) {
	}
	iqb_usb_send(out, bytes);
}

static void answer(const struct iqb_message *m)
{
	const uint32_t reply = iqb_idle_message(&board, &speed, now(), parser.errors, m, out);

	if (reply) send(reply);
}

void app_main(void)
{
	ESP_ERROR_CHECK(esp_read_mac(board.serial, ESP_MAC_BASE));
	strlcpy(board.firmware, esp_app_get_description()->version, sizeof(board.firmware));
	/* Log text would split the frames. */
	esp_log_level_set("*", ESP_LOG_NONE);
	iqb_usb_init(USB_BUFFER_BYTES, USB_BUFFER_BYTES);
	for (;;) {
		const uint8_t *next = in;
		size_t bytes = iqb_usb_read(in, sizeof(in));
		struct iqb_message m;

		while (iqb_parse(&parser, &next, &bytes, &m)) answer(&m);
		if (iqb_usb_send_room() >= sizeof(out)) {
			const uint32_t frame = iqb_speed_next(&speed, now(), out);

			if (frame) iqb_usb_send(out, frame);
		}
	}
}
