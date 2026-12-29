/* SPDX-License-Identifier: Apache-2.0 */
#ifndef BOARD_H_
#define BOARD_H_

#include <stdint.h>

#include "iqb_link.h"
#include "iqb_rx.h"
#include "iqb_tx.h"

#define RECEIVE_BYTES 16384U
#define SEND_BYTES    4096U
#define SAMPLE_BYTES  32768U

/* Together these do not fit below the driver's sample banks. A board has one role until it restarts. */
union role_memory {
	struct {
		struct iqb_parser parser;
		struct iqb_speed speed;
		uint8_t in[2048], out[IQB_FRAME_MAX];
	} idle;
	struct {
		struct iqb_tx_board board;
		struct iqb_tx_render render;
		struct iqb_tx_slot slots[2];
	} tx;
	struct {
		struct iqb_rx_front front;
		uint8_t send_buffer[SAMPLE_BYTES];
	} rx;
};
extern union role_memory role_memory;

/* role_memory is zero when they are called. Both return when the host has chosen another role and the radio has stopped. */
void tx_run(const struct iqb_board *identity);
void rx_run(const struct iqb_board *identity);
/* Drops a frame that does not fit. */
void send_frame(const uint8_t *frame, uint32_t bytes);

#endif
