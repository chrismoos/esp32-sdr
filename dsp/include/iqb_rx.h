/* SPDX-License-Identifier: Apache-2.0 */
#ifndef IQB_RX_H_
#define IQB_RX_H_

#include "iqb_dsp.h"
#include "iqb_link.h"
#include "iqb_timebase.h"

#define IQB_RX_FEED   2048U
#define IQB_RX_MID    2560U
#define IQB_RX_AHEAD  16U
struct iqb_rx_front {
	int16_t adc[2][IQB_RX_AHEAD + IQB_RX_FEED] IQB_ALIGN16;
	int16_t half[2][IQB_RX_AHEAD + IQB_RX_FEED / 2U] IQB_ALIGN16;
	int16_t quarter[2][IQB_RX_AHEAD + IQB_RX_FEED / 4U] IQB_ALIGN16;
	int16_t mid[2][IQB_RX_MID] IQB_ALIGN16;
	int16_t table[IQB_RX2_TABLE_MAX] IQB_ALIGN16;
	int16_t mixer[IQB_RX_MIX_TABLE] IQB_ALIGN16;
	int32_t mix;
	uint32_t split[8] IQB_ALIGN16;
	struct iqb_rx2_size size;
	uint32_t wire_hz;
	uint32_t fill;
	uint32_t mids;
	uint32_t used;
	uint64_t mid_first;
	uint32_t skew;      /* ring index of ADC sample 0 modulo 8 */
	/* Mid-rate position of wire sample line_next. The sync is only read once per line, because that takes long. */
	int64_t line_at, line_step;
	uint64_t line_next;
	uint32_t line_left;
};
void iqb_rx_front_start(struct iqb_rx_front *f, uint32_t wire_hz, int32_t mix);
/* Adds count samples from ring index start on. sample counts from the start of the capture. Take all chunks that are
 * ready before adding more, and add at most IQB_RX_ADD_MAX samples at once. */
#define IQB_RX_ADD_MAX 10752U
void iqb_rx_front_add(struct iqb_rx_front *f, const uint32_t *ring, uint32_t ring_words, uint32_t start, uint32_t count,
		      uint64_t sample);

#define IQB_RX_CHUNK 32U
/* Writes the chunk of interleaved I and Q from wire sample `first`. ADC sample 0 was taken at local cycle epoch. digital:
 * gain in steps of 6 dB. 1: done, 0: more input is needed, -1: the time has passed. */
int iqb_rx_front_chunk(struct iqb_rx_front *f, const struct iqb_sync *sync, uint64_t epoch, uint64_t first, uint32_t digital,
		       int8_t *out);
#define IQB_RX_BLOCK (IQB_RX_FEED / 8U)
bool iqb_rx_front_block(struct iqb_rx_front *f, uint32_t digital, int8_t *out);
uint64_t iqb_rx_front_first(const struct iqb_rx_front *f, const struct iqb_sync *sync, uint64_t epoch);

struct iqb_rx_config {
	uint32_t wire_hz;
	uint32_t lo_hz;
	uint8_t gain;
	uint8_t digital;
	uint8_t stream;
	int8_t mix; /* moves the center from the LO in steps of IQB_RX_MIX_HZ */
};
#define IQB_RX_MIX_MAX 16

enum iqb_rx_state { IQB_RX_STOPPED, IQB_RX_STARTING, IQB_RX_RUNNING };
#define IQB_RX_DIGITAL_MAX 6U

/* 0.8 s at IQB_RX_MID_HZ on the receive board's own crystal. A recording is a multiple of IQB_RX_BLOCK. */
#define IQB_RECORD_SAMPLES_MAX 1600000U

struct iqb_rx_board {
	struct iqb_board board;
	struct iqb_rx_config config;
	bool wanted;
	bool changed;
	uint8_t request;
	uint32_t state;
	int32_t result;
	uint32_t restarts;
	int32_t applied_ppb;
	int32_t lo_offset_hz; /* LO in use minus the configured one, for applied_ppb */
	uint64_t next;
	uint32_t held;
	uint32_t dropped;
	uint32_t worst;
	uint64_t heard;
	int8_t *store;
	uint32_t record;
	uint32_t stored;
	uint32_t uploaded;
	bool uploading;
	int32_t record_lo_mhz; /* LO offset in millihertz and the crystal error in the middle of the recording */
	int32_t record_ppb;
	struct iqb_speed speed;
	uint8_t frame[IQB_FRAME_MAX] IQB_ALIGN16;
};
uint32_t iqb_rx_message(struct iqb_rx_board *b, const struct iqb_sync *sync, uint64_t now, uint32_t parser_errors,
			const struct iqb_message *m, uint8_t *frame);
void iqb_rx_poll(struct iqb_rx_board *b, uint64_t now);
void iqb_rx_begin(struct iqb_rx_board *b, struct iqb_rx_front *f, const struct iqb_sync *sync, uint64_t epoch);
uint32_t iqb_rx_upload(struct iqb_rx_board *b, uint8_t *frame);
/* Filters one chunk. Results as for iqb_rx_front_chunk(). *bytes is the length of b->frame when that is complete. */
int iqb_rx_work(struct iqb_rx_board *b, struct iqb_rx_front *f, const struct iqb_sync *sync, uint64_t epoch,
		uint32_t *bytes);

#endif
