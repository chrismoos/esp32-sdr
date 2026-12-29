/* SPDX-License-Identifier: Apache-2.0 */
#include <string.h>

#include "iqb_link.h"
#include "iqb_rates.h"

#define START_BYTES    8U
#define DURATION_MS_MAX 600000U

static enum iqb_result start(struct iqb_speed *s, uint64_t now, uint32_t errors, const struct iqb_message *m)
{
	uint32_t directions, block, ms;

	if (m->bytes != START_BYTES) return IQB_BAD_MESSAGE;
	directions = m->payload[0];
	block = (uint32_t)iqb_get(m->payload + 2, 2);
	ms = (uint32_t)iqb_get(m->payload + 4, 4);
	if (block < IQB_SPEED_BLOCK_MIN || block > IQB_PAYLOAD_MAX || block % 4U || ms > DURATION_MS_MAX) return IQB_BAD_MESSAGE;
	*s = (struct iqb_speed){
		.until = now + (uint64_t)ms * (IQB_CPU_HZ / 1000U),
		.block = block,
		.sending = (directions & IQB_SPEED_TO_HOST) != 0,
		.listening = (directions & IQB_SPEED_FROM_HOST) != 0,
		.errors_before = errors,
		.noise = 1,
	};
	return IQB_OK;
}

static void receive(struct iqb_speed *s, uint64_t now, const struct iqb_message *m)
{
	uint32_t count;

	if (!s->listening || m->bytes < IQB_SPEED_BLOCK_MIN) return;
	count = (uint32_t)iqb_get(m->payload, 4);
	if (s->blocks == 0) {
		s->first = now;
		s->lost = count;
	} else {
		const uint64_t gap = now - s->last;

		s->lost = count - s->blocks;
		s->bytes += m->bytes + IQB_FRAME_OVERHEAD;
		if (gap > s->longest) s->longest = (uint32_t)gap;
	}
	s->last = now;
	s->blocks++;
}

static uint32_t status(const struct iqb_speed *s, const struct iqb_message *m, uint8_t *frame)
{
	uint8_t *begin = frame + IQB_FRAME_HEADER, *p = begin;

	p = iqb_put(p, s->sending, 4);
	p = iqb_put(p, s->sent, 4);
	p = iqb_put(p, s->blocks, 4);
	p = iqb_put(p, s->lost, 4);
	p = iqb_put(p, s->errors, 4);
	p = iqb_put(p, s->longest, 4);
	p = iqb_put(p, s->bytes, 8);
	p = iqb_put(p, s->last - s->first, 8);
	return iqb_seal(frame, IQB_SPEED_STATUS | IQB_REPLY, m->sequence, (uint32_t)(p - begin));
}

bool iqb_speed_message(struct iqb_speed *s, uint64_t now, uint32_t parser_errors, const struct iqb_message *m,
		       uint8_t *frame, uint32_t *reply)
{
	*reply = 0;
	switch (m->type) {
	case IQB_SPEED_START: *reply = iqb_build_result(frame, m, start(s, now, parser_errors, m)); return true;
	case IQB_SPEED_STATUS:
		s->errors = parser_errors - s->errors_before;
		*reply = status(s, m, frame);
		return true;
	case IQB_SPEED_DATA: receive(s, now, m); return true;
	default: return false;
	}
}

uint32_t iqb_idle_message(struct iqb_board *board, struct iqb_speed *s, uint64_t now, uint32_t parser_errors,
			  const struct iqb_message *m, uint8_t *frame)
{
	uint32_t reply;

	if (iqb_speed_message(s, now, parser_errors, m, frame, &reply)) return reply;
	switch (m->type) {
	case IQB_INFO: return iqb_build_info(frame, m, board);
	case IQB_SET_ROLE: return iqb_build_result(frame, m, iqb_set_role(board, m));
	default: return iqb_build_result(frame, m, IQB_BAD_MESSAGE);
	}
}

uint32_t iqb_speed_next(struct iqb_speed *s, uint64_t now, uint8_t *frame)
{
	uint8_t *p = frame + IQB_FRAME_HEADER;

	if (s->sending && now >= s->until) s->sending = false;
	if (!s->sending) return 0;
	iqb_put(p, s->sent++, 4);
	/* Noise-like bytes, because USB inserts extra bits into long runs of ones. */
	for (uint32_t n = 4; n < s->block; n += 4) {
		s->noise = s->noise * 1664525U + 1013904223U;
		iqb_put(p + n, s->noise ^ s->noise >> 16, 4);
	}
	return iqb_seal(frame, IQB_SPEED_DATA, 0, s->block);
}
