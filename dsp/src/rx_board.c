/* SPDX-License-Identifier: Apache-2.0 */
#include <string.h>

#include "iqb_rx.h"

#define CONFIG_BYTES 12U
#define RECORD_BYTES 16U
#define BLOCK_HEADER 16U
#define UPLOAD_HEADER 20U
#define UPLOAD_SAMPLES ((IQB_PAYLOAD_MAX - UPLOAD_HEADER) / 2U)
#define BLOCK_SAMPLES_MAX 512U
#define BLOCKS_PER_SECOND 500U
#define HOST_SILENCE_CYCLES (2ULL * IQB_CPU_HZ)

static uint32_t block_samples(uint32_t wire_hz)
{
	const uint32_t n = wire_hz / BLOCKS_PER_SECOND / IQB_RX_CHUNK * IQB_RX_CHUNK;

	return n > BLOCK_SAMPLES_MAX ? BLOCK_SAMPLES_MAX : n;
}

static enum iqb_result configure(struct iqb_rx_board *b, const struct iqb_message *m)
{
	const uint8_t *p = m->payload;
	struct iqb_rx_config c;

	const bool recording = m->type == IQB_RECORD;
	uint32_t record = 0;

	if (m->bytes != (recording ? RECORD_BYTES : CONFIG_BYTES)) return IQB_BAD_MESSAGE;
	c.wire_hz = (uint32_t)iqb_get(p, 4);
	c.lo_hz = (uint32_t)iqb_get(p + 4, 4);
	c.gain = p[8];
	c.digital = p[9];
	c.stream = p[10];
	c.mix = (int8_t)p[11];
	if (recording) {
		record = (uint32_t)iqb_get(p + CONFIG_BYTES, 4);
		if (c.wire_hz != IQB_RX_MID_HZ || record == 0 || record > IQB_RECORD_SAMPLES_MAX || record % IQB_RX_BLOCK) {
			return IQB_BAD_MESSAGE;
		}
		if (b->store == NULL) return IQB_NO_MEMORY;
	} else if (iqb_rx2_size(c.wire_hz).taps == 0) {
		return IQB_BAD_MESSAGE;
	}
	if (!iqb_carrier_valid(c.lo_hz) || c.gain > IQB_RX_GAIN_MAX || c.digital > IQB_RX_DIGITAL_MAX ||
	    c.mix > IQB_RX_MIX_MAX || c.mix < -IQB_RX_MIX_MAX) {
		return IQB_BAD_MESSAGE;
	}
	b->config = c;
	b->record = record;
	b->uploading = false;
	b->wanted = b->changed = true;
	b->request = m->sequence;
	return IQB_OK;
}

static uint32_t put_status(const struct iqb_rx_board *b, const struct iqb_sync *sync, uint32_t parser_errors, uint8_t sequence,
			   uint8_t *frame)
{
	uint8_t *begin = frame + IQB_FRAME_HEADER, *p = begin;

	*p++ = (uint8_t)b->state;
	*p++ = sync->good >= IQB_SYNC_LOCK_PULSES ? 1U + sync->labeled : 0U;
	*p++ = b->request;
	*p++ = b->wanted;
	p = iqb_put(p, (uint32_t)b->result, 4);
	p = iqb_put(p, b->restarts, 4);
	p = iqb_put(p, b->dropped, 4);
	p = iqb_put(p, sync->rejected, 4);
	p = iqb_put(p, (uint32_t)iqb_sync_ppb(sync), 4);
	p = iqb_put(p, b->worst, 4);
	p = iqb_put(p, parser_errors, 4);
	return iqb_seal(frame, IQB_STATUS | IQB_REPLY, sequence, (uint32_t)(p - begin));
}

uint32_t iqb_rx_message(struct iqb_rx_board *b, const struct iqb_sync *sync, uint64_t now, uint32_t parser_errors,
			const struct iqb_message *m, uint8_t *frame)
{
	enum iqb_result result;
	uint32_t reply;

	b->heard = now;
	switch (m->type) {
	case IQB_INFO: return iqb_build_info(frame, m, &b->board);
	case IQB_STATUS: return put_status(b, sync, parser_errors, m->sequence, frame);
	case IQB_SET_ROLE:
		result = iqb_set_role(&b->board, m);
		if (b->board.leaving) b->wanted = b->uploading = false;
		return iqb_build_result(frame, m, result);
	case IQB_CONFIG:
	case IQB_RECORD: return iqb_build_result(frame, m, configure(b, m));
	case IQB_STOP:
		b->wanted = b->uploading = false;
		b->request = m->sequence;
		return iqb_build_result(frame, m, IQB_OK);
	default:
		if (!b->wanted && iqb_speed_message(&b->speed, now, parser_errors, m, frame, &reply)) return reply;
		return iqb_build_result(frame, m, IQB_BAD_MESSAGE);
	}
}

void iqb_rx_poll(struct iqb_rx_board *b, uint64_t now)
{
	if (now - b->heard > HOST_SILENCE_CYCLES) b->wanted = b->uploading = false;
}

void iqb_rx_begin(struct iqb_rx_board *b, struct iqb_rx_front *f, const struct iqb_sync *sync, uint64_t epoch)
{
	b->next = iqb_rx_front_first(f, sync, epoch);
	b->held = b->stored = 0;
	b->state = IQB_RX_RUNNING;
}

/* In mHz, because a step of 1 Hz between blocks is visible in a delay measurement. */
static int32_t lo_offset(const struct iqb_rx_board *b, const struct iqb_sync *sync)
{
	/* The crystals drift apart after the LO was set. */
	const int64_t ppt = iqb_sync_ppt(sync), drift = ppt - b->applied_ppb * 1000LL;
	const int64_t mix_hz = b->config.mix * IQB_RX_MIX_HZ;

	return (int32_t)((b->lo_offset_hz + mix_hz) * 1000 + (drift * b->config.lo_hz + mix_hz * ppt) / 1000000000);
}

static int record(struct iqb_rx_board *b, struct iqb_rx_front *f, const struct iqb_sync *sync)
{
	if (b->stored >= b->record) return 0;
	if (!iqb_rx_front_block(f, b->config.digital, b->store + 2U * b->stored)) return 0;
	b->stored += IQB_RX_BLOCK;
	if (b->stored == (b->record / IQB_RX_BLOCK + 1U) / 2U * IQB_RX_BLOCK) {
		b->record_lo_mhz = lo_offset(b, sync);
		b->record_ppb = iqb_sync_ppb(sync);
	}
	if (b->stored == b->record) {
		b->wanted = false;
		b->uploading = true;
		b->uploaded = 0;
	}
	return 1;
}

uint32_t iqb_rx_upload(struct iqb_rx_board *b, uint8_t *frame)
{
	const uint32_t left = b->record - b->uploaded, n = left < UPLOAD_SAMPLES ? left : UPLOAD_SAMPLES;
	uint8_t *p = frame + IQB_FRAME_HEADER;

	if (!b->uploading) return 0;
	p = iqb_put(p, b->uploaded, 4);
	p = iqb_put(p, b->record, 4);
	p = iqb_put(p, (uint32_t)b->record_lo_mhz, 4);
	p = iqb_put(p, (uint32_t)b->record_ppb, 4);
	p = iqb_put(p, b->config.stream, 4);
	memcpy(p, b->store + 2U * b->uploaded, 2U * n);
	b->uploaded += n;
	b->uploading = b->uploaded < b->record;
	return iqb_seal(frame, IQB_RECORDED, 0, UPLOAD_HEADER + 2U * n);
}

int iqb_rx_work(struct iqb_rx_board *b, struct iqb_rx_front *f, const struct iqb_sync *sync, uint64_t epoch,
		uint32_t *bytes)
{
	uint8_t *payload = b->frame + IQB_FRAME_HEADER;
	int ret;

	*bytes = 0;
	if (b->record) return record(b, f, sync);
	ret = iqb_rx_front_chunk(f, sync, epoch, b->next, b->config.digital,
				 (int8_t *)payload + BLOCK_HEADER + 2U * b->held);
	if (ret <= 0) return ret;
	b->next += IQB_RX_CHUNK;
	b->held += IQB_RX_CHUNK;
	if (b->held >= block_samples(b->config.wire_hz)) {
		uint8_t *p = iqb_put(payload, b->next - b->held, 8);

		p = iqb_put(p, (uint32_t)lo_offset(b, sync), 4);
		*p++ = b->config.stream;
		*p++ = b->config.digital;
		iqb_put(p, 0, 2);
		*bytes = iqb_seal(b->frame, IQB_RX_SAMPLES, 0, BLOCK_HEADER + 2U * b->held);
		b->held = 0;
	}
	return 1;
}
