/* SPDX-License-Identifier: Apache-2.0 */
#include <string.h>

#include "iqb_tx.h"

#ifdef ESP_PLATFORM
#include "esp_attr.h"
#define FIR iqb_fir_pie
#define TX2 iqb_tx2_pie
#define MIX iqb_mix_pie
#else
#define IRAM_ATTR
#define FIR iqb_fir_c
#define TX2 iqb_tx2_c
#define MIX iqb_mix_c
#endif

#define MASK (IQB_TX_QUEUE - 1U)
#define MID_SAMPLES 328U
#define PPB         1000000000ULL

_Static_assert(MID_SAMPLES % 8U == 0, "the mixer takes groups of 8");
_Static_assert(8U * IQB_TX_MIX_GROUPS % IQB_TX_MIX_PERIOD == 0, "each part of a slot starts at the same phase");

static IRAM_ATTR void advance(struct iqb_tx_queue *q, uint64_t next)
{
	uint64_t count;

	if (next <= q->next) return;
	count = next - q->next;
	if (count >= IQB_TX_QUEUE) {
		memset(q->iq, 0, sizeof(q->iq));
	} else {
		const uint32_t at = (uint32_t)q->next & MASK, n = (uint32_t)count;
		const uint32_t first = IQB_TX_QUEUE - at < n ? IQB_TX_QUEUE - at : n;

		memset(q->iq + 2U * at, 0, 2U * first);
		memset(q->iq, 0, 2U * (n - first));
	}
	q->next = next;
}

static IRAM_ATTR uint64_t first_needed(const struct iqb_tx_render *r)
{
	const uint64_t step = (uint64_t)r->step.whole << 32 | r->step.frac;

	return r->at.whole - ((IQB_TX2_HIST * step + step / 2U) >> 32) - 1U - IQB_FIR_BEFORE(IQB_TX1_TAPS);
}

void iqb_tx_render_start(struct iqb_tx_render *r, struct iqb_tx_queue *q, const struct iqb_tx_config *c, uint64_t start)
{
	const uint64_t per_sample = IQB_TICKS_PER_SAMPLE(c->wire_hz) * (PPB + (uint64_t)(int64_t)c->crystal_ppb);
	const struct iqb_ratio step = iqb_ratio(IQB_CPU_HZ / IQB_TX_MID_HZ, PPB, per_sample);

	r->at = iqb_ratio(start, PPB, per_sample);
	r->slot = iqb_ratio(IQB_SLOT_CYCLES, PPB, per_sample);
	r->step = (struct iqb_position){(uint32_t)step.whole, (uint32_t)(step.frac >> 32)};
	r->half = 0;
	r->turn = 0;
	if (r->mix != c->mix) iqb_tx_mix_design(r->mixer, c->mix);
	r->mix = c->mix;
	memset(q->iq, 0, sizeof(q->iq));
	IQB_TX_ENTER();
	q->next = q->limit = first_needed(r);
	q->open = false;
	q->discarding = true;
	IQB_TX_EXIT();
}

static IRAM_ATTR void mix(const struct iqb_tx_render *r, struct iqb_tx2_rails *rails)
{
	const int16_t *table = r->mixer + r->turn % 8U * IQB_TX_MIX_ROW + r->turn / 8U * 16U;

	for (uint32_t at = 0; at < MID_SAMPLES; at += 8U * IQB_TX_MIX_GROUPS) {
		const uint32_t left = (MID_SAMPLES - at) / 8U;

		MIX(rails->i + at, rails->q + at, table, left < IQB_TX_MIX_GROUPS ? left : IQB_TX_MIX_GROUPS);
	}
}

IRAM_ATTR void iqb_tx_render_slot(struct iqb_tx_render *r, struct iqb_tx_queue *q, struct iqb_tx_slot *out)
{
	const uint64_t step = (uint64_t)r->step.whole << 32 | r->step.frac;
	const uint64_t back = IQB_TX2_HIST * step + (r->half ? step / 2U : 0U);
	const uint64_t reach = IQB_FIR_BEFORE(IQB_TX1_TAPS);
	const uint64_t at = (r->at.whole << 32) + (r->at.frac >> 32) - back;
	const uint64_t first = first_needed(r);
	struct iqb_fir_job job = {.i = r->i, .q = r->q, .out_i = out->rails.i, .out_q = out->rails.q, .table = r->table,
				  .nout = MID_SAMPLES, .groups = IQB_TX1_TAPS / 8U, .phases = IQB_TX1_PHASES,
				  .step = r->step};
	uint32_t count;

	/* Bits 63:32 of at are the low half of the wire position, so that is subtracted modulo 2^32. */
	job.pos.whole = (uint32_t)(at >> 32) - (uint32_t)reach - (uint32_t)first;
	job.pos.frac = (uint32_t)at;
	count = (uint32_t)((((uint64_t)job.pos.whole << 32 | job.pos.frac) + MID_SAMPLES * step) >> 32) + IQB_TX1_TAPS + 1U;
	for (uint32_t n = 0; n < count; n++) {
		const uint32_t from = 2U * ((uint32_t)(first + n) & MASK);

		r->i[n] = (int16_t)(q->iq[from] * 256);
		r->q[n] = (int16_t)(q->iq[from + 1U] * 256);
	}
	FIR(&job);
	if (r->mix) mix(r, &out->rails);
	/* A slot has 312.5 samples. */
	r->turn = (r->turn + IQB_SLOT_DAC / IQB_TX2_RATIO + r->half) % IQB_TX_MIX_PERIOD;
	out->half = r->half;
	r->half ^= 1U;
	iqb_ratio_add(&r->at, &r->slot);
	if (q->open && q->end < first + count) {
		q->open = false;
		q->underflows++;
	}
	q->limit = first + count;
	advance(q, first_needed(r));
}

IRAM_ATTR void iqb_tx2_ring(uint32_t *ring, uint32_t at, const struct iqb_tx2_rails *rails, const struct iqb_tx2_step *steps,
			    uint32_t words, struct iqb_tx2_tail *tail, const struct iqb_tx2_table *table)
{
	uint32_t split[IQB_TX2_BLOCK] IQB_ALIGN16;

	while (words) {
		const uint32_t room = IQB_TX_RING - at, blocks = (words < room ? words : room) / IQB_TX2_BLOCK;
		uint32_t n = blocks * IQB_TX2_BLOCK;

		if (blocks) {
			TX2(ring + at, rails, steps, blocks, tail, table);
			steps += blocks;
		} else {
			n = words < IQB_TX2_BLOCK ? words : IQB_TX2_BLOCK;
			TX2(split, rails, steps, 1, tail, table);
			steps++;
			for (uint32_t k = 0; k < n; k++) ring[(at + k) % IQB_TX_RING] = split[k];
		}
		words -= n;
		at = (at + n) % IQB_TX_RING;
	}
}

#define BLOCK_HEADER 12U
#define BLOCK_START  1U
#define BLOCK_END    2U

static void put_block(struct iqb_tx_board *b, const struct iqb_message *m)
{
	struct iqb_tx_queue *q = &b->queue;
	const uint8_t *data = m->payload + BLOCK_HEADER;
	uint32_t count, flags;
	uint64_t first;

	if (m->bytes < BLOCK_HEADER || (m->bytes - BLOCK_HEADER) % 2U) {
		q->refused++;
		return;
	}
	first = iqb_get(m->payload, 8);
	flags = m->payload[8];
	count = (m->bytes - BLOCK_HEADER) / 2U;
	if (m->payload[9] != b->config.stream || !b->config.on_air || !b->wanted) return;
	IQB_TX_ENTER();
	if (flags & BLOCK_START) {
		q->discarding = first < q->limit;
		if (q->discarding) q->late++;
	}
	if (q->discarding) {
		IQB_TX_EXIT();
		return;
	}
	if (first + count > q->next + IQB_TX_QUEUE) {
		q->refused++;
		IQB_TX_EXIT();
		return;
	}
	if (first < q->limit) {
		const uint64_t passed = q->limit - first < count ? q->limit - first : count;

		data += 2U * passed;
		first += passed;
		count -= (uint32_t)passed;
	}
	for (uint32_t n = 0; n < count;) {
		const uint32_t at = (uint32_t)(first + n) & MASK;
		const uint32_t part = IQB_TX_QUEUE - at < count - n ? IQB_TX_QUEUE - at : count - n;

		memcpy(q->iq + 2U * at, data + 2U * n, 2U * part);
		n += part;
	}
	if (count) q->end = first + count;
	q->open = !(flags & BLOCK_END) && (count || q->open);
	IQB_TX_EXIT();
}

#define CONFIG_BYTES 16U
#define HOST_SILENCE_CYCLES (2ULL * IQB_CPU_HZ)
#define REPORT_CYCLES       (IQB_CPU_HZ / 200U)

static bool wire_rate_valid(uint32_t hz)
{
	return iqb_rx2_size(hz).taps != 0;
}

static enum iqb_result configure(struct iqb_tx_board *b, const struct iqb_message *m)
{
	const uint8_t *p = m->payload;
	struct iqb_tx_config c;

	if (m->bytes != CONFIG_BYTES) return IQB_BAD_MESSAGE;
	c.wire_hz = (uint32_t)iqb_get(p, 4);
	c.crystal_ppb = (int32_t)iqb_get(p + 4, 4);
	c.carrier_hz = (uint32_t)iqb_get(p + 8, 4);
	c.power_step = p[12];
	c.stream = p[13];
	c.on_air = p[14] != 0;
	c.mix = (int8_t)p[15];
	if (!wire_rate_valid(c.wire_hz) || !iqb_carrier_valid(c.carrier_hz) || c.power_step > IQB_TX_POWER_MAX ||
	    c.crystal_ppb > IQB_PPB_MAX || c.crystal_ppb < -IQB_PPB_MAX || c.mix > IQB_TX_MIX_MAX || c.mix < -IQB_TX_MIX_MAX) {
		return IQB_BAD_MESSAGE;
	}
	IQB_TX_ENTER();
	b->queue.open = false;
	b->queue.discarding = true;
	b->config = c;
	IQB_TX_EXIT();
	b->wanted = true;
	b->request = m->sequence;
	return IQB_OK;
}

static void stop(struct iqb_tx_board *b)
{
	b->wanted = false;
	b->queue.open = false;
}

static uint32_t put_status(struct iqb_tx_board *b, uint64_t now, uint32_t parser_errors, uint8_t type, uint8_t sequence,
			   uint8_t *frame)
{
	uint8_t *begin = frame + IQB_FRAME_HEADER, *p = begin;
	const int64_t mix_error_hz = (int64_t)b->config.mix * IQB_TX_MIX_HZ * b->config.crystal_ppb / (int64_t)PPB;
	uint64_t next, limit;

	IQB_TX_ENTER();
	next = b->queue.next;
	limit = b->queue.limit;
	IQB_TX_EXIT();
	b->reported = now;
	p = iqb_put(p, now, 8);
	p = iqb_put(p, limit, 8);
	p = iqb_put(p, next + IQB_TX_QUEUE, 8);
	*p++ = (uint8_t)__atomic_load_n(&b->state, __ATOMIC_ACQUIRE);
	*p++ = b->applied;
	*p++ = b->config.stream;
	*p++ = b->wanted;
	p = iqb_put(p, (uint32_t)(b->lo_offset_hz + (int32_t)mix_error_hz), 4);
	p = iqb_put(p, (uint32_t)b->result, 4);
	p = iqb_put(p, b->queue.underflows, 4);
	p = iqb_put(p, b->queue.late, 4);
	p = iqb_put(p, b->queue.refused, 4);
	p = iqb_put(p, parser_errors, 4);
	p = iqb_put(p, b->skipped + b->late_slots, 4);
	p = iqb_put(p, b->missed_pulses, 4);
	p = iqb_put(p, b->worst[0], 4);
	p = iqb_put(p, b->worst[1], 4);
	return iqb_seal(frame, type, sequence, (uint32_t)(p - begin));
}

uint32_t iqb_tx_message(struct iqb_tx_board *b, uint64_t now, uint32_t parser_errors, const struct iqb_message *m,
			uint8_t *frame)
{
	enum iqb_result result;
	uint32_t reply;

	b->heard = now;
	switch (m->type) {
	case IQB_TX_SAMPLES: put_block(b, m); return 0;
	case IQB_INFO: return iqb_build_info(frame, m, &b->board);
	case IQB_STATUS: return put_status(b, now, parser_errors, IQB_STATUS | IQB_REPLY, m->sequence, frame);
	case IQB_SET_ROLE:
		result = iqb_set_role(&b->board, m);
		if (b->board.leaving) stop(b);
		return iqb_build_result(frame, m, result);
	case IQB_CONFIG: return iqb_build_result(frame, m, configure(b, m));
	case IQB_SAVE_CRYSTAL:
		result = b->wanted || __atomic_load_n(&b->state, __ATOMIC_ACQUIRE) != IQB_TX_STOPPED
				 ? IQB_WRONG_STATE
				 : iqb_save_crystal(&b->board, m);
		return iqb_build_result(frame, m, result);
	case IQB_STOP:
		stop(b);
		b->request = m->sequence;
		return iqb_build_result(frame, m, IQB_OK);
	default:
		if (!b->wanted && iqb_speed_message(&b->speed, now, parser_errors, m, frame, &reply)) return reply;
		return iqb_build_result(frame, m, IQB_BAD_MESSAGE);
	}
}

uint32_t iqb_tx_poll(struct iqb_tx_board *b, uint64_t now, uint32_t parser_errors, bool room, uint8_t *frame)
{
	if (b->wanted && now - b->heard > HOST_SILENCE_CYCLES) stop(b);
	if (!room) return 0;
	if (b->wanted && now - b->reported >= REPORT_CYCLES) {
		return put_status(b, now, parser_errors, IQB_TX_REPORT, 0, frame);
	}
	return b->wanted ? 0 : iqb_speed_next(&b->speed, now, frame);
}
