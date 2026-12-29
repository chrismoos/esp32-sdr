/* SPDX-License-Identifier: Apache-2.0 */
/* Both boards on their ports with their converters, crystals and the path between them, advanced by one transmit slot at a time. */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "iqb_rx.h"
#include "iqb_tx.h"

#define PI            3.14159265358979323846
#define RING_WORDS    16384U
#define LEAD_SLOTS    2U
#define RESTART_SLOTS 16U
#define NOISE_TABLE   65536U
#define HISTORY       (4U * IQB_SLOT_DAC)
#define OUT_BYTES     (64U * IQB_FRAME_MAX)
#define UNIT_SLOTS 2U
#define UPLOADS_PER_SLOT 2U

#define USB_QUEUE_BYTES 4096U

struct pair_options {
	double tx_ppb, rx_ppb;
	double delay_s;           /* from DAC to ADC */
	double gain;              /* ADC units per DAC unit */
	double noise;             /* ADC units RMS per rail */
	uint8_t pulse_connected;
};

struct pair_signal {
	const float *iq;          /* in ADC units */
	size_t samples;
	double rate_hz, carrier_hz;
};

struct port {
	struct iqb_board board;
	struct iqb_parser parser;
	struct iqb_speed speed;
};

struct output {
	uint8_t data[OUT_BYTES];
	uint32_t bytes;
};

struct pair {
	struct pair_options o;
	struct pair_signal signal;
	struct iqb_tx_board tx;
	struct iqb_tx_render render;
	struct iqb_tx2_table table;
	struct iqb_tx2_plan plan[2];
	struct iqb_parser tx_parser, rx_parser;
	struct port ports[2];
	uint8_t rx_port;          /* the one that uses rx */
	struct output tx_out, rx_out, idle_out[2];
	uint64_t slot;            /* transmit cycles are slot * IQB_SLOT_CYCLES */
	uint64_t stream_slot;
	uint32_t rendered;
	uint8_t begun;
	bool streaming, on_air;
	uint64_t pulse_frame;
	float dac[2][HISTORY];
	double tx_hz, rx_hz;

	struct iqb_rx_board rx;
	struct iqb_rx_front front;
	struct iqb_sync sync;
	uint32_t ring[RING_WORDS] IQB_ALIGN16;
	bool capturing;
	uint64_t epoch, sample, unit_sample;
	double epoch_s;
	uint32_t ring_origin, seed;
	float noise[NOISE_TABLE];
};

#define RX_LOCAL_START 123456789.0

static double slot_seconds(const struct pair *p, double slot)
{
	return slot * IQB_SLOT_CYCLES / (IQB_CPU_HZ * (1.0 + p->o.tx_ppb * 1e-9));
}

static double local_at(const struct pair *p, double s)
{
	return RX_LOCAL_START + s * IQB_CPU_HZ * (1.0 + p->o.rx_ppb * 1e-9);
}

static uint32_t rnd(struct pair *p)
{
	p->seed ^= p->seed << 13;
	p->seed ^= p->seed >> 17;
	p->seed ^= p->seed << 5;
	return p->seed;
}

static bool save_crystal(int32_t ppb)
{
	(void)ppb;
	return true;
}

struct pair *pair_new(const struct pair_options *o, const struct pair_signal *signal)
{
	struct pair *p = aligned_alloc(16, (sizeof(*p) + 15U) & ~(size_t)15U);

	if (!p) return NULL;
	memset(p, 0, sizeof(*p));
	p->o = *o;
	if (signal) p->signal = *signal;
	p->rx.store = malloc(2U * IQB_RECORD_SAMPLES_MAX);
	p->seed = 1;
	for (uint8_t n = 0; n < 2; n++) p->ports[n].board = (struct iqb_board){.serial = {n + 1U}, .firmware = "simulated", .save_crystal = save_crystal};
	p->slot = 32000;
	iqb_tx1_design(p->render.table);
	iqb_tx2_design(&p->table);
	iqb_tx2_plan(&p->plan[0], 0);
	iqb_tx2_plan(&p->plan[1], 1);
	for (uint32_t n = 0; n < NOISE_TABLE; n++) {
		const double u = (rnd(p) + 1.0) / 4294967297.0, v = rnd(p) / 4294967296.0;

		p->noise[n] = (float)(sqrt(-2.0 * log(u)) * cos(2.0 * PI * v));
	}
	return p;
}

void pair_free(struct pair *p)
{
	free(p->rx.store);
	free(p);
}

static void queue(struct output *out, const uint8_t *frame, uint32_t bytes)
{
	if (out->bytes + bytes > OUT_BYTES) return;
	memcpy(out->data + out->bytes, frame, bytes);
	out->bytes += bytes;
}

static uint64_t tx_now(const struct pair *p)
{
	return p->slot * IQB_SLOT_CYCLES;
}

static uint64_t rx_now(const struct pair *p)
{
	return (uint64_t)local_at(p, slot_seconds(p, (double)p->slot));
}

static void feed_tx(struct pair *p, const uint8_t *in, size_t bytes)
{
	uint8_t frame[IQB_FRAME_MAX];
	struct iqb_message m;

	while (iqb_parse(&p->tx_parser, &in, &bytes, &m)) {
		queue(&p->tx_out, frame, iqb_tx_message(&p->tx, tx_now(p), p->tx_parser.errors, &m, frame));
	}
}

static void feed_rx(struct pair *p, const uint8_t *in, size_t bytes)
{
	uint8_t frame[IQB_FRAME_MAX];
	struct iqb_message m;

	while (iqb_parse(&p->rx_parser, &in, &bytes, &m)) {
		queue(&p->rx_out, frame, iqb_rx_message(&p->rx, &p->sync, rx_now(p), p->rx_parser.errors, &m, frame));
	}
}

static void feed_idle(struct pair *p, uint8_t n, const uint8_t *in, size_t bytes)
{
	struct port *port = &p->ports[n];
	const uint8_t before = port->board.role;
	uint8_t frame[IQB_FRAME_MAX];
	struct iqb_message m;

	while (iqb_parse(&port->parser, &in, &bytes, &m)) {
		queue(&p->idle_out[n], frame, iqb_idle_message(&port->board, &port->speed, tx_now(p), port->parser.errors, &m, frame));
	}
	if (port->board.role == before) return;
	if (port->board.role == IQB_ROLE_TX) p->tx.board = port->board;
	if (port->board.role == IQB_ROLE_RX) {
		p->rx.board = port->board;
		p->rx_port = n;
	}
	/* The wire connects the outputs of two transmit boards. */
	if (port->board.role == IQB_ROLE_TX && p->ports[!n].board.role == IQB_ROLE_TX) abort();
}

void pair_feed(struct pair *p, uint8_t port, const uint8_t *in, size_t bytes)
{
	switch (p->ports[port].board.role) {
	case IQB_ROLE_TX: feed_tx(p, in, bytes); break;
	case IQB_ROLE_RX:
		if (port == p->rx_port) {
			feed_rx(p, in, bytes);
			break;
		}
		/* fall through */
	default: feed_idle(p, port, in, bytes); break;
	}
}

static size_t take(struct output *out, uint8_t *data)
{
	const uint32_t bytes = out->bytes;

	memcpy(data, out->data, bytes);
	out->bytes = 0;
	return bytes;
}

static struct output *output(struct pair *p, uint8_t port)
{
	const uint8_t role = p->ports[port].board.role;

	if (p->idle_out[port].bytes) return &p->idle_out[port];
	if (role == IQB_ROLE_TX) return &p->tx_out;
	return role == IQB_ROLE_RX && port == p->rx_port ? &p->rx_out : &p->idle_out[port];
}

size_t pair_take(struct pair *p, uint8_t port, uint8_t *data)
{
	return take(output(p, port), data);
}

static void restart_boards(struct pair *p)
{
	for (uint8_t n = 0; n < 2; n++) {
		struct iqb_board *board = &p->ports[n].board;
		int8_t *const store = p->rx.store;

		if (!(board->role == IQB_ROLE_TX && p->tx.board.leaving && !p->streaming) &&
		    !(board->role == IQB_ROLE_RX && n == p->rx_port && p->rx.board.leaving && !p->capturing) &&
		    !board->leaving) {
			continue;
		}
		if (output(p, n)->bytes) continue;
		if (board->role == IQB_ROLE_TX) {
			board->crystal_known = p->tx.board.crystal_known;
			board->crystal_ppb = p->tx.board.crystal_ppb;
			p->tx = (struct iqb_tx_board){0};
		} else if (n == p->rx_port) {
			p->rx = (struct iqb_rx_board){.store = store};
			iqb_sync_reset(&p->sync);
		}
		board->role = IQB_ROLE_NONE;
		board->leaving = false;
	}
}

static void play(struct pair *p, uint64_t slot)
{
	static _Thread_local uint32_t words[IQB_TX2_WORDS] IQB_ALIGN16;
	static _Thread_local struct iqb_tx_slot in;
	const uint32_t at = (uint32_t)(slot % (HISTORY / IQB_SLOT_DAC)) * IQB_SLOT_DAC;
	struct iqb_tx2_tail tail;

	iqb_tx_render_slot(&p->render, &p->tx.queue, &in);
	p->rendered++;
	if (!p->on_air || !p->capturing) {
		memset(p->dac[0] + at, 0, IQB_SLOT_DAC * sizeof(float));
		memset(p->dac[1] + at, 0, IQB_SLOT_DAC * sizeof(float));
		return;
	}
	iqb_tx2_tail(&tail, &in.rails, &p->table, &p->plan[in.half].before);
	iqb_tx2_c(words, &in.rails, p->plan[in.half].block, IQB_TX2_BLOCKS, &tail, &p->table);
	for (uint32_t n = 0; n < IQB_SLOT_DAC; n++) {
		p->dac[0][at + n] = (float)((int32_t)(words[n] << 22) >> 22);
		p->dac[1][at + n] = (float)((int32_t)(words[n] << 12) >> 22);
	}
}

static void silence(struct pair *p, uint64_t slot)
{
	const uint32_t at = (uint32_t)(slot % (HISTORY / IQB_SLOT_DAC)) * IQB_SLOT_DAC;

	memset(p->dac[0] + at, 0, IQB_SLOT_DAC * sizeof(float));
	memset(p->dac[1] + at, 0, IQB_SLOT_DAC * sizeof(float));
}

/* The oscillator reaches multiples of 30 MHz / 65536, of which the lower carriers use 5/6. */
static double tuned_hz(uint32_t hz)
{
	const double step = 30e6 / 65536.0 * (hz < 2210000000U ? 5.0 / 6.0 : 1.0);

	return round(hz / step) * step;
}

static void transmit(struct pair *p)
{
	struct iqb_tx_board *b = &p->tx;
	const struct iqb_tx_config *c = &b->config;

	if (p->streaming && (!b->wanted || b->request != p->begun)) {
		p->streaming = false;
		b->state = IQB_TX_STOPPED;
		for (uint32_t n = 0; n <= LEAD_SLOTS; n++) silence(p, p->slot + n);
	}
	if (!p->streaming && b->wanted && b->state == IQB_TX_STOPPED) {
		b->state = IQB_TX_STARTING;
		p->begun = b->request;
		p->stream_slot = p->slot + RESTART_SLOTS;
	}
	if (b->state == IQB_TX_STARTING && p->slot + LEAD_SLOTS == p->stream_slot) {
		const uint64_t start = p->stream_slot * IQB_SLOT_CYCLES;
		const uint32_t wanted = c->on_air ? c->carrier_hz : IQB_TX_PARK_HZ;

		if (b->request != p->begun) {
			b->state = IQB_TX_STOPPED;
			return;
		}
		p->on_air = c->on_air;
		p->tx_hz = tuned_hz(wanted) * (1.0 + (p->o.tx_ppb - c->crystal_ppb) * 1e-9);
		b->lo_offset_hz = (int32_t)lrint(tuned_hz(wanted) - wanted);
		iqb_tx_render_start(&p->render, &b->queue, c, start);
		p->pulse_frame = iqb_cycle_frame(start, c->crystal_ppb) + 1U;
		p->rendered = 0;
		play(p, p->stream_slot);
		p->streaming = true;
		b->applied = c->stream;
		b->state = IQB_TX_RUNNING;
		return;
	}
	if (p->streaming) {
		play(p, p->slot + LEAD_SLOTS);
	} else {
		silence(p, p->slot + LEAD_SLOTS);
	}
}

static void pulse(struct pair *p)
{
	const uint64_t start = tx_now(p);
	const int32_t ppb = p->tx.config.crystal_ppb;

	while (p->streaming && p->slot >= p->stream_slot) {
		const uint64_t cycle = iqb_frame_cycle(p->pulse_frame, ppb);
		const uint32_t rest = (uint32_t)(cycle % IQB_CYCLES_PER_PULSE_TICK);
		const uint64_t edge = cycle + IQB_PULSE_DELAY_CYCLES - rest;

		if (cycle >= start + IQB_SLOT_CYCLES) break;
		if (p->o.pulse_connected) {
			const double local = local_at(p, slot_seconds(p, (double)edge / IQB_SLOT_CYCLES));

			iqb_sync_pulse(&p->sync, (uint64_t)local / IQB_CYCLES_PER_PULSE_TICK * IQB_CYCLES_PER_PULSE_TICK,
				       iqb_label_width(p->pulse_frame, rest));
		}
		p->pulse_frame++;
	}
}

struct oscillator {
	double c, s, cr, ci;
};

static struct oscillator oscillator(double hz, double begin_s, double rate_hz)
{
	const double turns = fmod(hz * begin_s, 1.0) * 2.0 * PI, by = 2.0 * PI * hz / rate_hz;

	return (struct oscillator){cos(turns), sin(turns), cos(by), sin(by)};
}

static void turn(struct oscillator *o)
{
	const double next = o->c * o->cr - o->s * o->ci;

	o->s = o->s * o->cr + o->c * o->ci;
	o->c = next;
}

static void capture(struct pair *p)
{
	const double end_s = slot_seconds(p, (double)p->slot + 1.0);
	const double adc_hz = IQB_ADC_HZ * (1.0 + p->o.rx_ppb * 1e-9), dac_hz = IQB_DAC_HZ * (1.0 + p->o.tx_ppb * 1e-9);
	const uint64_t end = (uint64_t)((end_s - p->epoch_s) * adc_hz);
	const double hz = p->tx_hz - p->rx_hz;
	const double begin_s = p->epoch_s + (double)p->sample / adc_hz;
	const bool heard = p->signal.iq && fabs(p->signal.carrier_hz - p->rx_hz) < adc_hz / 2.0;
	const struct pair_signal *other = &p->signal;
	const double other_step = other->rate_hz / adc_hz;
	double other_at = heard ? fmod(begin_s * other->rate_hz, (double)other->samples) : 0.0;
	struct oscillator own = oscillator(hz, begin_s, adc_hz);
	struct oscillator mixer = oscillator(other->carrier_hz - p->rx_hz, begin_s, adc_hz);
	const double dac_step = dac_hz / adc_hz;
	double dac_at = (begin_s - p->o.delay_s) * dac_hz;
	uint32_t noise_at = rnd(p);

	for (; p->sample < end; p->sample++, dac_at += dac_step) {
		const uint64_t whole = (uint64_t)dac_at;
		const float part = (float)(dac_at - (double)whole);
		const uint32_t a = (uint32_t)(whole % HISTORY), b = a + 1U == HISTORY ? 0 : a + 1U;
		const float x = p->dac[0][a] + part * (p->dac[0][b] - p->dac[0][a]);
		const float y = p->dac[1][a] + part * (p->dac[1][b] - p->dac[1][a]);
		double i = (x * own.c - y * own.s) * p->o.gain + p->noise[noise_at++ % NOISE_TABLE] * p->o.noise;
		double q = (x * own.s + y * own.c) * p->o.gain + p->noise[noise_at++ % NOISE_TABLE] * p->o.noise;
		int32_t vi, vq;

		turn(&own);
		if (heard) {
			const size_t at = (size_t)other_at, next = at + 1U < other->samples ? at + 1U : 0;
			const double within = other_at - (double)at;
			const double u = other->iq[2U * at] * (1.0 - within) + other->iq[2U * next] * within;
			const double v = other->iq[2U * at + 1U] * (1.0 - within) + other->iq[2U * next + 1U] * within;

			i += u * mixer.c - v * mixer.s;
			q += u * mixer.s + v * mixer.c;
			turn(&mixer);
			other_at += other_step;
			if (other_at >= (double)other->samples) other_at -= (double)other->samples;
		}
		vi = (int32_t)lrint(fmin(fmax(i, -512.0), 511.0));
		vq = (int32_t)lrint(fmin(fmax(q, -512.0), 511.0));

		p->ring[(p->ring_origin + p->sample) % RING_WORDS] = ((uint32_t)vi & 0x3ffU) << 10 | ((uint32_t)vq & 0x3ffU);
	}
}

static void receive(struct pair *p)
{
	struct iqb_rx_board *b = &p->rx;
	const uint64_t now = rx_now(p);

	iqb_rx_poll(b, now);
	if (p->capturing && (!b->wanted || b->changed || !iqb_sync_usable(&p->sync, now))) {
		if (b->wanted && !b->changed) b->restarts++;
		p->capturing = false;
		b->state = IQB_RX_STOPPED;
	}
	if (!p->capturing && b->wanted) {
		b->state = IQB_RX_STARTING;
		if (!iqb_sync_usable(&p->sync, now)) return;
		b->changed = false;
		b->applied_ppb = iqb_sync_ppb(&p->sync);
		b->lo_offset_hz = (int32_t)lrint(tuned_hz(b->config.lo_hz) - b->config.lo_hz);
		p->rx_hz = tuned_hz(b->config.lo_hz) * (1.0 + (p->o.rx_ppb - b->applied_ppb) * 1e-9);
		iqb_rx_front_start(&p->front, b->config.wire_hz, b->config.mix);
		p->epoch_s = slot_seconds(p, (double)p->slot) + 1e-9 * (rnd(p) % 1000U);
		p->epoch = (uint64_t)local_at(p, p->epoch_s);
		p->ring_origin = rnd(p) % RING_WORDS;
		p->sample = p->unit_sample = 0;
		iqb_rx_begin(b, &p->front, &p->sync, p->epoch);
		p->capturing = true;
	}
	if (!p->capturing) return;
	capture(p);
	if (p->slot % UNIT_SLOTS) return;
	iqb_rx_front_add(&p->front, p->ring, RING_WORDS, (uint32_t)((p->ring_origin + p->unit_sample) % RING_WORDS),
			 (uint32_t)(p->sample - p->unit_sample), p->unit_sample);
	p->unit_sample = p->sample;
	for (;;) {
		uint32_t bytes;
		const int ret = iqb_rx_work(b, &p->front, &p->sync, p->epoch, &bytes);

		if (ret < 0) {
			b->result = ret;
			b->restarts++;
			b->changed = true;
		}
		if (ret <= 0) break;
		if (bytes) queue(&p->rx_out, b->frame, bytes);
	}
}

void pair_slot(struct pair *p)
{
	uint8_t frame[IQB_FRAME_MAX];

	transmit(p);
	pulse(p);
	receive(p);
	for (uint32_t n = 0; n < UPLOADS_PER_SLOT && !p->rx.wanted; n++) queue(&p->rx_out, frame, iqb_rx_upload(&p->rx, frame));
	restart_boards(p);
	p->slot++;
	queue(&p->tx_out, frame, iqb_tx_poll(&p->tx, tx_now(p), p->tx_parser.errors, p->tx_out.bytes < USB_QUEUE_BYTES, frame));
}
