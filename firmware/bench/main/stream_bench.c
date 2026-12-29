/* SPDX-License-Identifier: Apache-2.0 */
/* The cost of the complete steps that the boards repeat while they stream. */
#include <string.h>

#include "bench.h"
#include "iqb_rx.h"
#include "iqb_tx.h"

#define WIRE_HZ 500000U
#define TX_BLOCK_SAMPLES 500U
#define UNITS 40U
#define UNIT 10240U
#define RING 16384U

portMUX_TYPE iqb_tx_lock = portMUX_INITIALIZER_UNLOCKED;

static void bench_tx_board(void)
{
	struct iqb_tx_board *b = bench_buffer(sizeof(*b));
	struct iqb_tx_render *r = bench_buffer(sizeof(*r));
	struct iqb_parser *parser = bench_buffer(sizeof(*parser));
	static struct iqb_tx_slot slot;
	static uint8_t frame[IQB_FRAME_MAX], reply[IQB_FRAME_MAX];
	uint32_t slot_cost, worst = 0, block_cost, bytes;
	struct iqb_message m;
	const uint8_t *in = frame;
	size_t left;

	b->config = (struct iqb_tx_config){.wire_hz = WIRE_HZ, .crystal_ppb = -8000, .on_air = true, .mix = IQB_TX_MIX_MAX};
	b->wanted = true;
	iqb_tx1_design(r->table);
	iqb_tx_render_start(r, &b->queue, &b->config, 1ULL << 40);
	{
		uint8_t *p = iqb_put(frame + IQB_FRAME_HEADER, b->queue.limit + 1000U, 8);

		p = iqb_put(p, 1, 4);
		memset(p, 0x35, 2U * TX_BLOCK_SAMPLES);
	}
	bytes = left = iqb_seal(frame, IQB_TX_SAMPLES, 0, 12U + 2U * TX_BLOCK_SAMPLES);
	COST(block_cost, {
		if (iqb_parse(parser, &in, &left, &m)) iqb_tx_message(b, 0, 0, &m, reply);
	});
	bench_report("tx block, 1 MB/s", block_cost, 1e6 / bytes, b->queue.end == 0);
	for (uint32_t n = 0; n < UNITS; n++) {
		COST(slot_cost, iqb_tx_render_slot(r, &b->queue, &slot));
		if (slot_cost > worst) worst = slot_cost;
	}
	bench_report("tx slot at 500 kS/s", worst, 3200, 0);
	free(b);
	free(r);
	free(parser);
}

#define RECORD_UNITS 10U

static void bench_rx_board(bool recording)
{
	static struct iqb_rx_board b;
	static struct iqb_rx_front f;
	uint32_t *ring = bench_buffer(RING * 4), start = 5, blocks = 0, worst = 0;
	struct iqb_sync sync = {.edge = IQB_PULSE_DELAY_CYCLES, .rate_q32 = 100LL << 32, .good = 1000, .labeled = true};
	const uint32_t units = recording ? RECORD_UNITS : UNITS, wire_hz = recording ? IQB_RX_MID_HZ : WIRE_HZ;
	uint64_t total = 0;

	for (uint32_t n = 0; n < RING; n++) ring[n] = bench_random();
	b.config = (struct iqb_rx_config){.wire_hz = wire_hz, .lo_hz = 1960000000U, .mix = recording ? 0 : 5};
	b.record = recording ? IQB_RECORD_SAMPLES_MAX : 0;
	b.store = recording ? bench_buffer(units * UNIT / 4U) : NULL;
	iqb_rx_front_start(&f, wire_hz, b.config.mix);
	iqb_rx_begin(&b, &f, &sync, 0);
	for (uint32_t n = 0; n < units; n++) {
		uint32_t cost;

		COST(cost, {
			uint32_t bytes;

			iqb_rx_front_add(&f, ring, RING, start, UNIT, (uint64_t)n * UNIT);
			while (iqb_rx_work(&b, &f, &sync, 0, &bytes) > 0) blocks += bytes != 0;
		});
		start = (start + UNIT) % RING;
		total += cost;
		if (cost > worst) worst = cost;
	}
	bench_report(recording ? "rx recording, mean" : "rx at 500 kS/s, mean", (uint32_t)(total / units), 16e6 / UNIT,
		     blocks + b.stored == 0);
	bench_report(recording ? "rx recording, worst" : "rx at 500 kS/s, worst", worst, 16e6 / UNIT, blocks + b.stored == 0);
	free(b.store);
	free(ring);
}

void bench_streams(void)
{
	bench_tx_board();
	bench_rx_board(false);
	bench_rx_board(true);
}
