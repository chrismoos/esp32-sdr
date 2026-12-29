/* SPDX-License-Identifier: Apache-2.0 */
#ifndef IQB_DSP_H_
#define IQB_DSP_H_

#include <stddef.h>
#include <stdint.h>

#include "iqb_rates.h"

#define IQB_ALIGN16 __attribute__((aligned(16)))

/* Position in input samples, unsigned 32.32. */
struct iqb_position {
	uint32_t whole;
	uint32_t frac;
};

/* An arbitrary-ratio polyphase filter over two rails. The table has phases + 1 rows of 8 * groups Q15 taps. */
struct iqb_fir_job {
	const int16_t *i;
	const int16_t *q;
	int16_t *out_i;
	int16_t *out_q;
	const int16_t *table; /* 16-byte aligned */
	uint32_t nout;
	uint32_t groups;
	uint32_t phases;
	struct iqb_position pos;
	struct iqb_position step;
};
/* Output k filters the 8 * groups inputs from floor(pos + k * step). The position is updated. The vector version reads
 * up to 24 bytes past the last tap. */
void iqb_fir_c(struct iqb_fir_job *job);
void iqb_fir_pie(struct iqb_fir_job *job);

/* An output at position p has its center tap at p, with this many taps before floor(p). */
#define IQB_FIR_BEFORE(taps) ((taps) / 2U - 1U)
#define IQB_FIR_TABLE(phases, taps) (((phases) + 1U) * (taps))
/* A Kaiser low-pass. The cutoff is the -6 dB point in cycles per input sample. */
void iqb_fir_design(int16_t *table, uint32_t phases, uint32_t taps, float cutoff, float beta);

#define IQB_TX1_PHASES 200U
#define IQB_TX1_TAPS   24U
void iqb_tx1_design(int16_t *table);

/* Transmit, 1 MS/s to 40 MS/s: [phase][tap, oldest first][lane], lanes 2 DAC samples apart. */
#define IQB_TX2_RATIO  40U
#define IQB_TX2_PHASES 10U
#define IQB_TX2_SPAN   8U
#define IQB_TX2_BEFORE 3U
#define IQB_TX2_LANES  8U
#define IQB_TX2_BLOCK  16U
#define IQB_TX2_BLOCKS ((IQB_SLOT_DAC + IQB_TX2_BLOCK - 1U) / IQB_TX2_BLOCK)
#define IQB_TX2_WORDS  (IQB_TX2_BLOCKS * IQB_TX2_BLOCK)
#define IQB_TX2_SHIFT  14
struct iqb_tx2_table {
	int16_t taps[IQB_TX2_PHASES][IQB_TX2_SPAN][IQB_TX2_LANES] IQB_ALIGN16;
};
void iqb_tx2_design(struct iqb_tx2_table *table);

/* The 1 MS/s samples of a slot. Sample IQB_TX2_HIST is on air at the slot's start or half a sample before it. */
#define IQB_TX2_HIST 8U
#define IQB_TX2_HELD (IQB_TX2_HIST + IQB_SLOT_DAC / IQB_TX2_RATIO + 16U)
struct iqb_tx2_rails {
	int16_t i[IQB_TX2_HELD] IQB_ALIGN16;
	int16_t q[IQB_TX2_HELD] IQB_ALIGN16;
};

/* Byte offsets of a block's taps and first input. */
struct iqb_tx2_step {
	uint16_t taps;
	uint16_t input;
};
/* Slots start on a 1 MS/s sample or halfway between two, so there are two plans. */
struct iqb_tx2_plan {
	struct iqb_tx2_step before;
	struct iqb_tx2_step block[IQB_TX2_BLOCKS];
};
void iqb_tx2_plan(struct iqb_tx2_plan *plan, uint32_t half);

/* The last half-rate sample of each rail before a block, in lane 7. */
struct iqb_tx2_tail {
	int16_t i[8] IQB_ALIGN16;
	int16_t q[8] IQB_ALIGN16;
};
void iqb_tx2_tail(struct iqb_tx2_tail *tail, const struct iqb_tx2_rails *rails, const struct iqb_tx2_table *table,
		  const struct iqb_tx2_step *step);
/* DAC words are I in bits 9:0 and Q in bits 19:10. dst is 16-byte aligned. Blocks are independent apart from the
 * tail, so two cores can each take a range. */
void iqb_tx2_c(uint32_t *dst, const struct iqb_tx2_rails *rails, const struct iqb_tx2_step *steps, size_t blocks,
	       struct iqb_tx2_tail *tail, const struct iqb_tx2_table *table);
void iqb_tx2_pie(uint32_t *dst, const struct iqb_tx2_rails *rails, const struct iqb_tx2_step *steps, size_t blocks,
		 struct iqb_tx2_tail *tail, const struct iqb_tx2_table *table);

/* Writes `words` words, a multiple of 4, of consecutive blocks into a ring of IQB_TX_RING words from index `at` on, also a
 * multiple of 4. */
#define IQB_TX_RING 16384U
void iqb_tx2_ring(uint32_t *ring, uint32_t at, const struct iqb_tx2_rails *rails, const struct iqb_tx2_step *steps,
		  uint32_t words, struct iqb_tx2_tail *tail, const struct iqb_tx2_table *table);

/* ADC words are Q in bits 9:0 and I in bits 19:10, output is the signed 10-bit value. n is a multiple of 8 and all
 * pointers are 16-byte aligned. */
void iqb_unpack_c(const uint32_t *src, int16_t *i, int16_t *q, size_t n);
void iqb_unpack_pie(const uint32_t *src, int16_t *i, int16_t *q, size_t n);

/* Halve the rate with binomial filters of 4 and 6 taps. groups is even and counts 8 outputs. Both read 16 inputs past
 * the last pair. The first has a gain of 8 and its input has at most 13 bits, the second has unity gain. Output k has
 * its center at input 2 k + 1.5 and 2 k + 2.5. */
#define IQB_HALVE_AHEAD 16U
void iqb_halve4_c(const int16_t *in, int16_t *out, size_t groups);
void iqb_halve4_pie(const int16_t *in, int16_t *out, size_t groups);
void iqb_halve6_c(const int16_t *in, int16_t *out, size_t groups);
void iqb_halve6_pie(const int16_t *in, int16_t *out, size_t groups);

/* Moves the spectrum at 4 MS/s down by steps of IQB_RX_MIX_HZ. The table holds one block: per 8 samples 8 cosines and
 * then 8 sines, Q15. A block is a whole number of periods for every step, so each block starts at phase 0. The rails and
 * the table are 16-byte aligned. */
#define IQB_RX_MIX_HZ    62500
#define IQB_RX_MIX_BLOCK 512U
#define IQB_RX_MIX_TABLE (2U * IQB_RX_MIX_BLOCK)
void iqb_mix_design(int16_t *table, int32_t steps);
void iqb_mix_c(int16_t *i, int16_t *q, const int16_t *table, size_t groups);
void iqb_mix_pie(int16_t *i, int16_t *q, const int16_t *table, size_t groups);

/* Tables that move transmit samples up by steps of IQB_TX_MIX_HZ. The oscillation repeats after 16 samples.
 * Row b starts at its sample b, and 8 samples further on starts its next group. */
#define IQB_TX_MIX_HZ     62500
#define IQB_TX_MIX_MAX    2
#define IQB_TX_MIX_PERIOD (IQB_TX_MID_HZ / IQB_TX_MIX_HZ)
#define IQB_TX_MIX_GROUPS 8U
#define IQB_TX_MIX_ROW    (16U * (IQB_TX_MIX_GROUPS + 1U))
void iqb_tx_mix_design(int16_t *table, int32_t steps);

struct iqb_rx2_size {
	uint16_t taps;
	uint16_t phases;
};
#define IQB_RX2_TABLE_MAX 5848U
/* Zeros when the rate is not a wire rate. */
struct iqb_rx2_size iqb_rx2_size(uint32_t wire_hz);
void iqb_rx2_design(int16_t *table, uint32_t wire_hz);

#endif
