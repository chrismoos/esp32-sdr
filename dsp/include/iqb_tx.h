/* SPDX-License-Identifier: Apache-2.0 */
#ifndef IQB_TX_H_
#define IQB_TX_H_

#include "iqb_dsp.h"
#include "iqb_link.h"
#include "iqb_timebase.h"

/* Sections that must not be interrupted by the renderer, which has a higher priority on the same core. */
#ifdef ESP_PLATFORM
#include "freertos/FreeRTOS.h"
extern portMUX_TYPE iqb_tx_lock;
#define IQB_TX_ENTER() portENTER_CRITICAL(&iqb_tx_lock)
#define IQB_TX_EXIT()  portEXIT_CRITICAL(&iqb_tx_lock)
#else
#define IQB_TX_ENTER() ((void)0)
#define IQB_TX_EXIT()  ((void)0)
#endif

/* Samples waiting for their time, at their wire sample number modulo the size. Unused places hold zeros. */
#define IQB_TX_QUEUE 32768U
struct iqb_tx_queue {
	int8_t iq[2U * IQB_TX_QUEUE] IQB_ALIGN16;
	uint64_t next;
	uint64_t limit;
	uint64_t end;
	bool open;
	bool discarding;
	uint32_t underflows;
	uint32_t late;
	uint32_t refused;
};

struct iqb_tx_config {
	uint32_t wire_hz;
	int32_t crystal_ppb;
	uint32_t carrier_hz;
	uint8_t power_step;
	uint8_t stream;
	bool on_air;
	int8_t mix;        /* moves the samples up from the carrier in steps of IQB_TX_MIX_HZ */
};

struct iqb_tx_slot {
	struct iqb_tx2_rails rails;
	uint32_t half;
};

#define IQB_TX_TAKEN 224U
struct iqb_tx_render {
	int16_t table[IQB_FIR_TABLE(IQB_TX1_PHASES, IQB_TX1_TAPS)] IQB_ALIGN16;
	int16_t i[IQB_TX_TAKEN] IQB_ALIGN16;
	int16_t q[IQB_TX_TAKEN] IQB_ALIGN16;
	struct iqb_ratio at;
	struct iqb_ratio slot;
	struct iqb_position step;
	uint32_t half;
	int16_t mixer[8U * IQB_TX_MIX_ROW] IQB_ALIGN16;
	int32_t mix;
	uint32_t turn;
};
void iqb_tx_render_start(struct iqb_tx_render *r, struct iqb_tx_queue *q, const struct iqb_tx_config *c, uint64_t start);
void iqb_tx_render_slot(struct iqb_tx_render *r, struct iqb_tx_queue *q, struct iqb_tx_slot *out);

enum iqb_tx_state { IQB_TX_STOPPED, IQB_TX_STARTING, IQB_TX_RUNNING };
/* Not on air, the radio is parked at its weakest power on a frequency outside the bands it is used for. The stream
 * still runs, because the frame pulse depends on it. */
#define IQB_TX_PARK_HZ 2440000000U

struct iqb_tx_board {
	struct iqb_board board;
	struct iqb_tx_queue queue;
	struct iqb_tx_config config;
	bool wanted;
	uint8_t request;
	uint8_t applied;
	uint32_t state;
	int32_t result;
	int32_t lo_offset_hz; /* oscillator in use minus the configured one */
	uint32_t played, skipped, late_slots, missed_pulses;
	uint32_t worst[2];
	uint64_t heard;
	uint64_t reported;
	struct iqb_speed speed;
};
uint32_t iqb_tx_message(struct iqb_tx_board *b, uint64_t now, uint32_t parser_errors, const struct iqb_message *m,
			uint8_t *frame);
/* Must be called even without room for a frame, because it also stops the transmitter when the host is silent. */
uint32_t iqb_tx_poll(struct iqb_tx_board *b, uint64_t now, uint32_t parser_errors, bool room, uint8_t *frame);

#endif
