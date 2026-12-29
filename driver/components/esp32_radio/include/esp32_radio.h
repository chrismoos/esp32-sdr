/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#ifdef __cplusplus
extern "C" {
#endif

#define S3R_BANKS 3
#define S3R_BANK_WORDS 16384
#define S3R_RX_CYCLES_PER_SAMPLE 15
#define S3R_TX_CYCLES_PER_SAMPLE 6
#define S3R_TX_MIN_HOLE_CYCLES 84
#define S3R_TX_STEPS 18
/* The driver keeps code in the last 64 words of each bank while a stream runs. */
#define S3R_TX_MAX_SAMPLES (S3R_BANK_WORDS - 64)

#define S3R_ERR_BASE 0x5300
#define S3R_ERR_PLL_WORD (S3R_ERR_BASE + 1) /* the PLL registers do not hold the planned word */
#define S3R_ERR_PLL_RANGE (S3R_ERR_BASE + 2) /* the VCO is outside its window */
#define S3R_ERR_ENGINE (S3R_ERR_BASE + 3) /* an engine does not run in step with the CPU clock */
#define S3R_ERR_LATE (S3R_ERR_BASE + 4) /* a bank change came too late */
#define S3R_ERR_OVERRUN (S3R_ERR_BASE + 5) /* the consumer still holds a bank that is needed */
#define S3R_ERR_SEAM (S3R_ERR_BASE + 6) /* the samples around a bank change have a gap or a repeat */
#define S3R_ERR_TIMING (S3R_ERR_BASE + 7) /* the exact wait or the clock phase of the engine cannot be measured */

/* Powers up the radio and runs the PHY calibration. Later calls do nothing. */
esp_err_t s3r_init(void);

struct s3r_tuning {
	uint64_t hz; /* wanted carrier frequency */
	int32_t crystal_ppb; /* positive when the crystal runs fast */
};

/* Checks a tuning without the hardware. The remaining error at the RF is returned in *error_hz. */
esp_err_t s3r_plan(const struct s3r_tuning *t, int32_t *error_hz);

struct s3r_rx_unit {
	const uint32_t *bank;
	uint32_t first; /* index of the first word, the unit continues at index 0 after the last word of the bank */
	uint32_t count; /* number of words */
	uint64_t sample; /* number of the first sample since the start */
};

struct s3r_rx_stats {
	uint32_t units; /* units that passed the seam check */
	uint32_t max_late; /* samples from the planned bank change to the write */
	uint32_t max_seam; /* samples from the planned bank change to the seam */
	uint64_t busy_cycles; /* cycles spent in the interrupt */
};

struct s3r_rx_stream {
	const volatile bool *stop;
	TaskHandle_t notify; /* gets one notification for each unit, may be NULL */
	volatile uint32_t *start_cycle; /* cycle count of the calling core at sample 0, may be NULL */
	struct s3r_rx_stats *stats; /* may be NULL */
};

#define S3R_RX_ERROR_WORDS 16

struct s3r_rx_error {
	esp_err_t code;
	uint32_t unit; /* unit that starts at the bank change */
	uint32_t index; /* index of the planned bank change */
	uint32_t old_end; /* samples after index at which the old bank ends */
	uint32_t new_start; /* samples after index at which the new bank starts */
	uint32_t old_words[S3R_RX_ERROR_WORDS]; /* words of the old bank, centered at old_end */
	uint32_t new_words[S3R_RX_ERROR_WORDS]; /* the same indexes in the new bank */
};

unsigned s3r_rx_max_gain(void);
esp_err_t s3r_rx_open(const struct s3r_tuning *t, unsigned gain, int32_t *error_hz);

/* Runs on the calling core until *stop is set or an error. The calling task must be pinned to a core. */
esp_err_t s3r_rx_run(const struct s3r_rx_stream *stream);

/* For one consumer on the other core. A unit stays readable for about 1.2 ms after its notification. */
const struct s3r_rx_unit *s3r_rx_next(void);
void s3r_rx_release(void);

/* Details of the error that ended the last receive run. */
const struct s3r_rx_error *s3r_rx_last_error(void);
void s3r_rx_close(void);

enum s3r_tx_action {
	S3R_TX_PLAY,
	S3R_TX_SILENT,
	S3R_TX_STOP,
};

/* Called once in each slot, with interrupts on. Bank (slot + 2) % 3 is free to be written during the call.
 * The result applies to slot + 1. It must be returned before the cycle count reaches deadline. */
typedef enum s3r_tx_action (*s3r_tx_callback)(void *arg, uint32_t slot, uint32_t deadline);

struct s3r_tx_stream {
	uint32_t samples; /* played samples in each slot, 1 to S3R_TX_MAX_SAMPLES */
	uint32_t slot_cycles; /* a multiple of 6 */
	s3r_tx_callback callback;
	void *arg;
};

struct s3r_tx_stats {
	uint32_t played;
	uint32_t silent; /* skipped at the request of the callback */
	uint32_t late; /* skipped because the callback returned too late */
	uint32_t unfinished; /* slots that had not ended when the next one was armed */
	uint32_t start_cycle; /* cycle count at the start of slot 0 */
	int32_t start_error_min; /* measured minus planned start cycle, over all slots */
	int32_t start_error_max;
	uint32_t shifted; /* slots that started at least one engine clock of 3 cycles late */
};

/* The transmitter stays off until s3r_tx_run. */
esp_err_t s3r_tx_open(const struct s3r_tuning *t, unsigned step, int32_t *error_hz);
uint32_t *s3r_tx_bank(unsigned bank);

/* Runs on the calling core until the callback returns stop or an error. Banks 0 and 1 must be filled before the call.
 * stats may be NULL. */
esp_err_t s3r_tx_run(const struct s3r_tx_stream *stream, struct s3r_tx_stats *stats);

/* Continuous mode: the samples of all units follow each other without a hole. */
#define S3R_TX_UNIT_MIN 8192
#define S3R_TX_UNIT_MAX (S3R_BANK_WORDS - 1280)

/* Writes unit_samples words for a unit into bank, from index first on. Index 0 follows the last word of the bank.
 * Units 0 and 1 are asked for before the start, and unit k + 2 while unit k plays, with interrupts on. The call must
 * return before the cycle count reaches deadline. Without data it writes zeros and returns true, because the driver does
 * not clear the bank. Returns false when the stream ends before this unit. */
typedef bool (*s3r_tx_fill)(void *arg, uint32_t unit, uint32_t *bank, uint32_t first, uint32_t deadline);

struct s3r_tx_continuous {
	uint32_t unit_samples; /* S3R_TX_UNIT_MIN to S3R_TX_UNIT_MAX */
	s3r_tx_fill fill;
	void *arg;
	volatile uint32_t *start_cycle; /* cycle count of the calling core at sample 0, may be NULL */
};

struct s3r_tx_continuous_stats {
	uint32_t units; /* units that played */
	uint32_t late; /* bank changes after the end of their window, with wrong samples at that place */
	uint32_t max_late; /* cycles from the planned bank change to the write */
};

/* Runs on the calling core until fill returns false or an error. Sample n leaves 6 n cycles after sample 0, also after a
 * late change. stats may be NULL. */
esp_err_t s3r_tx_run_continuous(const struct s3r_tx_continuous *stream, struct s3r_tx_continuous_stats *stats);
void s3r_tx_close(void);

#define S3R_COMPONENT_BITS 10
#define S3R_COMPONENT_MASK ((1u << S3R_COMPONENT_BITS) - 1)

static inline uint32_t s3r_tx_word(int i, int q)
{
	return ((uint32_t)i & S3R_COMPONENT_MASK) | (((uint32_t)q & S3R_COMPONENT_MASK) << S3R_COMPONENT_BITS);
}

static inline int s3r_sign_extend(uint32_t field)
{
	const int sign = 1 << (S3R_COMPONENT_BITS - 1);
	return (int)((field & S3R_COMPONENT_MASK) ^ (uint32_t)sign) - sign;
}

static inline int s3r_rx_i(uint32_t word)
{
	return s3r_sign_extend(word >> S3R_COMPONENT_BITS);
}

static inline int s3r_rx_q(uint32_t word)
{
	return s3r_sign_extend(word);
}

#ifdef __cplusplus
}
#endif
