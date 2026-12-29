/* SPDX-License-Identifier: Apache-2.0 */
#include <string.h>

#include "radio.h"
#include "rx_track.h"

#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_intr_alloc.h"
#include "sdkconfig.h"
#include "xtensa/xtruntime.h"

#include <cycle_timer.h>

#if CONFIG_FREERTOS_CORETIMER_1
#error "esp32_radio needs CPU timer 1, which FreeRTOS uses in this configuration"
#endif

#define RX_CONTROL_REG 0x60033d5c
#define RX_CONTROL REG32(RX_CONTROL_REG)
#define RX_INDEX REG32(0x60033d60)
#define RX_SOURCE REG32(0x60033d90)
#define RX_SOURCE_RECEIVER 0x000c2040
#define RX_INDEX_MASK (S3R_BANK_WORDS - 1)
/* The sample count in bits 13:0 is 0 in circular mode. */
#define RX_MODE_VALUE (ENGINE_CIRCULAR | ENGINE_16_MSPS)

/* Words that the engine can write before the first read of the index. */
#define RX_FIRST_INDEX_MAX 256

#define UNIT_CYCLES (TRACK_UNIT_WORDS * S3R_RX_CYCLES_PER_SAMPLE)
#define MAX_LATE_CYCLES ((int32_t)(TRACK_MAX_LATE * S3R_RX_CYCLES_PER_SAMPLE))
/* The index and the cycle counter may disagree by this much. */
#define MAX_EARLY_CYCLES (64 * S3R_RX_CYCLES_PER_SAMPLE)
/* Covers the interrupt entry and the markers, and leaves a few microseconds for the poll. */
#define CHANGE_LEAD_CYCLES (16 * CPU_CYCLES_PER_US)
/* The reaction time of the engine and the delay of the last words into memory. */
#define SEAM_SETTLE_CYCLES (600 * S3R_RX_CYCLES_PER_SAMPLE)
#define MIN_TIMER_CYCLES (2 * CPU_CYCLES_PER_US)
#define TIMER_OFF_CYCLES 0x7fffffffu
#define MASKED_LEVEL 3

static struct {
	struct track track;
	struct s3r_rx_unit units[S3R_BANKS];
	uint32_t pushed;
	uint32_t released;
	uint32_t due; /* cycle count at the next planned bank change */
	bool settling;
	bool finished;
	esp_err_t result;
	uint32_t usage_saved;
	uint32_t source_saved;
	const volatile bool *stop;
	TaskHandle_t notify;
	struct s3r_rx_stats stats;
	struct s3r_rx_error error;
} rx;

static inline __attribute__((always_inline)) uint32_t bank_owner(uint32_t unit)
{
	return (rx.usage_saved & ~BANK_USAGE_MASK) | 1u << unit % S3R_BANKS;
}

static void IRAM_ATTR engine_stop(void)
{
	RX_CONTROL = 0;
	RX_SOURCE = rx.source_saved;
	REG32(BANK_USAGE_REG) = rx.usage_saved;
}

static void IRAM_ATTR finish(esp_err_t result)
{
	engine_stop();
	rx.result = result;
	__atomic_store_n(&rx.finished, true, __ATOMIC_RELEASE);
}

static void IRAM_ATTR fail(esp_err_t code)
{
	const struct track *t = &rx.track;
	struct s3r_rx_error *e = &rx.error;
	engine_stop();

	/* A late or stalled change belongs to the unit that would have started there. */
	uint32_t unit = t->unit + (code != S3R_ERR_SEAM);
	uint64_t planned = t->planned + (code != S3R_ERR_SEAM ? TRACK_UNIT_WORDS : 0);
	const uint32_t *old = t->bank[(unit + S3R_BANKS - 1) % S3R_BANKS];
	const uint32_t *new = t->bank[unit % S3R_BANKS];

	e->code = code;
	e->unit = unit;
	e->index = track_index(planned);
	e->old_end = code == S3R_ERR_SEAM ? t->start : track_find_end(old, e->index);
	e->new_start = track_find_start(new, e->index);

	uint32_t from = e->old_end < TRACK_MARK_WORDS ? e->old_end : e->new_start;
	from = from > S3R_RX_ERROR_WORDS / 2 ? from - S3R_RX_ERROR_WORDS / 2 : 0;
	if (from > TRACK_MARK_WORDS - S3R_RX_ERROR_WORDS)
		from = TRACK_MARK_WORDS - S3R_RX_ERROR_WORDS;
	for (uint32_t i = 0; i < S3R_RX_ERROR_WORDS; i++) {
		e->old_words[i] = old[e->index + from + i];
		e->new_words[i] = new[e->index + from + i];
	}
	finish(code);
}

/* Moves the writes to the next bank as soon as the index reaches the planned change. */
static uint32_t IRAM_ATTR change_bank(void)
{
	const struct track *t = &rx.track;
	uint32_t next = t->unit + 1;
	uint64_t planned = t->planned + TRACK_UNIT_WORDS;
	uint32_t index = track_index(planned);

	if (*rx.stop) {
		finish(ESP_OK);
		return 0;
	}
	if (rx.pushed - __atomic_load_n(&rx.released, __ATOMIC_ACQUIRE) > 1) {
		fail(S3R_ERR_OVERRUN);
		return 0;
	}
	track_prepare(t, next, planned);

	uint32_t passed;
	int32_t late;
	do {
		passed = (RX_INDEX - index) & RX_INDEX_MASK;
		late = (int32_t)(esp_cpu_get_cycle_count() - rx.due);
	} while (passed >= S3R_BANK_WORDS / 2 && late <= MAX_LATE_CYCLES);
	REG32(BANK_USAGE_REG) = bank_owner(next);
	uint32_t now = esp_cpu_get_cycle_count();

	if (passed >= S3R_BANK_WORDS / 2 || late < -MAX_EARLY_CYCLES) {
		fail(S3R_ERR_ENGINE);
		return 0;
	}
	if (passed > TRACK_MAX_LATE || late > MAX_LATE_CYCLES) {
		fail(S3R_ERR_LATE);
		return 0;
	}
	if (passed > rx.stats.max_late)
		rx.stats.max_late = passed;
	rx.settling = true;
	return now + SEAM_SETTLE_CYCLES;
}

/* Checks the bank that the engine has left and passes it to the consumer. */
static uint32_t IRAM_ATTR deliver_unit(BaseType_t *woken)
{
	struct track_unit unit;
	if (!track_close_unit(&rx.track, &unit)) {
		fail(S3R_ERR_SEAM);
		return 0;
	}
	struct s3r_rx_unit *u = &rx.units[rx.pushed % S3R_BANKS];
	u->bank = rx.track.bank[unit.bank];
	u->first = unit.first;
	u->count = unit.count;
	u->sample = unit.sample;
	__atomic_store_n(&rx.pushed, rx.pushed + 1, __ATOMIC_RELEASE);

	rx.stats.units++;
	if (rx.track.start > rx.stats.max_seam)
		rx.stats.max_seam = rx.track.start;
	if (rx.notify)
		vTaskNotifyGiveFromISR(rx.notify, woken);
	rx.settling = false;
	rx.due += UNIT_CYCLES;
	return rx.due - CHANGE_LEAD_CYCLES;
}

static void IRAM_ATTR rx_interrupt(void *arg)
{
	(void)arg;
	uint32_t entry = esp_cpu_get_cycle_count();
	BaseType_t woken = pdFALSE;

	/* Writing the compare register also clears the interrupt. */
	timer_set(entry + TIMER_OFF_CYCLES);
	if (rx.finished)
		return;
	uint32_t next = rx.settling ? deliver_unit(&woken) : change_bank();
	uint32_t now = esp_cpu_get_cycle_count();
	rx.stats.busy_cycles += now - entry;
	if (!rx.finished) {
		/* A compare value in the past would not fire for 18 seconds. */
		if ((int32_t)(next - now) < MIN_TIMER_CYCLES)
			next = now + MIN_TIMER_CYCLES;
		timer_set(next);
	}
	if (woken)
		portYIELD_FROM_ISR();
}

/* Inlining would move this code to flash. Sample 0 is taken at the cycle count read directly before the write that sets
 * the run bit. */
static uint32_t IRAM_ATTR NOINLINE_ATTR engine_start(uint32_t *first_index)
{
	unsigned level = XTOS_SET_INTLEVEL(MASKED_LEVEL);
	/* The order of these writes is the one known to work. */
	RX_CONTROL = 0;
	RX_SOURCE = RX_SOURCE_RECEIVER;
	RX_CONTROL = RX_MODE_VALUE;
	REG32(BANK_USAGE_REG) = bank_owner(0);
	uint32_t start = timed_write(RX_CONTROL_REG, RX_MODE_VALUE | ENGINE_RUN);
	*first_index = RX_INDEX & RX_INDEX_MASK;
	rx.due = start + UNIT_CYCLES;
	timer_set(rx.due - CHANGE_LEAD_CYCLES);
	XTOS_RESTORE_INTLEVEL(level);
	return start;
}

esp_err_t s3r_rx_open(const struct s3r_tuning *t, unsigned gain, int32_t *error_hz)
{
	return radio_open_rx(t, gain, error_hz);
}

esp_err_t s3r_rx_run(const struct s3r_rx_stream *stream)
{
	if (radio_state != RADIO_RX || xTaskGetCoreID(NULL) == tskNO_AFFINITY)
		return ESP_ERR_INVALID_STATE;
	if (!stream->stop)
		return ESP_ERR_INVALID_ARG;

	memset(&rx, 0, sizeof(rx));
	for (unsigned i = 0; i < S3R_BANKS; i++)
		rx.track.bank[i] = radio_bank(i);
	rx.stop = stream->stop;
	rx.notify = stream->notify;
	rx.usage_saved = REG32(BANK_USAGE_REG);
	rx.source_saved = RX_SOURCE;
	track_prepare(&rx.track, 0, 0);

	intr_handle_t interrupt;
	timer_set(esp_cpu_get_cycle_count() + TIMER_OFF_CYCLES);
	esp_err_t err = esp_intr_alloc(ETS_INTERNAL_TIMER1_INTR_SOURCE, ESP_INTR_FLAG_LEVEL3 | ESP_INTR_FLAG_IRAM,
				       rx_interrupt, NULL, &interrupt);
	if (err != ESP_OK)
		return err;

	uint32_t first_index;
	uint32_t start = engine_start(&first_index);
	if (stream->start_cycle)
		*stream->start_cycle = start;
	if (first_index > RX_FIRST_INDEX_MAX) {
		esp_intr_disable(interrupt);
		rx.error.index = first_index;
		rx.error.code = S3R_ERR_ENGINE;
		finish(S3R_ERR_ENGINE);
	}
	while (!__atomic_load_n(&rx.finished, __ATOMIC_ACQUIRE))
		vTaskDelay(1);

	esp_intr_free(interrupt);
	if (stream->stats)
		*stream->stats = rx.stats;
	return rx.result;
}

const struct s3r_rx_unit *s3r_rx_next(void)
{
	if (rx.released == __atomic_load_n(&rx.pushed, __ATOMIC_ACQUIRE))
		return NULL;
	return &rx.units[rx.released % S3R_BANKS];
}

void s3r_rx_release(void)
{
	__atomic_store_n(&rx.released, rx.released + 1, __ATOMIC_RELEASE);
}

const struct s3r_rx_error *s3r_rx_last_error(void)
{
	return &rx.error;
}

void s3r_rx_close(void)
{
	if (radio_state == RADIO_RX)
		radio_close();
}
