/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp32_radio.h"
#include "plan.h"
#include "soc/sensitive_reg.h"
#include "soc/soc.h"

#define CPU_CYCLES_PER_US 240

#define REG32(address) (*(volatile uint32_t *)(address))

#define SAMPLE_BANK_START 0x3fcb0000
#define SAMPLE_BANK_BYTES (S3R_BANK_WORDS * 4)
#define SAMPLE_BANKS_END (SAMPLE_BANK_START + S3R_BANKS * SAMPLE_BANK_BYTES)

/* A set bit gives the bank to the engine, and the CPU can then neither read nor write it. */
#define BANK_USAGE_REG SENSITIVE_INTERNAL_SRAM_USAGE_3_REG
#define BANK_USAGE_MASK ((1u << S3R_BANKS) - 1)

/* The receive and transmit control registers have the same layout. */
#define ENGINE_RUN (1u << 31)
#define ENGINE_TRIGGER (1u << 19)
#define ENGINE_DONE (1u << 18)
#define ENGINE_CIRCULAR ((1u << 17) | (1u << 14))
#define ENGINE_16_MSPS (1u << 16)
#define ENGINE_COUNT_MAX 0x3fffu

enum radio_state {
	RADIO_IDLE,
	RADIO_RX,
	RADIO_TX,
};

/* What the PLL registers and the VCO detector held after the last tuning. */
struct radio_pll_status {
	uint32_t vendor_word;
	uint32_t word;
	unsigned vco;
};

/* Arguments of the ROM call that powers the transmitter. */
struct radio_tx_bus {
	uint16_t first;
	uint16_t second;
};

/* Capacitors that tune the transmit output, in analog block 0x6b. */
struct radio_tx_cap {
	bool fixed; /* false keeps the result of the calibration at 2.4 GHz */
	uint8_t first; /* 0 to 15, register 1 bits 3:0 */
	uint8_t second; /* register 2, two values of 0 to 15 and 0 to 7 */
};

/* The board tests change these before an open. */
extern bool radio_pll_direct;
extern struct radio_tx_bus radio_tx_bus;
extern struct radio_tx_cap radio_tx_cap;

extern enum radio_state radio_state;
extern struct radio_pll_status radio_pll_status;

static inline uint32_t *radio_bank(unsigned bank)
{
	return (uint32_t *)(SAMPLE_BANK_START + bank * SAMPLE_BANK_BYTES);
}

esp_err_t radio_open_rx(const struct s3r_tuning *t, unsigned gain, int32_t *error_hz);
esp_err_t radio_open_tx(const struct s3r_tuning *t, unsigned step, int32_t *error_hz);
void radio_transmitter_on(void);
void radio_transmitter_off(void);
void radio_close(void);
