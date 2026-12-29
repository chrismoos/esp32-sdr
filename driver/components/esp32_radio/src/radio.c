/* SPDX-License-Identifier: Apache-2.0 */
#include "radio.h"

#include "esp_check.h"
#include "esp_phy_init.h"
#include "esp_private/periph_ctrl.h"
#include "esp_private/regi2c_ctrl.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "heap_memory_layout.h"
#include "sdkconfig.h"

#if !CONFIG_IDF_TARGET_ESP32S3 || CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ != CPU_CYCLES_PER_US
#error "esp32_radio needs an ESP32-S3 at 240 MHz"
#endif
#if !CONFIG_ESP_PHY_RF_CAL_FULL || CONFIG_ESP_PHY_CALIBRATION_AND_DATA_STORAGE || !CONFIG_ESP_PHY_ENABLE_CERT_TEST || \
	!CONFIG_ESP_PHY_DISABLE_PLL_TRACK || !CONFIG_ESP_PHY_ENABLE_USB || CONFIG_ESP_INT_WDT || \
	CONFIG_ESP_TASK_WDT_INIT || CONFIG_ESP_SYSTEM_MEMPROT || CONFIG_FREERTOS_HZ != 1000
#error "esp32_radio needs the settings in sdkconfig.radio"
#endif

SOC_RESERVE_MEMORY_REGION(SAMPLE_BANK_START, SAMPLE_BANKS_END, s3r_sample_banks);

/* These functions have no public header. */
void set_chanfreq(uint16_t mhz, uint8_t bandwidth);
void set_rf_freq_offset(uint8_t crystal, uint16_t mhz, int16_t khz);
void write_rfpll_sdm(const uint8_t word[3]);
void stop_tx_tone(uint8_t mode);
void force_rx_gain(uint8_t force, uint8_t index, uint8_t bluetooth);
void force_tx_gain(uint16_t index, uint16_t baseband, uint8_t digital);
void force_txon_mode(uint8_t on, uint8_t mode, uint8_t rate);
void rom_pbus_workmode(void);
void rom_pbus_xpd_rx_on(uint16_t on);
void rom_pbus_xpd_tx_on(uint16_t first, uint16_t second);
void rom_pbus_xpd_tx_off(void);
void rom_set_rxclk_en(uint8_t on);
uint8_t rom_chip_i2c_readReg(uint8_t block, uint8_t host, uint8_t reg);
void rom_chip_i2c_writeReg(uint8_t block, uint8_t host, uint8_t reg, uint8_t value);

#define ANALOG_HOST 1
#define PLL_BLOCK 0x63
#define PLL_WORD_REG 3
#define VCO_BLOCK 0x62
#define VCO_STATUS_REG 12
#define VCO_STATUS_SHIFT 2
#define VCO_STATUS_MASK 3
#define VCO_IN_WINDOW 0
#define DIVIDER_BLOCK 0x65
#define DIVIDER_REG 0
#define DIVIDER_BIT (1u << 4)

#define TX_CAP_BLOCK 0x6b
#define TX_CAP_HOST 0
#define TX_CAP_FIRST_REG 1
#define TX_CAP_FIRST_MASK 0x0f
#define TX_CAP_SECOND_REG 2
#define TX_CAP_FIRST_MAX 0x0f
#define TX_CAP_SECOND_MAX 0x7f

#define CRYSTAL_40_MHZ 0
#define BANDWIDTH_20_MHZ 0
#define CALIBRATION_CHANNEL_MHZ 2412
#define SETTLE_US 3000

#define RX_GAIN_LIMIT_REG 0x6001c02c
#define RX_GAIN_LIMIT_SHIFT 8
#define RX_GAIN_LIMIT_MASK 0x7f
#define RX_GAIN_CALIBRATED_MAX 82

#define TX_BUS_FIRST 15
#define TX_BUS_SECOND 32

struct tx_gain {
	uint8_t index;
	uint16_t baseband;
};

static const struct tx_gain tx_gains[S3R_TX_STEPS] = {
	{0, 0x000},   {16, 0x000},  {32, 0x000},  {48, 0x000},  {49, 0x000},  {81, 0x000},
	{82, 0x000},  {115, 0x000}, {87, 0x000},  {119, 0x000}, {107, 0x000}, {95, 0x000},
	{111, 0x000}, {127, 0x000}, {127, 0x080}, {127, 0x100}, {127, 0x020}, {127, 0x0a0},
};

enum radio_state radio_state;
struct radio_pll_status radio_pll_status;
#if CONFIG_ESP32_RADIO_PLL_DIRECT
bool radio_pll_direct = true;
#else
bool radio_pll_direct;
#endif
struct radio_tx_bus radio_tx_bus = {TX_BUS_FIRST, TX_BUS_SECOND};
struct radio_tx_cap radio_tx_cap = {true, TX_CAP_FIRST_MAX, TX_CAP_SECOND_MAX};
static bool powered;

static uint8_t analog_read(uint8_t block, uint8_t reg)
{
	regi2c_enter_critical();
	uint8_t value = rom_chip_i2c_readReg(block, ANALOG_HOST, reg);
	regi2c_exit_critical();
	return value;
}

static void divider_set(bool divided)
{
	regi2c_enter_critical();
	uint8_t value = rom_chip_i2c_readReg(DIVIDER_BLOCK, ANALOG_HOST, DIVIDER_REG) & ~DIVIDER_BIT;
	rom_chip_i2c_writeReg(DIVIDER_BLOCK, ANALOG_HOST, DIVIDER_REG, value | (divided ? DIVIDER_BIT : 0));
	regi2c_exit_critical();
}

/* The vendor calibration tunes the output at 2.4 GHz, and its result differs between restarts. */
static void tx_cap_set(void)
{
	regi2c_enter_critical();
	uint8_t value = rom_chip_i2c_readReg(TX_CAP_BLOCK, TX_CAP_HOST, TX_CAP_FIRST_REG) & ~TX_CAP_FIRST_MASK;
	rom_chip_i2c_writeReg(TX_CAP_BLOCK, TX_CAP_HOST, TX_CAP_FIRST_REG, value | radio_tx_cap.first);
	rom_chip_i2c_writeReg(TX_CAP_BLOCK, TX_CAP_HOST, TX_CAP_SECOND_REG, radio_tx_cap.second);
	regi2c_exit_critical();
}

static uint32_t pll_word_read(void)
{
	uint32_t word = 0;
	for (unsigned i = 0; i < 3; i++)
		word = word << 8 | analog_read(PLL_BLOCK, PLL_WORD_REG + i);
	return word;
}

/* The front end must be set up between this call and tune_finish. */
static esp_err_t tune_start(const struct plan *p)
{
	divider_set(false);
	set_chanfreq(CALIBRATION_CHANNEL_MHZ, BANDWIDTH_20_MHZ);
	set_rf_freq_offset(CRYSTAL_40_MHZ, p->mhz, p->khz);
	radio_pll_status.vendor_word = pll_word_read();

	/* Whole kHz reach only every second or third PLL step, so the exact word is written after the calibration. */
	if (p->word != p->vendor_word) {
		const uint8_t word[3] = {p->word >> 16, p->word >> 8, p->word};
		regi2c_enter_critical();
		write_rfpll_sdm(word);
		regi2c_exit_critical();
	}
	radio_pll_status.word = pll_word_read();
	return radio_pll_status.word == p->word ? ESP_OK : S3R_ERR_PLL_WORD;
}

/* The divider comes last because the front end and gain calls expect the normal mode. */
static esp_err_t tune_finish(const struct plan *p)
{
	divider_set(p->divided);
	esp_rom_delay_us(SETTLE_US);
	radio_pll_status.vco = analog_read(VCO_BLOCK, VCO_STATUS_REG) >> VCO_STATUS_SHIFT & VCO_STATUS_MASK;
	return radio_pll_status.vco == VCO_IN_WINDOW ? ESP_OK : S3R_ERR_PLL_RANGE;
}

esp_err_t s3r_init(void)
{
	if (powered)
		return ESP_OK;
	esp_err_t err = esp_timer_init();
	if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
		return err;
	esp_wifi_bt_power_domain_on();
	wifi_module_enable();
	esp_phy_enable(PHY_MODEM_WIFI);
	phy_wifi_enable_set(1);
	powered = true;
	radio_close();
	return ESP_OK;
}

esp_err_t s3r_plan(const struct s3r_tuning *t, int32_t *error_hz)
{
	struct plan p;
	if (!plan_make(t->hz, t->crystal_ppb, radio_pll_direct, &p))
		return ESP_ERR_INVALID_ARG;
	*error_hz = p.error_hz;
	return ESP_OK;
}

unsigned s3r_rx_max_gain(void)
{
	unsigned limit = REG32(RX_GAIN_LIMIT_REG) >> RX_GAIN_LIMIT_SHIFT & RX_GAIN_LIMIT_MASK;
	return limit < RX_GAIN_CALIBRATED_MAX ? limit : RX_GAIN_CALIBRATED_MAX;
}

static esp_err_t open_check(const struct s3r_tuning *t, struct plan *p)
{
	if (!powered || radio_state != RADIO_IDLE)
		return ESP_ERR_INVALID_STATE;
	return plan_make(t->hz, t->crystal_ppb, radio_pll_direct, p) ? ESP_OK : ESP_ERR_INVALID_ARG;
}

static esp_err_t open_finish(esp_err_t tuned, const struct plan *p, enum radio_state state, int32_t *error_hz)
{
	esp_err_t err = tuned == ESP_OK ? tune_finish(p) : tuned;
	if (err != ESP_OK) {
		radio_close();
		return err;
	}
	radio_state = state;
	if (error_hz)
		*error_hz = p->error_hz;
	return ESP_OK;
}

esp_err_t radio_open_rx(const struct s3r_tuning *t, unsigned gain, int32_t *error_hz)
{
	struct plan p;
	esp_err_t err = open_check(t, &p);
	if (err != ESP_OK)
		return err;
	if (gain > s3r_rx_max_gain())
		return ESP_ERR_INVALID_ARG;

	err = tune_start(&p);
	stop_tx_tone(1);
	force_txon_mode(0, 0, 0);
	rom_pbus_workmode();
	rom_pbus_xpd_tx_off();
	rom_pbus_xpd_rx_on(1);
	rom_set_rxclk_en(1);
	force_rx_gain(1, gain, 0);
	return open_finish(err, &p, RADIO_RX, error_hz);
}

esp_err_t radio_open_tx(const struct s3r_tuning *t, unsigned step, int32_t *error_hz)
{
	struct plan p;
	esp_err_t err = open_check(t, &p);
	if (err != ESP_OK)
		return err;
	if (step >= S3R_TX_STEPS)
		return ESP_ERR_INVALID_ARG;

	err = tune_start(&p);
	rom_pbus_workmode();
	rom_pbus_xpd_rx_on(0);
	rom_pbus_xpd_tx_on(radio_tx_bus.first, radio_tx_bus.second);
	force_tx_gain(tx_gains[step].index, tx_gains[step].baseband, 0);
	if (p.divided && radio_tx_cap.fixed)
		tx_cap_set();
	return open_finish(err, &p, RADIO_TX, error_hz);
}

/* A carrier radiates from this call on, even while no samples play. */
void radio_transmitter_on(void)
{
	force_txon_mode(1, 0, 0);
	esp_rom_delay_us(SETTLE_US);
}

void radio_transmitter_off(void)
{
	force_txon_mode(0, 0, 0);
}

void radio_close(void)
{
	if (!powered)
		return;
	radio_transmitter_off();
	rom_pbus_xpd_tx_off();
	rom_pbus_xpd_rx_on(0);
	radio_state = RADIO_IDLE;
}
