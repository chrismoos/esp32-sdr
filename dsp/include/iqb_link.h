/* SPDX-License-Identifier: Apache-2.0 */
#ifndef IQB_LINK_H_
#define IQB_LINK_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Frame on the USB serial port, little endian: 'S' '1', type, sequence, payload length (16 bits), payload, CRC-32 of
 * everything before it. A reply has the sequence of its request. Bytes between frames are ignored, so boot messages may
 * share the port. */
#define IQB_PROTOCOL       1U
#define IQB_PAYLOAD_MAX    1040U
#define IQB_FRAME_HEADER   6U
#define IQB_FRAME_OVERHEAD 10U
#define IQB_FRAME_MAX      (IQB_PAYLOAD_MAX + IQB_FRAME_OVERHEAD)

enum iqb_type {
	IQB_INFO = 1,
	IQB_CONFIG,
	IQB_STOP,
	IQB_STATUS,
	IQB_RECORD,
	IQB_SET_ROLE, /* one byte of enum iqb_role */
	IQB_SAVE_CRYSTAL, /* parts per billion (32 bits), only while the transmitter is stopped */
	IQB_SPEED_START = 0x20,
	IQB_SPEED_STATUS = 0x21,
	/* Without a reply: */
	IQB_SPEED_DATA = 0x60,
	IQB_TX_SAMPLES,
	IQB_RX_SAMPLES,
	IQB_TX_REPORT,
	IQB_RECORDED,
	IQB_RESULT = 0x7f,
	IQB_REPLY = 0x80,
};

enum iqb_result { IQB_OK, IQB_BAD_MESSAGE, IQB_WRONG_STATE, IQB_NO_MEMORY, IQB_RESTARTING, IQB_FLASH_FAILED };

struct iqb_message {
	uint8_t type;
	uint8_t sequence;
	const uint8_t *payload;
	uint32_t bytes;
};
struct iqb_parser {
	uint8_t data[IQB_FRAME_MAX];
	uint32_t have;
	uint32_t done;
	uint32_t errors;
};
/* Consumes bytes from *in up to the end of a frame. True when there is one. It is valid until the next call. */
bool iqb_parse(struct iqb_parser *p, const uint8_t **in, size_t *bytes, struct iqb_message *message);

/* For a payload that is written in place at frame + IQB_FRAME_HEADER. Returns the frame length. */
uint32_t iqb_seal(uint8_t *frame, uint8_t type, uint8_t sequence, uint32_t bytes);
uint32_t iqb_build(uint8_t *frame, uint8_t type, uint8_t sequence, const void *payload, uint32_t bytes);
uint32_t iqb_build_result(uint8_t *frame, const struct iqb_message *request, enum iqb_result result);

uint32_t iqb_crc32(const uint8_t *data, uint32_t bytes);
uint64_t iqb_get(const uint8_t *p, uint32_t bytes);
uint8_t *iqb_put(uint8_t *p, uint64_t v, uint32_t bytes);

#define IQB_SERIAL_BYTES   6U
#define IQB_FIRMWARE_BYTES 32U
#define IQB_RF_MIN_MHZ 1845U
#define IQB_RF_MAX_MHZ 2780U
#define IQB_HZ_PER_MHZ   1000000U
#define IQB_PPB_MAX      50000
#define IQB_TX_POWER_MAX 17U
#define IQB_RX_GAIN_MAX  82U
enum iqb_role { IQB_ROLE_NONE, IQB_ROLE_TX, IQB_ROLE_RX, IQB_ROLE_SPEED_TEST };
struct iqb_board {
	uint8_t role;
	bool leaving; /* the board has to restart before it can take another role */
	uint8_t serial[IQB_SERIAL_BYTES];
	char firmware[IQB_FIRMWARE_BYTES]; /* zero padded */
	int16_t (*temperature)(void); /* of the chip, in 0.1 degrees Celsius */
	bool crystal_known;
	int32_t crystal_ppb;
	bool (*save_crystal)(int32_t ppb); /* writes to flash, which stops both cores for a while */
};
bool iqb_carrier_valid(uint32_t hz);
#define IQB_TEMPERATURE_UNKNOWN INT16_MIN
enum iqb_result iqb_save_crystal(struct iqb_board *board, const struct iqb_message *request);
enum iqb_result iqb_set_role(struct iqb_board *board, const struct iqb_message *request);
uint32_t iqb_build_info(uint8_t *frame, const struct iqb_message *request, const struct iqb_board *board);

/* The USB speed test. Data blocks are a 32-bit count from 0 and arbitrary bytes. */
#define IQB_SPEED_TO_HOST    1U
#define IQB_SPEED_FROM_HOST  2U
#define IQB_SPEED_BLOCK_MIN  8U
struct iqb_speed {
	uint64_t until;      /* cycle at which the board stops sending */
	uint32_t block;
	uint32_t sent;
	bool sending, listening;
	uint32_t blocks;
	uint32_t lost;
	uint32_t errors;
	uint32_t errors_before;
	uint32_t longest;    /* cycles between two received blocks */
	uint64_t bytes;      /* received after the first block, including the frame overhead */
	uint64_t first, last;
	uint32_t noise;
};
bool iqb_speed_message(struct iqb_speed *s, uint64_t now, uint32_t parser_errors, const struct iqb_message *m,
		       uint8_t *frame, uint32_t *reply);
uint32_t iqb_idle_message(struct iqb_board *board, struct iqb_speed *s, uint64_t now, uint32_t parser_errors,
			  const struct iqb_message *m, uint8_t *frame);
uint32_t iqb_speed_next(struct iqb_speed *s, uint64_t now, uint8_t *frame);

#endif
