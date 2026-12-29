/* SPDX-License-Identifier: Apache-2.0 */
#include "iqb_link.h"

#include <string.h>

#include "iqb_rates.h"

#ifdef ESP_PLATFORM
#include "esp_rom_crc.h"

uint32_t iqb_crc32(const uint8_t *data, uint32_t bytes)
{
	return esp_rom_crc32_le(0, data, bytes);
}
#else
uint32_t iqb_crc32(const uint8_t *data, uint32_t bytes)
{
	uint32_t crc = ~0U;

	for (uint32_t n = 0; n < bytes; n++) {
		crc ^= data[n];
		for (uint32_t b = 0; b < 8; b++) crc = crc >> 1 ^ (crc & 1U ? 0xedb88320U : 0);
	}
	return ~crc;
}
#endif

uint64_t iqb_get(const uint8_t *p, uint32_t bytes)
{
	uint64_t v = 0;

	for (uint32_t n = 0; n < bytes; n++) v |= (uint64_t)p[n] << (8 * n);
	return v;
}

uint8_t *iqb_put(uint8_t *p, uint64_t v, uint32_t bytes)
{
	for (uint32_t n = 0; n < bytes; n++) *p++ = (uint8_t)(v >> (8 * n));
	return p;
}

uint32_t iqb_seal(uint8_t *frame, uint8_t type, uint8_t sequence, uint32_t bytes)
{
	const uint8_t header[IQB_FRAME_HEADER] = {'S', '1', type, sequence, (uint8_t)bytes, (uint8_t)(bytes >> 8)};

	memcpy(frame, header, IQB_FRAME_HEADER);
	iqb_put(frame + IQB_FRAME_HEADER + bytes, iqb_crc32(frame, IQB_FRAME_HEADER + bytes), 4);
	return bytes + IQB_FRAME_OVERHEAD;
}

uint32_t iqb_build(uint8_t *frame, uint8_t type, uint8_t sequence, const void *payload, uint32_t bytes)
{
	memcpy(frame + IQB_FRAME_HEADER, payload, bytes);
	return iqb_seal(frame, type, sequence, bytes);
}

uint32_t iqb_build_result(uint8_t *frame, const struct iqb_message *request, enum iqb_result result)
{
	const uint8_t payload[2] = {request->type, (uint8_t)result};

	return iqb_build(frame, IQB_RESULT | IQB_REPLY, request->sequence, payload, sizeof(payload));
}

bool iqb_carrier_valid(uint32_t hz)
{
	return hz >= IQB_RF_MIN_MHZ * IQB_HZ_PER_MHZ && hz <= IQB_RF_MAX_MHZ * IQB_HZ_PER_MHZ;
}

enum iqb_result iqb_set_role(struct iqb_board *board, const struct iqb_message *request)
{
	const uint8_t role = request->bytes == 1 ? request->payload[0] : IQB_ROLE_NONE;

	if ((role != IQB_ROLE_TX && role != IQB_ROLE_RX) || board->role == IQB_ROLE_SPEED_TEST) return IQB_BAD_MESSAGE;
	if (board->role == IQB_ROLE_NONE) board->role = role;
	if (board->role != role) board->leaving = true;
	return board->leaving ? IQB_RESTARTING : IQB_OK;
}

enum iqb_result iqb_save_crystal(struct iqb_board *board, const struct iqb_message *request)
{
	int32_t ppb;

	if (request->bytes != sizeof(ppb)) return IQB_BAD_MESSAGE;
	ppb = (int32_t)iqb_get(request->payload, sizeof(ppb));
	if (ppb > IQB_PPB_MAX || ppb < -IQB_PPB_MAX) return IQB_BAD_MESSAGE;
	if (!board->save_crystal || !board->save_crystal(ppb)) return IQB_FLASH_FAILED;
	board->crystal_ppb = ppb;
	board->crystal_known = true;
	return IQB_OK;
}

uint32_t iqb_build_info(uint8_t *frame, const struct iqb_message *request, const struct iqb_board *board)
{
	uint8_t *start = frame + IQB_FRAME_HEADER, *p = start;

	*p++ = IQB_PROTOCOL;
	*p++ = board->role;
	memcpy(p, board->serial, sizeof(board->serial));
	p += sizeof(board->serial);
	memcpy(p, board->firmware, sizeof(board->firmware));
	p = iqb_put(p + sizeof(board->firmware), IQB_RF_MIN_MHZ, 2);
	p = iqb_put(p, IQB_RF_MAX_MHZ, 2);
	*p++ = board->crystal_known;
	p = iqb_put(p, (uint32_t)board->crystal_ppb, 4);
	p = iqb_put(p, (uint16_t)(board->temperature ? board->temperature() : IQB_TEMPERATURE_UNKNOWN), 2);
	return iqb_seal(frame, IQB_INFO | IQB_REPLY, request->sequence, (uint32_t)(p - start));
}

static uint32_t frame_bytes(const struct iqb_parser *p)
{
	const uint8_t *d = p->data;
	uint32_t bytes;

	if (p->have == 0) return 1;
	if (d[0] != 'S' || (p->have > 1 && d[1] != '1')) return 0;
	if (p->have < IQB_FRAME_HEADER) return IQB_FRAME_HEADER;
	bytes = (uint32_t)iqb_get(d + 4, 2);
	return bytes > IQB_PAYLOAD_MAX ? 0 : bytes + IQB_FRAME_OVERHEAD;
}

static void drop(struct iqb_parser *p, uint32_t bytes)
{
	const uint8_t *next;

	next = memchr(p->data + bytes, 'S', p->have - bytes);
	bytes = next ? (uint32_t)(next - p->data) : p->have;
	p->have -= bytes;
	memmove(p->data, p->data + bytes, p->have);
}

bool iqb_parse(struct iqb_parser *p, const uint8_t **in, size_t *bytes, struct iqb_message *message)
{
	if (p->done) {
		p->have -= p->done;
		memmove(p->data, p->data + p->done, p->have);
		p->done = 0;
	}
	for (;;) {
		const uint32_t need = frame_bytes(p);

		if (need == 0) {
			drop(p, 1);
		} else if (need > p->have) {
			const size_t missing = need - p->have, take = missing < *bytes ? missing : *bytes;

			if (take == 0) return false;
			memcpy(p->data + p->have, *in, take);
			p->have += (uint32_t)take;
			*in += take;
			*bytes -= take;
		} else if (need > IQB_FRAME_HEADER) {
			if (iqb_get(p->data + need - 4, 4) == iqb_crc32(p->data, need - 4)) {
				*message = (struct iqb_message){.type = p->data[2], .sequence = p->data[3],
								.payload = p->data + IQB_FRAME_HEADER,
								.bytes = need - IQB_FRAME_OVERHEAD};
				p->done = need;
				return true;
			}
			p->errors++;
			drop(p, 1);
		}
	}
}
