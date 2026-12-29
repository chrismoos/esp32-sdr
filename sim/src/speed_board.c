/* SPDX-License-Identifier: Apache-2.0 */
#include <stdlib.h>
#include <string.h>

#include "iqb_link.h"

struct speed_board {
	struct iqb_board board;
	struct iqb_parser parser;
	struct iqb_speed speed;
};

struct speed_board *speed_board_new(uint8_t role)
{
	struct speed_board *b = calloc(1, sizeof(*b));

	if (b) {
		b->board = (struct iqb_board){.role = role, .serial = {1, 2, 3, 4, 5, 6}, .firmware = "simulated"};
	}
	return b;
}

void speed_board_free(struct speed_board *b)
{
	free(b);
}

size_t speed_board_take(struct speed_board *b, uint64_t now, const uint8_t *in, size_t bytes, uint8_t *out, uint32_t *reply)
{
	const uint8_t *next = in;
	struct iqb_message m;

	*reply = 0;
	if (iqb_parse(&b->parser, &next, &bytes, &m) &&
	    !iqb_speed_message(&b->speed, now, b->parser.errors, &m, out, reply)) {
		*reply = m.type == IQB_INFO ? iqb_build_info(out, &m, &b->board) : iqb_build_result(out, &m, IQB_BAD_MESSAGE);
	}
	return (size_t)(next - in);
}

uint32_t speed_board_next(struct speed_board *b, uint64_t now, uint8_t *out)
{
	return iqb_speed_next(&b->speed, now, out);
}
