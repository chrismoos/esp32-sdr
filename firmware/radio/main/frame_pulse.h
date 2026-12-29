/* SPDX-License-Identifier: Apache-2.0 */
#ifndef FRAME_PULSE_H_
#define FRAME_PULSE_H_

#include <stdbool.h>
#include <stdint.h>

void frame_pulse_init(void);
/* The pin is only driven during a stream, because the wire may connect to a board that has just changed its role. */
void frame_pulse_drive(int gpio, bool on);
/* Sends the pulse of a frame that starts `into` cycles after its slot. slot_cycle is on the calling core's counter. The
 * pulse peripheral waits for the time. False when it had passed, and then there is no pulse. */
bool frame_pulse(uint32_t slot_cycle, uint32_t into, uint64_t frame);

#endif
