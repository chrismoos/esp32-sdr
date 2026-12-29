/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PULSE_H_
#define PULSE_H_

#include <stdbool.h>
#include <stdint.h>

#include "iqb_timebase.h"

/* Local time is the 80 MHz capture timer times 3, extended to 64 bits. */
void pulse_init(int gpio);
void pulse_poll(struct iqb_sync *sync);
/* Local time of the calling core's cycle counter value ccount, read within the last second. */
uint64_t pulse_local_time(uint32_t ccount);

#endif
