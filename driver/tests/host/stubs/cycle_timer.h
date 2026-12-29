/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

#include <stdint.h>

void timer_set(uint32_t cycle);
uint32_t timed_write(uint32_t address, uint32_t value);
