/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

#include "esp_err.h"

#define ETS_INTERNAL_TIMER1_INTR_SOURCE (-2)
#define ESP_INTR_FLAG_LEVEL3 1
#define ESP_INTR_FLAG_IRAM 2
typedef void *intr_handle_t;
esp_err_t esp_intr_alloc(int source, int flags, void (*handler)(void *), void *arg, intr_handle_t *handle);
esp_err_t esp_intr_free(intr_handle_t handle);
esp_err_t esp_intr_disable(intr_handle_t handle);
