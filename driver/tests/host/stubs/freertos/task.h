/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

typedef void *TaskHandle_t;
#define tskNO_AFFINITY 0x7fffffff
void vTaskDelay(int ticks);
void vTaskNotifyGiveFromISR(TaskHandle_t task, BaseType_t *woken);
static inline int xTaskGetCoreID(TaskHandle_t task)
{
	(void)task;
	return 1;
}
