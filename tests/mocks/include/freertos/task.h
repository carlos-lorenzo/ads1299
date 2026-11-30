#ifndef MOCK_FREERTOS_TASK_H
#define MOCK_FREERTOS_TASK_H

#include "freertos/FreeRTOS.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct mock_task *TaskHandle_t;
typedef void (*TaskFunction_t)(void *);

typedef enum {
    eNoAction = 0,
    eSetBits,
    eIncrement,
    eSetValueWithOverwrite,
    eSetValueWithoutOverwrite,
} eNotifyAction;

void vTaskDelay(TickType_t ticks);
void vTaskDelete(TaskHandle_t task);
BaseType_t xTaskCreatePinnedToCore(TaskFunction_t task_code,
                                   const char *name,
                                   uint32_t stack_depth,
                                   void *parameters,
                                   UBaseType_t priority,
                                   TaskHandle_t *created_task,
                                   BaseType_t core_id);

uint32_t ulTaskNotifyTake(BaseType_t clear_count_on_exit, TickType_t ticks_to_wait);
void vTaskNotifyGiveFromISR(TaskHandle_t task, BaseType_t *higher_priority_task_woken);
BaseType_t xTaskNotifyGive(TaskHandle_t task);
BaseType_t xTaskNotify(TaskHandle_t task, uint32_t value, eNotifyAction action);
BaseType_t xTaskNotifyWait(uint32_t bits_to_clear_on_entry,
                           uint32_t bits_to_clear_on_exit,
                           uint32_t *notification_value,
                           TickType_t ticks_to_wait);

#ifdef __cplusplus
}
#endif

#endif /* MOCK_FREERTOS_TASK_H */
