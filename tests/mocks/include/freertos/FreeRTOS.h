#ifndef MOCK_FREERTOS_H
#define MOCK_FREERTOS_H

#include <pthread.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef int BaseType_t;
typedef unsigned int UBaseType_t;
typedef uint32_t TickType_t;

#define pdFALSE ((BaseType_t)0)
#define pdTRUE  ((BaseType_t)1)
#define pdFAIL  pdFALSE
#define pdPASS  pdTRUE

#define portMAX_DELAY       ((TickType_t)0xFFFFFFFFUL)
#define pdMS_TO_TICKS(ms)   ((TickType_t)(ms))
#define configMAX_PRIORITIES 25

#define IRAM_ATTR

typedef struct {
    pthread_mutex_t lock;
} portMUX_TYPE;

#define portMUX_INITIALIZER_UNLOCKED { PTHREAD_MUTEX_INITIALIZER }

#define portENTER_CRITICAL(mux)     pthread_mutex_lock(&(mux)->lock)
#define portEXIT_CRITICAL(mux)      pthread_mutex_unlock(&(mux)->lock)
#define portENTER_CRITICAL_ISR(mux) pthread_mutex_lock(&(mux)->lock)
#define portEXIT_CRITICAL_ISR(mux)  pthread_mutex_unlock(&(mux)->lock)
#define portYIELD_FROM_ISR(woken)   do { (void)(woken); } while (0)

#ifdef __cplusplus
}
#endif

#endif /* MOCK_FREERTOS_H */
