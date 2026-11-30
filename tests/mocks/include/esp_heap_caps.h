#ifndef MOCK_ESP_HEAP_CAPS_H
#define MOCK_ESP_HEAP_CAPS_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MALLOC_CAP_DMA      (1U << 2)
#define MALLOC_CAP_INTERNAL (1U << 11)

void *heap_caps_aligned_calloc(size_t alignment, size_t n, size_t size, uint32_t caps);
void heap_caps_free(void *ptr);

#ifdef __cplusplus
}
#endif

#endif /* MOCK_ESP_HEAP_CAPS_H */
