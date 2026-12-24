#pragma once

#include <esp_heap_caps.h>
#include <esp_log.h>

// Internal DMA RAM is the binding constraint here, and total free heap hides it: PSRAM dominates.
inline void logHeap(const char *stage) {
    ESP_LOGW("heap", "HEAP %-18s internal=%6u largestInt=%6u DMA=%6u largestDMA=%6u", stage,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_DMA),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_DMA));
}
