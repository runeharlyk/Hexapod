#pragma once

#include <esp_heap_caps.h>
#include <esp_system.h>
#include <new>
#include <utility>

/**
 * An object that lives in PSRAM for as long as the program. Only for what tasks touch: an interrupt that runs while the
 * flash is written cannot reach it. CONFIG_SPIRAM_ALLOW_BSS_SEG_EXTERNAL_MEMORY would do the same for a static one, and
 * move the WiFi, IP and Bluetooth libraries' data along with it.
 */
template <typename T, typename... Args>
T& inPsram(Args&&... args) {
    void* memory = heap_caps_malloc(sizeof(T), MALLOC_CAP_SPIRAM);
    if (!memory) esp_system_abort("no PSRAM for a static object");
    return *new (memory) T {std::forward<Args>(args)...};
}
