#pragma once

// Host stand-in for ESP-IDF's esp_timer.h, read from host_clock.

#include <host_clock.h>
#include <utility>

inline int64_t esp_timer_get_time() {
    const int64_t us = host_clock::nowUs();
    if (host_clock::afterRead) std::exchange(host_clock::afterRead, nullptr)();
    return us;
}
