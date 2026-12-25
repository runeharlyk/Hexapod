#pragma once

// The host builds' stand-in for the ESP32's microsecond timer: time only moves when the caller
// advances it, so a host run is deterministic and can run faster or slower than real time.

#include <cstdint>
#include <functional>

namespace host_clock {

inline int64_t &nowUs() {
    static int64_t us = 1;
    return us;
}

inline void advance(int64_t us) { nowUs() += us; }

/** Runs once, right after the timer is read next: what other tasks do while the one that read it is still at work. */
inline std::function<void()> afterRead;

} // namespace host_clock
