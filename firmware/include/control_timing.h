#pragma once

#include <atomic>
#include <cstdint>

// The control loop's own count of its ticks since boot, written by the control task alone. Exact whatever the link
// drops, where telemetry's per-tick samples load the link they are measured over.
struct ControlTiming {
    std::atomic<uint32_t> ticks {0};
    std::atomic<uint32_t> overruns {0}; // ticks still at work when the next was due
    std::atomic<uint32_t> busyUs {0};   // time at work, wrapping every 71.6 min of it

    void record(uint32_t workUs, bool overran) {
        busyUs.fetch_add(workUs, std::memory_order_relaxed);
        if (overran) overruns.fetch_add(1, std::memory_order_relaxed);
        ticks.fetch_add(1, std::memory_order_relaxed);
    }
};
