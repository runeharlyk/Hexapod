#pragma once

#include <functional>
#include <map>
#include <mutex>

/**
 * Settings saved once the robot stands still. A flash write stops every task on both cores, so on a board with an
 * overload alarm no proof can reach it meanwhile (overload_guard.h), and a leg that pushes hard at that moment would
 * cost a walking robot its servos. The new value is in force at once; only its file waits, and power lost before then
 * leaves the old one.
 */
namespace flash_writes {

// Whether the flash may be written now; unset on a board without the alarm, which writes at any time.
inline bool (*allowed)() = nullptr;

inline std::mutex lock;
inline std::map<const void*, std::function<void()>> waiting; // by the settings they save, the lock's

inline bool mayWrite() { return !allowed || allowed(); }

// `write` reads the settings when it runs, so one that waits already saves this change too.
inline void save(const void* settings, std::function<void()> write) {
    if (!allowed) return write();
    std::lock_guard<std::mutex> held(lock);
    if (mayWrite()) {
        waiting.erase(settings);
        write();
    } else {
        waiting[settings] = std::move(write);
    }
}

// Service task, every pass.
inline void flush() {
    std::lock_guard<std::mutex> held(lock);
    while (!waiting.empty() && mayWrite()) {
        waiting.begin()->second();
        waiting.erase(waiting.begin());
    }
}

// Before the settings' files are erased, which a save that still waits would bring back.
inline void drop() {
    std::lock_guard<std::mutex> held(lock);
    waiting.clear();
}

} // namespace flash_writes
