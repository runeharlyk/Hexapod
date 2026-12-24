#pragma once

#include <power/overload_guard.h>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <optional>

/**
 * Every reading of the servos' currents from one clearing to the next, over any number of runs: the sides' sums, which
 * are read all the time an alarm lasts and never without one, the legs' own currents and their flags. Once full it
 * keeps what it has and counts the rest. Written by tasks that may interrupt each other, on the control loop's core;
 * read and cleared only while the servos are off.
 */
class CurrentRecord {
  public:
    // simulation/main_board_currents.py reads these numbers and the entries' bytes.
    enum class What : uint8_t {
        SUM = 0,   // mA, by side: right, left
        LEG = 1,   // mA, by leg
        OVER = 2,  // a bit for each of a side's legs that passed its limit since its flags were last read
        ON = 3,    // the supply was switched on
        ENDED = 4, // and off, by the alarm for the ServoBlock in value, or for a reason of others for NONE
    };
    static constexpr int16_t NO_ANSWER = INT16_MIN;

    struct Entry {
        uint32_t atUs; // when the reading began, on the alarm's clock, which starts again after 71 minutes
        int16_t value;
        What what;
        uint8_t index;
    };
    static_assert(sizeof(Entry) == 8);

    void keepIn(Entry* entries, size_t capacity) {
        _entries = entries;
        _capacity = entries ? capacity : 0;
    }

    void reading(const OverloadGuard::Reading& reading, int64_t startedAt, std::optional<int> value) {
        switch (reading.what) {
            case OverloadGuard::Reading::SUM: return add(startedAt, What::SUM, reading.index, value);
            case OverloadGuard::Reading::LEG: return add(startedAt, What::LEG, reading.index, value);
            case OverloadGuard::Reading::FLAGS:
                if (value != 0) add(startedAt, What::OVER, reading.index, value);
        }
    }
    void on(int64_t now) {
        _on = true;
        add(now, What::ON, 0, 0);
    }
    // Nothing unless it was on.
    void ended(int64_t now, ServoBlock cause) {
        if (_on.exchange(false)) add(now, What::ENDED, 0, static_cast<int>(cause));
    }

    void clear() { _added = 0; }
    const Entry* entries() const { return _entries; }
    size_t size() const { return _added < _capacity ? _added.load() : _capacity; }
    size_t lost() const { return _added - size(); }

  private:
    void add(int64_t at, What what, int index, std::optional<int> value) {
        const size_t i = _added++;
        if (i < _capacity)
            _entries[i] = {static_cast<uint32_t>(at), static_cast<int16_t>(value.value_or(NO_ANSWER)), what,
                           static_cast<uint8_t>(index)};
    }

    Entry* _entries = nullptr;
    size_t _capacity = 0;
    std::atomic<size_t> _added {0};
    std::atomic<bool> _on {false};
};
