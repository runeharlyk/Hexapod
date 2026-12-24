#pragma once

#include <power/servo_supply.h>
#include <algorithm>
#include <cstdint>
#include <optional>

#define OVERLOAD_INLINE __attribute__((always_inline)) inline

/**
 * When an overload alarm has to end in a cut of the servos' supply. The battery's own protector may cut everything, the
 * processor too, 2.4 ms after the pack passes 21.3 A, so the servos must be off before that: from an alarm on, the
 * supply is cut DUE_US later unless readings prove the load harmless, which gives it DUE_US more from the moment the
 * oldest of them began, and so on until the alarm ends. A bus that hangs or a task that does not run gives no proof.
 *
 * It takes four readings, a transfer each: either side's flags of the legs over their own limit, since the sum counts
 * no more of a leg than its sensor can show, and either side's sum. A flag stays until it is read, however short the
 * peak was, so a flagged leg's own current is read too. Each proof keeps its own date and the oldest is renewed next,
 * so one that a peak spoiled is tried again at once.
 *
 * Decisions alone, on one clock in microseconds: the caller keeps two calls from running at once, sets its timer to
 * nextTimer() after each and cuts when timer() says so (overload_alarm.cpp). Inlined, since interrupts that run
 * without the flash call them.
 */
class OverloadGuard {
  public:
    // The sensors see an overload within 0.92 ms and the protector waits 2.4 ms, so 1.4 ms at the very most.
    static constexpr int64_t DUE_US = 1200;
    // Between two rounds of readings, for a task that waits for the bus to get it.
    static constexpr int64_t GAP_US = 60;
    // Three conversions of 154 us at the most.
    static constexpr int64_t CONVERSIONS_US = 462;
    // The protector's least limit is reached at 19.1 A, from the worst voltages and the sensors' 2 %.
    static constexpr int LIMIT_MA = 19000;
    // A sensor raises the alarm from here on, so while both are quiet the total is under LIMIT_MA.
    static constexpr int SIDE_LIMIT_MA = LIMIT_MA / 2;
    // Under the 8.19 A that a leg's register ends at.
    static constexpr int LEG_LIMIT_MA = 7500;
    // Switching the servos on takes some 20 ms, and more than its three waits of 50 only on a bus that hangs.
    static constexpr int64_t START_US = 200000;
    static constexpr int64_t NEVER = INT64_MAX;

    enum class Timer {
        NOTHING,
        READ, // the next round of readings is due
        CUT,
    };

    // From before the supply rises. It is cut START_US later unless started() comes first, whatever the bus does.
    OVERLOAD_INLINE void watch(int64_t now) {
        *this = OverloadGuard {};
        _state = State::QUIET;
        _startBy = now + START_US;
        for (int64_t &since : _withinSince) since = now;
    }
    OVERLOAD_INLINE void started() { _startBy = NEVER; }
    OVERLOAD_INLINE void release() { _state = State::OFF; }

    // No load of the servos can raise one before they are started, so it is a fault then and gets no time.
    OVERLOAD_INLINE void alarm(int64_t now) {
        _endsAt = NEVER;
        if (_state != State::QUIET) return;
        _state = State::ALARM;
        const int64_t from = starting() ? now - DUE_US : now;
        _sumAt[0] = _sumAt[1] = from;
        for (int64_t &at : _legAt) at = from;
        _milliamps[0] = _milliamps[1] = std::nullopt;
        _readAt = NEVER; // the caller reads at once
    }

    // The pin is high. Reading a sensor's flags clears them, and the datasheet does not say whether the pin follows
    // until the next conversions set them again, so the alarm goes on for these.
    OVERLOAD_INLINE void alarmEnded(int64_t now) {
        if (_state == State::ALARM && _endsAt == NEVER) _endsAt = now + CONVERSIONS_US;
    }

    struct Reading {
        enum { FLAGS, SUM, LEG } what;
        int index; // a side, or a leg
    };

    // The one that renews the oldest proof, or of several as old the one not read for longest; none once all are newer
    // than `since`, or without an alarm.
    OVERLOAD_INLINE std::optional<Reading> nextReading(int64_t since) const {
        if (_state != State::ALARM) return std::nullopt;
        Reading next {};
        int64_t oldest = NEVER, leftAt = NEVER;
        const auto consider = [&](int64_t provenAt, int64_t readAt, Reading reading) {
            if (provenAt > oldest || (provenAt == oldest && readAt >= leftAt)) return;
            oldest = provenAt;
            leftAt = readAt;
            next = reading;
        };
        for (int leg = 0; leg < 6; leg++) {
            const int side = leg / 3;
            if (_suspect[leg]) {
                consider(_legAt[leg], _legReadAt[leg], {Reading::LEG, leg});
            } else {
                consider(_legAt[leg], _flagsReadAt[side], {Reading::FLAGS, side});
            }
        }
        for (int side = 0; side < 2; side++) consider(_sumAt[side], _sumReadAt[side], {Reading::SUM, side});
        return oldest < since ? std::optional(next) : std::nullopt;
    }

    // A bit for each of a side's legs that was over its limit since the last such reading, none when nobody knows. At
    // any time, since the reading clears them. A leg without one is within it once every channel was converted since it
    // last had one.
    OVERLOAD_INLINE void flagsRead(int side, int64_t startedAt, std::optional<int> over, int64_t now) {
        _flagsReadAt[side] = startedAt;
        for (int i = 0; i < 3; i++) {
            const int leg = side * 3 + i;
            const bool within = over && !(*over & 1 << i);
            if (!within) _withinSince[leg] = now;
            _suspect[leg] = over && startedAt - _withinSince[leg] < CONVERSIONS_US;
            if (within && !_suspect[leg]) legWithin(leg, startedAt, now);
        }
    }

    OVERLOAD_INLINE void legRead(int leg, int64_t startedAt, std::optional<int> milliamps, int64_t now) {
        _legReadAt[leg] = startedAt;
        if (milliamps && *milliamps < LEG_LIMIT_MA) legWithin(leg, startedAt, now);
    }

    // A side's sum. Readings that end too late prove nothing, even if the timer's interrupt has not run yet.
    OVERLOAD_INLINE void sumRead(int side, int64_t startedAt, std::optional<int> milliamps, int64_t now) {
        _sumReadAt[side] = startedAt;
        _milliamps[side] = milliamps;
        if (!proving(now) || !_milliamps[0] || !_milliamps[1] || *_milliamps[0] + *_milliamps[1] >= LIMIT_MA) return;
        for (int i = 0; i < 2; i++) _sumAt[i] = std::max(_sumAt[i], _sumReadAt[i]);
    }

    OVERLOAD_INLINE void roundEnded(int64_t now) { _readAt = now + GAP_US; }

    OVERLOAD_INLINE Timer timer(int64_t now) {
        if (!watching()) return Timer::NOTHING;
        // Only a bus that hangs gets here.
        if (now >= _startBy) return cut(ServoBlock::CURRENT_SENSOR), Timer::CUT;
        if (_state != State::ALARM) return Timer::NOTHING;
        if (now >= dueAt()) return cut(ServoBlock::OVERLOAD), Timer::CUT;
        if (now >= _endsAt) {
            _state = State::QUIET;
            return Timer::NOTHING;
        }
        if (now < _readAt) return Timer::NOTHING;
        _readAt = NEVER;
        return Timer::READ;
    }

    // For any other reason, which the caller has to follow with the cut itself: false when it is off already.
    OVERLOAD_INLINE bool cut(ServoBlock why) {
        if (!watching()) return false;
        _state = State::CUT;
        _cause = why;
        return true;
    }

    // Whether the supply may be on.
    OVERLOAD_INLINE bool watching() const { return _state == State::QUIET || _state == State::ALARM; }
    OVERLOAD_INLINE bool starting() const { return watching() && _startBy != NEVER; }
    OVERLOAD_INLINE bool alarming() const { return _state == State::ALARM; }
    // Why it was cut, until watch() is called again; NONE when it was not.
    OVERLOAD_INLINE ServoBlock cause() const { return _cause; }
    // NEVER when nothing is due.
    OVERLOAD_INLINE int64_t nextTimer() const {
        if (!watching()) return NEVER;
        if (_state == State::QUIET) return _startBy;
        return std::min(std::min(_startBy, dueAt()), std::min(_endsAt, _readAt));
    }

  private:
    enum class State { OFF, QUIET, ALARM, CUT };

    OVERLOAD_INLINE int64_t dueAt() const {
        int64_t oldest = std::min(_sumAt[0], _sumAt[1]);
        for (const int64_t at : _legAt) oldest = std::min(oldest, at);
        return oldest + DUE_US;
    }
    OVERLOAD_INLINE bool proving(int64_t now) const { return _state == State::ALARM && now < dueAt(); }

    OVERLOAD_INLINE void legWithin(int leg, int64_t startedAt, int64_t now) {
        if (proving(now)) _legAt[leg] = std::max(_legAt[leg], startedAt);
    }

    State _state = State::OFF;
    ServoBlock _cause = ServoBlock::NONE;
    int64_t _startBy = NEVER;
    int64_t _endsAt = NEVER;
    int64_t _readAt = NEVER;
    // When the readings that prove each part began.
    int64_t _sumAt[2] = {};
    int64_t _legAt[6] = {};
    // Either side's last sum, which proves nothing before it is added to the other's.
    std::optional<int> _milliamps[2] = {};
    int64_t _sumReadAt[2] = {};
    int64_t _flagsReadAt[2] = {};
    int64_t _legReadAt[6] = {};
    // Since when no flag told of a leg, and whether that is too short to prove anything.
    int64_t _withinSince[6] = {};
    bool _suspect[6] = {};
};

#undef OVERLOAD_INLINE
