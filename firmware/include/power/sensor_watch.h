#pragma once

#include <peripherals/drivers/ina3221.h>
#include <power/servo_supply.h>
#include <power/step_rate_limit.h>
#include <algorithm>
#include <array>
#include <cstdint>
#include <optional>
#include <utility>

/**
 * What is read of the current sensors whether an alarm is up or not, one transfer every INTERVAL_US: six legs' currents
 * and then one of the sensors' settings, in turn, so a leg comes round every 0.12 s and a setting every 1.4 s.
 *
 * A leg may not go on drawing more than its three servos can, which the overload alarm does not see below LIMITS: three
 * stalled MG92Bs take 3.75 A, a servo reversed at speed twice its stall for a moment. So the limit has to be passed for
 * READINGS in a row, over a second. A sensor that lost its settings raises no alarm, nor does a silent one.
 *
 * Both sides' sums are read beside that, for the walk to slow down before the alarm (step_rate_limit.h).
 */
class SensorWatch {
  public:
    static constexpr int LASTING_LIMIT_MA = 5000; // to be confirmed by the stall test
    static constexpr int READINGS = 10;
    static constexpr int64_t INTERVAL_US = 17000;
    static constexpr int MISSES = 3; // of a sensor in a row
    // Two readings of a leg missed.
    static constexpr int64_t STALE_US = 300000;
    using SixLegs = std::array<int, 6>;

    void restart(int64_t now) {
        *this = SensorWatch {};
        _dueAt = now;
    }

    int64_t dueAt() const { return _dueAt; }

    struct Turn {
        enum { LEG, SETTING } what;
        int leg;
        int side, setting;
    };

    Turn take(int64_t now) {
        _dueAt = now + INTERVAL_US;
        const int turn = _turn;
        _turn = (_turn + 1) % (TURNS * 2 * Ina3221::SETTINGS);
        const int round = turn / TURNS;
        if (turn % TURNS < 6) return {Turn::LEG, turn % TURNS, 0, 0};
        return {Turn::SETTING, 0, round % 2, round / 2};
    }

    // Each returns why the servos are to be switched off, or NONE. A reading that failed says nothing about its leg.
    ServoBlock legRead(int leg, std::optional<int> milliamps, int64_t now) {
        if (!milliamps) return missed(leg / 3);
        _misses[leg / 3] = 0;
        if (stale(leg, now)) _over[leg] = 0;
        _milliamps[leg] = *milliamps;
        _readAt[leg] = now;
        _over[leg] = *milliamps > LASTING_LIMIT_MA ? _over[leg] + 1 : 0;
        return _over[leg] >= READINGS ? ServoBlock::LEG_OVERLOAD : ServoBlock::NONE;
    }

    ServoBlock settingRead(int side, Ina3221::Check found) {
        if (found == Ina3221::Check::SILENT) return missed(side);
        _misses[side] = 0;
        return found == Ina3221::Check::RIGHT ? ServoBlock::NONE : ServoBlock::CURRENT_SENSOR;
    }

    // A side's sum, which counts with the other's of the same moment.
    void sumRead(int side, std::optional<int> milliamps, int64_t now) {
        _sums[side] = milliamps;
        _sumAt[side] = now;
        if (!_sums[0] || !_sums[1] || now - _sumAt[1 - side] > SAME_MOMENT_US) return;
        _highestMa = std::max(_highestMa.value_or(0), *_sums[0] + *_sums[1]);
    }

    // What was read since the last call, none without both sums.
    std::optional<ServoLoad> takeLoad() {
        const std::optional<int> highest = std::exchange(_highestMa, std::nullopt);
        if (!highest) return std::nullopt;
        return ServoLoad {*highest, *std::max_element(_over.begin(), _over.end()) >= READINGS / 2};
    }

    // None before all six were read, or when one's reading is old.
    std::optional<SixLegs> milliamps(int64_t now) const {
        for (int leg = 0; leg < 6; leg++)
            if (stale(leg, now)) return std::nullopt;
        return _milliamps;
    }

  private:
    static constexpr int TURNS = 7;
    static constexpr int64_t SAME_MOMENT_US = 1000;

    bool stale(int leg, int64_t now) const { return !_readAt[leg] || now - *_readAt[leg] > STALE_US; }
    ServoBlock missed(int side) { return ++_misses[side] >= MISSES ? ServoBlock::CURRENT_SENSOR : ServoBlock::NONE; }

    int64_t _dueAt = 0;
    int _turn = 0;
    int _misses[2] = {};
    SixLegs _milliamps {};
    std::array<int, 6> _over {};
    std::array<std::optional<int64_t>, 6> _readAt {};
    std::optional<int> _sums[2] = {};
    int64_t _sumAt[2] = {};
    std::optional<int> _highestMa;
};
