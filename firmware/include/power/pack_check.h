#pragma once

#include <power/power_policy.h>
#include <cstdint>
#include <optional>

/**
 * Is a pack there? The charger stops charging and loads the battery's net for a second: only a pack holds it up, since
 * the net's 0.6 mF fall below 1 V within 0.8 s (computed). A check that a start cut short is ended by the next one, so
 * charging never stays off.
 */
template <typename Charger>
class PackCheck {
  public:
    static constexpr int64_t LOAD_MS = 1000;
    static constexpr float ABSENT_BELOW_V = 1.0f;

    explicit PackCheck(Charger& charger) : _charger(charger) {}

    bool running() const { return _loadedAt || _unloading; }

    // Starts over when one runs: USB plugged in or out under the load spoils the reading.
    void start(int64_t nowMs) {
        _result = PowerPolicy::PackCheck::UNKNOWN;
        _loadedAt.reset();
        _unloading = !_charger.loadBattery();
        if (!_unloading) _loadedAt = nowMs;
    }

    // The result, on the step that has put the charger back; UNKNOWN when the load could not be switched on. A charger
    // that does not take its settings back is tried on each step.
    std::optional<PowerPolicy::PackCheck> step(float volts, int64_t nowMs) {
        if (_loadedAt && nowMs - *_loadedAt >= LOAD_MS) {
            _result = volts < ABSENT_BELOW_V ? PowerPolicy::PackCheck::ABSENT : PowerPolicy::PackCheck::PRESENT;
            _loadedAt.reset();
            _unloading = true;
        }
        if (!_unloading || !_charger.unloadBattery()) return std::nullopt;
        _unloading = false;
        return _result;
    }

  private:
    Charger& _charger;
    std::optional<int64_t> _loadedAt;
    bool _unloading = false;
    PowerPolicy::PackCheck _result = PowerPolicy::PackCheck::UNKNOWN;
};
