#pragma once

#include <cstdint>
#include <optional>

// What the app is told of the charge, in the order of socket_message_ChargeState.
enum class ChargeState : uint8_t {
    UNPLUGGED,
    CHARGING,
    TOPPING_UP,  // at the charge voltage, where a charge stays while the robot is on
    NOT_NOW,     // plugged in, and yet the charger does not charge: a weak supply, or it has just begun
    NO_PACK,     // none proven, and the port too weak to charge beside the logic it feeds
    TEMPERATURE, // the cells are too cold or too hot, or the thermistor is off
    TIMER,       // the pack charged for 12 h and was not full
    FAULT,       // the supply's voltage or the charger's temperature is too high
    SETTINGS,    // the charger does not hold what was written, or does not answer: charging was told to stop
    PACK_TIMER,  // the pack charged for 2 h and was not proven
};

// What the pack check says of the pack; UNCHECKED where none runs, which is no proof.
enum class Pack : uint8_t { PROVEN, UNPROVEN, UNCHECKED };

inline const char* name(ChargeState state) {
    switch (state) {
        case ChargeState::UNPLUGGED: return "unplugged";
        case ChargeState::CHARGING: return "charging";
        case ChargeState::TOPPING_UP: return "topping up";
        case ChargeState::NOT_NOW: return "not charging";
        case ChargeState::NO_PACK: return "no pack to charge";
        case ChargeState::TEMPERATURE: return "the cells' temperature, or no thermistor";
        case ChargeState::TIMER: return "not full in 12 h of charging";
        case ChargeState::FAULT: return "the supply's voltage or the charger's temperature";
        case ChargeState::SETTINGS: return "the charger does not hold its settings";
        case ChargeState::PACK_TIMER: return "no pack proven in 2 h of charging";
    }
    return "?";
}

/**
 * Lets the charger charge only while it holds Charger::SETTINGS and the input limit, which it reads back on every poll.
 * One that differs is written again with charging stopped, and charging is allowed once all read back right. Every poll
 * serves the watchdog, a stopped charge too, since the chip would start it again. One that keeps neither its settings
 * nor the stop is left to its watchdog, which puts back its own safe defaults.
 */
template <typename Charger>
class ChargeControl {
  public:
    // A pack that has reached this at rest since its time was over is charged again once it is below.
    static constexpr float FULL_V = 8.0f;
    // How long a pack is charged from one plug to the next or until it was full, and how long one that is not proven
    // from plug to plug: the chip's own safety and precharge timers (SLUSD89B, 8.3.4.6, page 23), counted here because
    // each stop of the charge, for a pack check or to write a setting, clears the chip's. That one also runs at half
    // the rate while the input is limited, so it ends an undisturbed charge after 12 to 24 h and is only the backup.
    static constexpr int64_t CHARGE_MS = 12 * 60 * 60 * 1000;
    static constexpr int64_t UNPROVEN_MS = 2 * 60 * 60 * 1000;

    explicit ChargeControl(Charger& charger) : _charger(charger) {}

    // About once a second, 0 V while the battery cannot be read, and not while the pack check loads the net.
    ChargeState poll(int inputMilliamps, bool allowed, Pack pack, float volts, int64_t nowMs) {
        const auto status = _charger.status();
        const int64_t charged = _charges ? nowMs - _polledAt : 0;
        _polledAt = nowMs;
        noteUnproven(!status || status->plugged, pack, charged);
        noteTimer(status, volts, charged);
        const bool held = status && settle(*status, inputMilliamps);
        const bool charges = held && allowed && !_timedOut && !unprovenTooLong();
        const bool switched =
            _charger.charges() == charges || (_charger.setCharging(charges) && _charger.charges() == charges);
        _charges = charges || !switched;
        const bool served = (held || switched) && _charger.serveWatchdog();
        if (!held || !switched || !served) return ChargeState::SETTINGS;
        if (status->fault) return ChargeState::FAULT;
        if (!status->plugged) return ChargeState::UNPLUGGED;
        if (!status->powerGood) return ChargeState::NOT_NOW;
        if (status->temperature) return ChargeState::TEMPERATURE;
        if (unprovenTooLong()) return ChargeState::PACK_TIMER;
        if (_timedOut) return ChargeState::TIMER;
        if (!allowed) return ChargeState::NO_PACK;
        switch (status->charging) {
            case Charging::TRICKLE:
            case Charging::PRECHARGE:
            case Charging::FAST: return ChargeState::CHARGING;
            case Charging::TAPER:
            case Charging::TOP_OFF:
            case Charging::DONE: return ChargeState::TOPPING_UP;
            default: return ChargeState::NOT_NOW;
        }
    }

  private:
    using Status = typename Charger::Status;
    using Charging = typename Charger::Charging;

    bool unprovenTooLong() const { return _unprovenMs >= UNPROVEN_MS; }

    // `charged` is the time since the last poll, a check between them included, if that one left the pack charging.
    void noteUnproven(bool plugged, Pack pack, int64_t charged) {
        if (!plugged)
            _unprovenMs = 0;
        else if (pack != Pack::PROVEN)
            _unprovenMs += charged;
    }

    // A pack that is not full when the time is over may be faulty, so only pulling the plug lets it charge again. A
    // silent chip may charge on.
    void noteTimer(const std::optional<Status>& status, float volts, int64_t charged) {
        if (!status || status->charging != Charging::OFF) _chargedMs += charged;
        if (status && (!status->plugged || status->charging == Charging::DONE)) _chargedMs = 0;
        if (!_timedOut) {
            _timedOut = _chargedMs >= CHARGE_MS || (status && status->timerExpired);
            _filled = false;
            return; // under charge a pack reads higher than it is
        }
        if (volts >= FULL_V) _filled = true;
        if (status && (!status->plugged || (_filled && volts > 0 && volts < FULL_V))) {
            _timedOut = false;
            _chargedMs = 0;
        }
    }

    // Whether the chip holds every setting, those it did not hold written again with charging stopped.
    bool settle(const Status& status, int inputMilliamps) {
        bool stopped = false;
        const auto holds = [&](const typename Charger::Setting& setting) {
            if (_charger.holds(setting) == true) return true;
            stopped = stopped || _charger.setCharging(false);
            return stopped && _charger.put(setting) && _charger.holds(setting) == true;
        };
        bool all = true;
        for (const auto& setting : Charger::SETTINGS) all = holds(setting) && all;
        // The chip writes this one itself until it has detected the supply.
        if (status.powerGood) all = holds(Charger::input(inputMilliamps)) && all;
        return all;
    }

    Charger& _charger;
    int64_t _chargedMs = 0;  // since the plug went in or the pack was full
    int64_t _unprovenMs = 0; // since the plug went in
    int64_t _polledAt = 0;
    bool _charges = false; // as the last poll left it
    bool _timedOut = false;
    bool _filled = false; // since the time was over
};
