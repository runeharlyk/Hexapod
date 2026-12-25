#pragma once

#include <cstdint>

// What the app is told of the charge, in the order of socket_message_ChargeState.
enum class ChargeState : uint8_t {
    UNPLUGGED,
    CHARGING,
    TOPPING_UP,  // at the charge voltage, where a charge stays while the robot is on
    NOT_NOW,     // plugged in, and yet the charger does not charge: a weak supply, or it has just begun
    NO_PACK,     // none proven, and the port too weak to charge beside the logic it feeds
    TEMPERATURE, // the cells are too cold or too hot, or the thermistor is off
    TIMER,       // the charge took longer than the charger's 12 h
    FAULT,       // the supply's voltage or the charger's temperature is too high
    SETTINGS,    // the charger does not hold what was written, or does not answer: charging was told to stop
    PACK_TIMER,  // no pack was proven in the time an unproven one is charged
};

// What the pack check says of the pack; UNCHECKED where none runs.
enum class Pack : uint8_t { PROVEN, UNPROVEN, UNCHECKED };

inline const char* name(ChargeState state) {
    switch (state) {
        case ChargeState::UNPLUGGED: return "unplugged";
        case ChargeState::CHARGING: return "charging";
        case ChargeState::TOPPING_UP: return "topping up";
        case ChargeState::NOT_NOW: return "not charging";
        case ChargeState::NO_PACK: return "no pack to charge";
        case ChargeState::TEMPERATURE: return "the cells' temperature, or no thermistor";
        case ChargeState::TIMER: return "the charger's timer ran out";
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
    // A pack that has reached this since the timer ran out is charged again once it is below.
    static constexpr float FULL_V = 8.0f;
    // How long an unproven pack is charged from one plug to the next: the chip's own fixed precharge timer (SLUSD89B,
    // 8.3.4.6, page 23), counted here because each pack check stops the charge, which clears the chip's.
    static constexpr int64_t UNPROVEN_MS = 2 * 60 * 60 * 1000;

    explicit ChargeControl(Charger& charger) : _charger(charger) {}

    // About once a second, 0 V while the battery cannot be read, and not while the pack check loads the net.
    ChargeState poll(int inputMilliamps, bool allowed, Pack pack, float volts, int64_t nowMs) {
        const auto status = _charger.status();
        noteUnproven(!status || status->plugged, pack, nowMs);
        const bool held = status && settle(*status, inputMilliamps);
        if (status) noteTimer(*status, volts);
        const bool charges = held && allowed && !_timedOut && !unprovenTooLong();
        const bool switched =
            _charger.charges() == charges || (_charger.setCharging(charges) && _charger.charges() == charges);
        _chargesUnproven = pack == Pack::UNPROVEN && (charges || !switched);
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
            case Charger::Charging::TRICKLE:
            case Charger::Charging::PRECHARGE:
            case Charger::Charging::FAST: return ChargeState::CHARGING;
            case Charger::Charging::TAPER:
            case Charger::Charging::TOP_OFF:
            case Charger::Charging::DONE: return ChargeState::TOPPING_UP;
            default: return ChargeState::NOT_NOW;
        }
    }

  private:
    bool unprovenTooLong() const { return _unprovenMs >= UNPROVEN_MS; }

    // The time since the last poll, the check between them included, if that one left an unproven pack charging.
    void noteUnproven(bool plugged, Pack pack, int64_t nowMs) {
        if (!plugged)
            _unprovenMs = 0;
        else if (_chargesUnproven && pack == Pack::UNPROVEN)
            _unprovenMs += nowMs - _polledAt;
        _polledAt = nowMs;
    }

    // A pack that is not full when the timer runs out may be faulty, so only pulling the plug lets it charge again.
    // Kept here, since each stop of the charge, the pack check's too, clears the chip's timer.
    void noteTimer(const typename Charger::Status& status, float volts) {
        if (status.timerExpired && !_timedOut) {
            _timedOut = true;
            _filled = false;
        }
        if (volts >= FULL_V) _filled = true;
        if (!status.plugged || (_filled && volts > 0 && volts < FULL_V)) _timedOut = false;
    }

    // Whether the chip holds every setting, those it did not hold written again with charging stopped.
    bool settle(const typename Charger::Status& status, int inputMilliamps) {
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
    int64_t _unprovenMs = 0; // charged since the plug went in
    int64_t _polledAt = 0;
    bool _chargesUnproven = false;
    bool _timedOut = false;
    bool _filled = false; // since the timer ran out
};
