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
};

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

    explicit ChargeControl(Charger& charger) : _charger(charger) {}

    // About once a second, 0 V while the battery cannot be read, and not while the pack check loads the net.
    ChargeState poll(int inputMilliamps, bool allowed, float volts) {
        const auto status = _charger.status();
        const bool held = status && settle(*status, inputMilliamps);
        if (status) noteTimer(*status, volts);
        const bool charges = held && allowed && !_timedOut;
        const bool switched =
            _charger.charges() == charges || (_charger.setCharging(charges) && _charger.charges() == charges);
        const bool served = (held || switched) && _charger.serveWatchdog();
        if (!held || !switched || !served) return ChargeState::SETTINGS;
        if (status->fault) return ChargeState::FAULT;
        if (!status->plugged) return ChargeState::UNPLUGGED;
        if (!status->powerGood) return ChargeState::NOT_NOW;
        if (status->temperature) return ChargeState::TEMPERATURE;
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
    bool _timedOut = false;
    bool _filled = false; // since the timer ran out
};
