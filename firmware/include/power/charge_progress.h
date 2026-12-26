#pragma once

#include <power/charge_control.h>
#include <array>

/**
 * Whether the robot is to be switched off to charge: while it runs, it can take all the charger gives, from a weak port
 * at any charge and for an empty pack from every port. The pack's voltage tells, by not rising while USB is in.
 */
class ChargeProgress {
  public:
    static constexpr int MINUTES = 5;
    // PROPOSED: a pack that takes 0.5 A rises by some 4 mV a minute where its curve is flattest (estimated).
    static constexpr float LEAST_RISE_V = 0.01f;

    // Once a second, with the pack's voltage, 0 V while it cannot be read.
    void poll(ChargeState state, float volts) {
        if (state != ChargeState::CHARGING && state != ChargeState::NOT_NOW && state != ChargeState::NO_PACK) {
            *this = {};
            return;
        }
        if (volts <= 0) return;
        _sum += volts;
        if (++_polls < POLLS_A_MINUTE) return;
        const float mean = _sum / POLLS_A_MINUTE;
        _sum = 0;
        _polls = 0;
        float& fiveAgo = _means[_minutes % MINUTES];
        _stalled = mean - fiveAgo < LEAST_RISE_V;
        fiveAgo = mean;
        _minutes++;
    }

    bool stalled() const { return _stalled; }

  private:
    static constexpr int POLLS_A_MINUTE = 60;

    std::array<float, MINUTES> _means {}; // 0 V for a minute not taken yet, over which every pack has risen
    int _minutes = 0;
    float _sum = 0;
    int _polls = 0;
    bool _stalled = false;
};
