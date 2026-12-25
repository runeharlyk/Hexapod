#pragma once

#include <algorithm>
#include <cstdint>

// The order and pace in which limp servos of the new robot are switched on, each from an unknown angle to its first
// pose. A servo that starts draws its stall current, up to twice that while it brakes, so all at once they would trip
// the overload alarm (19 A), and the three of a leg its leg's (7.5 A). GAP_S apart no more than four turn at once.
// The coxas go first, which parts the legs; then the femurs, so that a stand-up can lift every foot off the floor
// before a knee moves, as a knee that opens with its foot pressed on the floor can jam there. Two servos in a row are
// on different sides, whose currents are limited apart, and on legs that are not neighbours.
class ServosInTurn {
  public:
    static constexpr int COUNT = 18;
    static constexpr float GAP_S = 0.15f;
    static constexpr float LAST_S = GAP_S * (COUNT - 1);

    void begin() {
        _seconds = 0;
        _running = true;
    }
    void end() { _running = false; }
    bool running() const { return _running; }
    void step(float dt) { _seconds += dt; }
    // A bit per servo, in servo order, that has had its turn.
    uint32_t started() const { return startedBy(_seconds); }

    static uint32_t startedBy(float seconds) {
        constexpr int LEGS[6] = {0, 5, 1, 3, 2, 4};
        const int turns = std::min(1 + static_cast<int>(seconds / GAP_S), COUNT);
        uint32_t servos = 0;
        for (int turn = 0; turn < turns; ++turn) servos |= 1u << (LEGS[turn % 6] * 3 + turn / 6);
        return servos;
    }

  private:
    float _seconds = 0;
    bool _running = false;
};
