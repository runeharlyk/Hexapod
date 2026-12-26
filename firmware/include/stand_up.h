#pragma once

#include <algorithm>
#include <atomic>
#include <leg_design.h>
#include <servos_in_turn.h>

// How the new robot stands up from limp servos: one servo after another (servos_in_turn.h) the legs go out over the
// feet's places with the femurs raised, the femurs set the feet down, and the body rises over feet that stay where they
// are. Sent to the stand in one jump from legs that lie straight out, they would drag the feet inwards under the body's
// weight, with the femur servos at their limit for most of a second in the simulation. The angles of limp servos are
// unknown, so each one's first pose is a jump whatever they are.
class StandUp {
  public:
    // The last servo to start gets 0.45 s for its jump.
    static constexpr float SPREAD_S = ServosInTurn::LAST_S + 0.45f, SET_DOWN_S = 0.6f, RISE_S = 1.05f;

    void begin() {
        _seconds = 0;
        _running = true;
    }
    void end() { _running = false; }
    /** On any task; the rest is the control task's. */
    bool running() const { return _running; }
    void step(float dt) {
        _seconds += dt;
        if (_seconds >= SPREAD_S + SET_DOWN_S + RISE_S) _running = false;
    }

    // A bit per servo that is to be driven by now.
    uint32_t servos() const { return ServosInTurn::startedBy(_seconds); }
    // Whether the body still lies on the floor.
    bool lying() const { return _running && _seconds < SPREAD_S + SET_DOWN_S; }

    // Where a femur stands, in deg, that carries its foot at `standing`.
    float femur(float standing) const {
        return standing + (RAISED_FEMUR_DEG - standing) * (1 - smooth((_seconds - SPREAD_S) / SET_DOWN_S));
    }
    // How far the body is below its height in the stand, in mm.
    float below() const { return RESTING_BELOW_MM * (1 - smooth((_seconds - SPREAD_S - SET_DOWN_S) / RISE_S)); }

  private:
    // From here a foot is clear of the floor wherever its knee is: 85 sin 75 - 95 mm under a hip 25 mm above it.
    static constexpr float RAISED_FEMUR_DEG = 75;
    static constexpr float RESTING_BELOW_MM =
        new_legs::RADIUS_MM[3] - new_legs::STANCE[1][2] - new_legs::RESTING_HIP_HEIGHT_MM;

    static float smooth(float share) {
        const float u = std::clamp(share, 0.f, 1.f);
        return u * u * (3 - 2 * u);
    }

    float _seconds = 0;
    std::atomic<bool> _running {false};
};
