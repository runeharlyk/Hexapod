#pragma once

#include <algorithm>
#include <atomic>
#include <leg_design.h>

// How the new robot stands up from limp servos: the legs go out over the feet's places, just above the floor, are set
// down there, and raise the body over feet that stay where they are. Sent to the stand in one jump from legs that lie
// straight out, they would drag the feet inwards under the body's weight, with the femur servos at their limit for
// most of a second in the simulation. The angles of limp servos are unknown, so the first pose is a jump whatever they
// are, and SPREAD_S the time it is given.
class StandUp {
  public:
    static constexpr float SPREAD_S = 0.8f, SET_DOWN_S = 0.3f, RISE_S = 1.0f;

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

    // What the femurs are raised by over the pose of a foot on the floor, in deg.
    float femurRaise() const { return SPREAD_FEMUR_DEG * (1 - smooth((_seconds - SPREAD_S) / SET_DOWN_S)); }
    // How far the body is below its height in the stand, in mm.
    float below() const { return RESTING_BELOW_MM * (1 - smooth((_seconds - SPREAD_S - SET_DOWN_S) / RISE_S)); }

  private:
    static constexpr float SPREAD_FEMUR_DEG = 6;
    static constexpr float RESTING_BELOW_MM =
        new_legs::RADIUS_MM[3] - new_legs::STANCE[1][2] - new_legs::RESTING_HIP_HEIGHT_MM;

    static float smooth(float share) {
        const float u = std::clamp(share, 0.f, 1.f);
        return u * u * (3 - 2 * u);
    }

    float _seconds = 0;
    std::atomic<bool> _running {false};
};
