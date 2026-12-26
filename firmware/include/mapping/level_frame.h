#pragma once

#include <mapping/geometry.h>
#include <mapping/motion_history.h>
#include <cmath>

namespace mapping {

/** The level frame under a tilted body: its x is the body's x laid flat, which is the heading the odometry keeps. */
class LevelFrame {
  public:
    explicit LevelFrame(const MotionSample& s) : _up {s.up[0], s.up[1], s.up[2]} {
        const float flat = std::sqrt(1 - _up[0] * _up[0]);
        _x[0] = flat;
        _x[1] = -_up[0] * _up[1] / flat;
        _x[2] = -_up[0] * _up[2] / flat;
        _y[0] = _up[1] * _x[2] - _up[2] * _x[1];
        _y[1] = _up[2] * _x[0] - _up[0] * _x[2];
        _y[2] = _up[0] * _x[1] - _up[1] * _x[0];
    }

    /** A vector of the body frame laid flat, and how far it rises. */
    Point horizontal(float x, float y, float z) const { return {dot(_x, x, y, z), dot(_y, x, y, z)}; }
    float rise(float x, float y, float z) const { return dot(_up, x, y, z); }

  private:
    static float dot(const float axis[3], float x, float y, float z) { return axis[0] * x + axis[1] * y + axis[2] * z; }

    float _x[3], _y[3], _up[3];
};

} // namespace mapping
