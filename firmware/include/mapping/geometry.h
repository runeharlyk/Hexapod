#pragma once

#include <cmath>
#include <numbers>

// Lengths in m, angles in rad, in the frames of docs/conventions.md: x right, y forward, yaw counter-clockwise.
namespace mapping {

inline constexpr float PI = std::numbers::pi_v<float>;

inline float wrapAngle(float angle) { return std::remainder(angle, 2 * PI); }

struct Point {
    float x = 0, y = 0;
};

/** Where a frame lies in another: a robot's place in the map, or the odometry's frame in it. */
struct Pose {
    float x = 0, y = 0, yaw = 0;
};

/** `p`, given in the frame that `frame` places, in the frame that `frame` is given in. */
inline Point operator*(const Pose& frame, const Point& p) {
    const float c = std::cos(frame.yaw), s = std::sin(frame.yaw);
    return {frame.x + c * p.x - s * p.y, frame.y + s * p.x + c * p.y};
}

inline Pose operator*(const Pose& frame, const Pose& pose) {
    const Point at = frame * Point {pose.x, pose.y};
    return {at.x, at.y, wrapAngle(frame.yaw + pose.yaw)};
}

inline Pose inverse(const Pose& pose) {
    const float c = std::cos(pose.yaw), s = std::sin(pose.yaw);
    return {-(c * pose.x + s * pose.y), s * pose.x - c * pose.y, -pose.yaw};
}

inline float distance(const Point& a, const Point& b) { return std::hypot(a.x - b.x, a.y - b.y); }

} // namespace mapping
