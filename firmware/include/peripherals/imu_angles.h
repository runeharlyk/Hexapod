#pragma once

#include <cmath>

// What the IMU drivers report of an attitude, from the unit quaternion (w, x, y, z) that turns the body frame into the
// world's. The angles keep the signs of the MPU6050's DMP, which imu_frame.h turns into the body frame's.
namespace imu_angles {

// The world's up in the body frame.
inline void gravity(float g[3], const float q[4]) {
    g[0] = 2.0f * (q[1] * q[3] - q[0] * q[2]);
    g[1] = 2.0f * (q[0] * q[1] + q[2] * q[3]);
    g[2] = q[0] * q[0] - q[1] * q[1] - q[2] * q[2] + q[3] * q[3];
}

inline void rollPitchYaw(float rpy[3], const float q[4], const float g[3]) {
    rpy[0] = atan2f(g[1], g[2]);
    rpy[1] = atan2f(g[0], sqrtf(g[1] * g[1] + g[2] * g[2]));
    rpy[2] = atan2f(2.0f * q[1] * q[2] - 2.0f * q[0] * q[3], 2.0f * q[0] * q[0] + 2.0f * q[1] * q[1] - 1.0f);
    if (g[2] < 0) rpy[1] = (rpy[1] > 0 ? (float)M_PI : -(float)M_PI) - rpy[1];
}

} // namespace imu_angles
