#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

// Whether the IMU may be calibrated now. The calibration takes the gyro's reading for zero and the
// accelerometer's for (0, 0, +1 g), so it is only right for a robot that lies still with the chip level:
// calibrating a moving or tilted robot would bake the motion or the tilt into every later reading.
namespace imu_calibration {

enum class Check { OK, MOVING, TILTED };

// Raw counts at the ranges a driver sets.
struct Scale {
    float gyroLsbPerDegS;
    float accelLsbPerG;
};

// The sensor's noise at rest is ~0.05 deg/s RMS; a servo twitch or a hand on the robot is far above
// this. The spread is judged, not the mean: the mean is the very bias being calibrated away.
constexpr float STILL_GYRO_STD_DEG_S = 0.5f;
// cos(25 deg): a robot lying on its belly on a floor is level well within this.
constexpr float LEVEL_MIN_Z_G = 0.906f;

// `gyro` holds `count` raw xyz triples, `accel` one raw xyz triple.
inline Check check(const int16_t (*gyro)[3], size_t count, const int16_t accel[3], const Scale& scale) {
    for (int axis = 0; axis < 3; ++axis) {
        float sum = 0.f, sumSq = 0.f;
        for (size_t i = 0; i < count; ++i) {
            const float v = gyro[i][axis] / scale.gyroLsbPerDegS;
            sum += v;
            sumSq += v * v;
        }
        const float mean = sum / count;
        const float variance = sumSq / count - mean * mean;
        if (variance > STILL_GYRO_STD_DEG_S * STILL_GYRO_STD_DEG_S) return Check::MOVING;
    }
    const float x = accel[0] / scale.accelLsbPerG, y = accel[1] / scale.accelLsbPerG, z = accel[2] / scale.accelLsbPerG;
    const float norm = std::sqrt(x * x + y * y + z * z);
    if (norm < 0.5f || z / norm < LEVEL_MIN_Z_G) return Check::TILTED;
    return Check::OK;
}

// Whether a stored calibration that names `stored` was made on `chip`. The offsets are raw counts, whose meaning is the
// chip's own; a calibration without a name dates from when the MPU6050 was the only one.
inline bool madeOn(const char* stored, const char* chip) { return !strcmp(*stored ? stored : "MPU6050", chip); }

} // namespace imu_calibration
