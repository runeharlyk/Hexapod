#pragma once

#include <mapping/geometry.h>
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

namespace mapping {

/** How the body stood at a moment. */
struct MotionSample {
    int64_t timeUs = 0;
    Pose odometry;           // in the odometry's frame
    float up[3] = {0, 0, 1}; // world up in the body frame, a unit vector
    float height = 0;        // m, the body's origin above the floor
};

/** The last moments of the body's motion, to place each of the lidar's returns by the moment it was measured. */
class MotionHistory {
  public:
    // 0.64 s at the 10 ms the control task is to report at: a revolution of the slowest lidar (6 Hz) and as long again.
    static constexpr size_t SIZE = 64;

    /** A sample no newer than the last one is dropped. */
    void add(const MotionSample& sample) {
        if (_count > 0 && sample.timeUs <= at(_count - 1).timeUs) return;
        _samples[(_first + _count) % SIZE] = sample;
        if (_count < SIZE)
            _count++;
        else
            _first = (_first + 1) % SIZE;
    }

    void clear() { _count = 0; }
    bool empty() const { return _count == 0; }
    const MotionSample& newest() const { return at(_count - 1); }
    /** Whether `timeUs` lies no more than `slackUs` outside the history. */
    bool covers(int64_t timeUs, int64_t slackUs) const {
        return !empty() && timeUs >= at(0).timeUs - slackUs && timeUs <= newest().timeUs + slackUs;
    }

    /** Between the two samples around `timeUs`; outside the history the nearest one. Not to be asked while empty. */
    MotionSample interpolate(int64_t timeUs) const {
        size_t low = 0, high = _count - 1;
        if (timeUs <= at(low).timeUs) return at(low);
        if (timeUs >= at(high).timeUs) return at(high);
        while (high - low > 1) {
            const size_t middle = (low + high) / 2;
            (at(middle).timeUs <= timeUs ? low : high) = middle;
        }
        const MotionSample &a = at(low), &b = at(high);
        const float share = static_cast<float>(timeUs - a.timeUs) / static_cast<float>(b.timeUs - a.timeUs);
        const auto blend = [share](float from, float to) { return from + share * (to - from); };
        MotionSample out;
        out.timeUs = timeUs;
        out.odometry = {blend(a.odometry.x, b.odometry.x), blend(a.odometry.y, b.odometry.y),
                        wrapAngle(a.odometry.yaw + share * wrapAngle(b.odometry.yaw - a.odometry.yaw))};
        float length = 0;
        for (int i = 0; i < 3; i++) {
            out.up[i] = blend(a.up[i], b.up[i]);
            length += out.up[i] * out.up[i];
        }
        length = std::sqrt(length);
        for (float& component : out.up) component /= length;
        out.height = blend(a.height, b.height);
        return out;
    }

  private:
    const MotionSample& at(size_t i) const { return _samples[(_first + i) % SIZE]; }

    std::array<MotionSample, SIZE> _samples {};
    size_t _first = 0, _count = 0;
};

} // namespace mapping
