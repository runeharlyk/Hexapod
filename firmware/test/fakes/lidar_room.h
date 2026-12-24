#pragma once

// A made-up room for the mapping tests: boxes and a floor, and an LD500 on a robot that moves through them. It places
// the lidar with a rotation matrix of its own, not with the mapping's geometry, so an error there shows.

#include <lidar/ld500.h>
#include <mapping/motion_history.h>
#include <mapping/scan.h>
#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <random>
#include <vector>

namespace lidar_room {

// The STL-19P's beyond 2 m (datasheet); nearer it is less.
inline constexpr float NOISE_M = 0.015f;

struct Box {
    float x0, y0, x1, y1;
    float height = 2.5f;
    bool givesReturn = true; // a black one stops the beam and returns nothing
};

/** The body as it truly stands: roll about x and pitch about y, the body's own axes, after the yaw. */
struct Body {
    float x = 0, y = 0, yaw = 0, roll = 0, pitch = 0, height = 0.07f;
};

struct Rotation {
    float r[3][3];

    explicit Rotation(const Body& b) {
        const float cz = std::cos(b.yaw), sz = std::sin(b.yaw), cy = std::cos(b.pitch), sy = std::sin(b.pitch),
                    cx = std::cos(b.roll), sx = std::sin(b.roll);
        const float m[3][3] = {{cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx},
                               {sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx},
                               {-sy, cy * sx, cy * cx}};
        std::copy(&m[0][0], &m[0][0] + 9, &r[0][0]);
    }
    float row(int i, float x, float y, float z) const { return r[i][0] * x + r[i][1] * y + r[i][2] * z; }
};

inline mapping::MotionSample motionOf(const Body& b, int64_t timeUs) {
    const Rotation m(b);
    return {
        .timeUs = timeUs, .odometry = {b.x, b.y, b.yaw}, .up = {m.r[2][0], m.r[2][1], m.r[2][2]}, .height = b.height};
}

using Room = std::vector<Box>;

/** 8 x 6 m with furniture that no turn or mirror image maps onto itself. The robot's start lies free. */
inline Room furnished() {
    return {{-4.1f, -3.1f, 4.1f, -3.0f}, {-4.1f, 3.0f, 4.1f, 3.1f},  {-4.1f, -3.0f, -4.0f, 3.0f},
            {4.0f, -3.0f, 4.1f, 3.0f},   {1.5f, 1.0f, 2.7f, 1.8f},   {-2.5f, -2.2f, -1.8f, -1.0f},
            {2.9f, -2.4f, 3.5f, -1.6f},  {-4.0f, 1.6f, -3.4f, 3.0f}, {-0.4f, 2.6f, 0.6f, 3.0f}};
}

/** What a beam from the lidar at `range` 0 meets first, in metres; nothing within 12 m or no return gives none. */
inline std::optional<float> cast(const Room& room, const float from[3], const float along[3]) {
    float nearest = std::numeric_limits<float>::infinity();
    bool returns = true;
    if (along[2] < 0) nearest = -from[2] / along[2];
    for (const Box& box : room) {
        const float low[3] = {box.x0, box.y0, 0}, high[3] = {box.x1, box.y1, box.height};
        float enter = 0, leave = std::numeric_limits<float>::infinity();
        for (int axis = 0; axis < 3; axis++) {
            const float a = (low[axis] - from[axis]) / along[axis], b = (high[axis] - from[axis]) / along[axis];
            enter = std::max(enter, std::min(a, b));
            leave = std::min(leave, std::max(a, b));
        }
        if (enter >= leave || enter <= 0 || enter >= nearest) continue;
        nearest = enter;
        returns = box.givesReturn;
    }
    return returns && nearest <= 12 ? std::optional(nearest) : std::nullopt;
}

/** An LD500 turning at 10 Hz on the body `truth` gives for each moment. */
class Lidar {
  public:
    Lidar(Room room, mapping::LidarMount mount, float noise = NOISE_M, unsigned seed = 1)
        : room(std::move(room)), _mount(mount), _noise(noise), _random(seed) {}

    Room room;

    /** The next packet, and the moment its last byte arrived. */
    std::pair<ld500::Packet, int64_t> next(const std::function<Body(int64_t)>& truth) {
        ld500::Packet packet {};
        packet.startAngle = angleAt(_timeUs);
        for (size_t i = 0; i < ld500::POINTS; i++) {
            const Body body = truth(_timeUs);
            const Rotation m(body);
            // Clockwise from the lidar's zero, which the mounting points forward, +y.
            const float angle = angleAt(_timeUs) * float(M_PI) / 18000;
            const float dx = std::sin(angle), dy = std::cos(angle);
            const float from[3] = {body.x + m.row(0, _mount.x, _mount.y, _mount.z),
                                   body.y + m.row(1, _mount.x, _mount.y, _mount.z),
                                   body.height + m.row(2, _mount.x, _mount.y, _mount.z)};
            const float along[3] = {m.row(0, dx, dy, 0), m.row(1, dx, dy, 0), m.row(2, dx, dy, 0)};
            const std::optional<float> range = cast(room, from, along);
            packet.distanceMm[i] =
                range ? static_cast<uint16_t>(std::max(*range + _noise * _normal(_random), 0.0f) * 1000 + 0.5f) : 0;
            packet.endAngle = angleAt(_timeUs);
            _timeUs += 200;
        }
        packet.timestampMs = _timeUs / 1000 % ld500::TIMESTAMP_PERIOD_MS;
        return {packet, _timeUs - 200 + 2040};
    }

    int64_t timeUs() const { return _timeUs; }

  private:
    // 0.72 deg a point.
    static uint16_t angleAt(int64_t timeUs) { return timeUs / 200 * 72 % 36000; }

    mapping::LidarMount _mount;
    float _noise;
    int64_t _timeUs = 0;
    std::mt19937 _random;
    std::normal_distribution<float> _normal {0, 1};
};

/** A robot that carries the lidar, with its odometry's motion told every 10 ms, and gathers its scans. */
class Rig {
  public:
    Rig(Room room, mapping::LidarMount mount, float noise = NOISE_M, unsigned seed = 1)
        : lidar(std::move(room), mount, noise, seed), _builder(std::make_unique<mapping::ScanBuilder>(mount)) {}

    Lidar lidar;
    std::function<Body(int64_t)> truth = [](int64_t) { return Body {}; };
    /** The motion the robot believes; the truth unless a test says otherwise. */
    std::function<mapping::MotionSample(int64_t)> told = [this](int64_t t) { return motionOf(truth(t), t); };

    const mapping::Scan& nextScan() {
        for (;;) {
            const auto [packet, arrival] = lidar.next(truth);
            for (; _toldUs <= arrival; _toldUs += 10000) _motion->add(told(_toldUs));
            if (_builder->add(packet, arrival, *_motion, *_scan)) return *_scan;
        }
    }

  private:
    // Too large for a test's stack.
    std::unique_ptr<mapping::MotionHistory> _motion = std::make_unique<mapping::MotionHistory>();
    std::unique_ptr<mapping::ScanBuilder> _builder;
    std::unique_ptr<mapping::Scan> _scan = std::make_unique<mapping::Scan>();
    int64_t _toldUs = 0;
};

} // namespace lidar_room
