#pragma once

#include <lidar/ld500.h>
#include <mapping/geometry.h>
#include <mapping/level_frame.h>
#include <mapping/motion_history.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace mapping {

/** Where the lidar sits on the robot and what of its returns to believe. */
struct LidarMount {
    float x = 0, y = 0, z = 0;  // m, the scan plane's centre in the body frame
    uint16_t zeroDeg100 = 9000; // the body angle its own zero points to, as ld500::bodyAngle takes it
    float selfRadius = 0.22f;   // m round the body's middle: returns from within are the robot's own
    float tiltError = 0.026f;   // rad (1.5 deg) that the beam's tilt may be off: the scanner's, the IMU's, the mount's
};

/** A return in the level frame under the body: x right, y forward of the heading, from the body's origin. */
struct ScanPoint {
    Point at;
    float height = 0;   // m above the floor
    float free = 1;     // the share of the beam, from the lidar, that surely ran above the floor
    bool floor = false; // the floor itself, or too low to tell from it
    bool solid = false; // something the robot would hit, and surely not the floor
    Point across;       // a unit vector across the surface it lies on; none where its neighbours show no surface
};

/** The widest gaps in a part of the lidar's view, in Scan::SIGHTS. */
struct Gaps {
    int unseen = 0;     // that returned nothing at all
    int selfFilled = 0; // in which the robot saw itself
};

/** One revolution, seen from where the robot stood at its end. */
struct Scan {
    static constexpr size_t MAX_POINTS = 60 * ld500::POINTS; // 6.9 Hz; a slower revolution loses its last points
    // Fewer returns from beyond the robot, of some 500 at 10 Hz, and something covers the lidar. The simulated rooms
    // gave 339 and more, a hall of 40 x 40 m with one wall near 217 (simulation/room_run.py).
    static constexpr size_t LEAST_SEEN = 125;

    /** What a direction from the lidar showed; the robot itself only where nothing else did. */
    enum class Sight : uint8_t { NOTHING, ITSELF, ROOM };
    static constexpr int SIGHTS = 180; // clockwise from the body's front
    static constexpr int SIGHT_DEG = 360 / SIGHTS;
    // A wider gap without returns where the robot walks, and something may cover the lidar: 32 deg, or 12 deg where it
    // sees itself instead. On straight walks in the simulated rooms the gaps stayed under 10 deg, as with a packet
    // lost. A black cupboard 2 m wide across the way leaves some 30 deg, by which 2 of 45 goals round it ended; and
    // only the robot in use, pressed against a pane of glass, saw itself ahead, in up to 10 deg.
    static constexpr int MOST_UNSEEN = 15, MOST_SELF_SEEN = 5;

    int64_t timeUs = 0;
    Pose odometry; // the robot at timeUs, in the odometry's frame
    Point lidar;   // the lidar at timeUs, in the points' frame
    size_t count = 0;
    std::array<ScanPoint, MAX_POINTS> points {};
    std::array<Sight, SIGHTS> sights {};

    bool covered() const { return count < LEAST_SEEN; }

    /** Where it does not show the room round `bearing`, clockwise from the front, to `half` on either side, in rad. */
    Gaps gaps(float bearing, float half) const {
        constexpr float PER_RAD = SIGHTS / (2 * PI);
        const int from = static_cast<int>(std::floor((bearing - half) * PER_RAD));
        const int to = static_cast<int>(std::ceil((bearing + half) * PER_RAD));
        Gaps widest;
        int gap = 0;
        bool itself = false;
        for (int i = from; i < to; i++) {
            const Sight sight = sights[(i + SIGHTS) % SIGHTS];
            gap = sight == Sight::ROOM ? 0 : gap + 1;
            itself = gap > 0 && (itself || sight == Sight::ITSELF);
            int& most = itself ? widest.selfFilled : widest.unseen;
            most = std::max(most, gap);
        }
        return widest;
    }

    static bool shows(const Gaps& gaps) { return gaps.unseen <= MOST_UNSEEN && gaps.selfFilled <= MOST_SELF_SEEN; }
};

/**
 * Gathers the lidar's packets into revolutions and places every return by the body's pose and tilt at the moment it was
 * measured. Returns from the floor and from the robot itself are left out, and so is what gave no return: a black or
 * slanting glass surface says nothing, least of all that the way is free.
 */
class ScanBuilder {
  public:
    static constexpr int64_t POINT_INTERVAL_US = 200;  // 5000 points a second, whatever the speed (STL-19P datasheet)
    static constexpr int64_t PACKET_ON_WIRE_US = 2040; // 47 bytes at 230400 baud
    static constexpr int64_t MAX_GAP_US = 50000;       // half a revolution
    // Missing motion at a revolution's ends that is bridged with the nearest sample.
    static constexpr int64_t MOTION_SLACK_US = 20000;
    static constexpr float FLOOR_MARGIN_M = 0.04f; // lower than this a return may be the floor
    static constexpr float HEAD_ROOM_M = 0.50f;    // higher than this the robot walks under it
    static constexpr float MAX_RANGE_M = 12.0f;
    // A surface is a line through a return and the first ones this far from it on either side, which may lie this far
    // off that line and, on a wall seen at a slant, so far apart.
    static constexpr float SURFACE_ARM_M = 0.25f, SURFACE_OFF_M = 0.04f, SURFACE_GAP_M = 1.0f;
    static constexpr int SURFACE_NEIGHBOURS = 50;

    explicit ScanBuilder(const LidarMount& mount) : _mount(mount) {}

    /**
     * Takes a packet read at `arrivalUs` by the clock of the motion samples. True when it began a new revolution and
     * `scan` now holds the one before.
     */
    bool add(const ld500::Packet& packet, int64_t arrivalUs, const MotionHistory& motion, Scan& scan) {
        if (_started && arrivalUs - _lastArrivalUs > MAX_GAP_US) reset();
        const bool newRevolution = _started && packet.endAngle < _lastEnd;
        const bool complete = newRevolution && _whole && project(motion, scan);
        if (newRevolution) {
            _whole = true;
            _count = 0;
        }
        _started = true;
        _lastEnd = packet.endAngle;
        _lastArrivalUs = arrivalUs;
        append(packet, arrivalUs);
        return complete;
    }

    void reset() {
        _started = _whole = false;
        _count = 0;
    }

  private:
    struct Return {
        int64_t timeUs;
        float angle; // rad, in the body frame
        float range; // m
    };

    void append(const ld500::Packet& packet, int64_t arrivalUs) {
        constexpr float RAD = PI / 18000;
        const float span = static_cast<float>((packet.endAngle + 36000u - packet.startAngle) % 36000u) * RAD;
        const float first = static_cast<float>(ld500::bodyAngle(packet.startAngle, _mount.zeroDeg100)) * RAD;
        const int64_t lastPointUs = arrivalUs - PACKET_ON_WIRE_US;
        for (size_t i = 0; i < ld500::POINTS; i++) {
            const float range = packet.distanceMm[i] / 1000.0f;
            if (range <= 0 || range > MAX_RANGE_M || _count == _returns.size()) continue;
            // The lidar turns clockwise, so the body angle falls.
            _returns[_count++] = {lastPointUs - static_cast<int64_t>(ld500::POINTS - 1 - i) * POINT_INTERVAL_US,
                                  first - span * i / (ld500::POINTS - 1), range};
        }
    }

    bool project(const MotionHistory& motion, Scan& scan) const {
        const int64_t endUs = _lastArrivalUs - PACKET_ON_WIRE_US;
        if (_count == 0 || !motion.covers(_returns[0].timeUs, MOTION_SLACK_US) ||
            !motion.covers(endUs, MOTION_SLACK_US))
            return false;
        const MotionSample end = motion.interpolate(endUs);
        scan.timeUs = endUs;
        scan.odometry = end.odometry;
        scan.lidar = LevelFrame(end).horizontal(_mount.x, _mount.y, _mount.z);
        scan.count = 0;
        scan.sights.fill(Scan::Sight::NOTHING);
        const Pose toEnd = inverse(end.odometry);
        for (size_t i = 0; i < _count; i++) {
            const Return& r = _returns[i];
            const float dx = std::cos(r.angle), dy = std::sin(r.angle);
            const float x = _mount.x + r.range * dx, y = _mount.y + r.range * dy;
            const bool itself = x * x + y * y < _mount.selfRadius * _mount.selfRadius;
            Scan::Sight& sight = scan.sights[sightAt(r.angle)];
            sight = std::max(sight, itself ? Scan::Sight::ITSELF : Scan::Sight::ROOM);
            if (itself) continue;
            const MotionSample then = motion.interpolate(r.timeUs);
            const LevelFrame level(then);
            const float slope = level.rise(dx, dy, 0);
            const float lidarHeight = then.height + level.rise(_mount.x, _mount.y, _mount.z);
            ScanPoint point;
            point.height = lidarHeight + r.range * slope;
            const float worst = slope - _mount.tiltError;
            const float trusted = worst >= 0 ? r.range : (lidarHeight - FLOOR_MARGIN_M) / -worst;
            point.free = std::clamp(trusted / r.range, 0.0f, 1.0f);
            point.floor = point.height < FLOOR_MARGIN_M;
            point.solid = !point.floor && point.free == 1 && point.height <= HEAD_ROOM_M;
            point.at = toEnd * (then.odometry * level.horizontal(x, y, _mount.z));
            scan.points[scan.count++] = point;
        }
        findSurfaces(scan);
        return true;
    }

    // Of an angle in the body frame, which counts counter-clockwise from the right and may lie a turn or two off.
    static int sightAt(float angle) {
        const int i = static_cast<int>(std::floor((PI / 2 - angle) * Scan::SIGHTS / (2 * PI))) % Scan::SIGHTS;
        return i < 0 ? i + Scan::SIGHTS : i;
    }

    static void findSurfaces(Scan& scan) {
        // How many returns on the neighbour on either side is; it changes little from one return to the next.
        int before = 1, after = 1;
        for (size_t i = 0; i < scan.count; i++) {
            const Point a = neighbour(scan, i, -1, before), b = neighbour(scan, i, 1, after);
            scan.points[i].across = across(a, scan.points[i].at, b);
        }
    }

    // The first return at least SURFACE_ARM_M from the one at `i`, to the side `side`, or none within reach: itself.
    static Point neighbour(const Scan& scan, size_t i, int side, int& steps) {
        const Point& from = scan.points[i].at;
        const auto at = [&](int n) { return scan.points[(i + scan.count + side * n) % scan.count].at; };
        const int most = std::min<int>(SURFACE_NEIGHBOURS, scan.count);
        steps = std::min(steps, most);
        while (steps > 1 && distance(at(steps - 1), from) >= SURFACE_ARM_M) steps--;
        while (steps < most && distance(at(steps), from) < SURFACE_ARM_M) steps++;
        const Point p = at(steps);
        return distance(p, from) >= SURFACE_ARM_M ? p : from;
    }

    // A unit vector across the line from `a` to `b`, if `at` lies on it between them.
    static Point across(const Point& a, const Point& at, const Point& b) {
        const float length = distance(a, b), before = distance(a, at), after = distance(b, at);
        if (before == 0 || after == 0 || before > SURFACE_GAP_M || after > SURFACE_GAP_M || length < before) return {};
        const Point normal {-(b.y - a.y) / length, (b.x - a.x) / length};
        const float off = normal.x * (at.x - a.x) + normal.y * (at.y - a.y);
        return std::fabs(off) <= SURFACE_OFF_M ? normal : Point {};
    }

    const LidarMount _mount;
    std::array<Return, Scan::MAX_POINTS> _returns {};
    size_t _count = 0;
    bool _started = false;
    bool _whole = false; // the revolution being gathered began at the lidar's zero
    uint16_t _lastEnd = 0;
    int64_t _lastArrivalUs = 0;
};

} // namespace mapping
