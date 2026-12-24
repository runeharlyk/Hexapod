#pragma once

// How long the mapping takes on this chip, in a made-up room. Only the build made for it runs this (platformio.ini).

#include <mapping/room_navigation.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>

namespace mapping::bench {

/** A room of 8 x 6 m with four boxes; the robot walks up its middle at 0.2 m/s and rocks by 1 deg. */
class Walk {
  public:
    Walk() : _room(std::make_unique<RoomNavigation>(RobotShape {.lidar = LIDAR}, 1.0f)) {}

    /** Feeds packets until one completes a scan, and returns the time that one took, which holds its projection. */
    template <typename Clock>
    int64_t nextScan(Clock clockUs) {
        for (;;) {
            ld500::Packet packet {};
            packet.startAngle = angle(_timeUs);
            for (uint16_t& distance : packet.distanceMm) {
                distance = static_cast<uint16_t>(range(_timeUs) * 1000);
                packet.endAngle = angle(_timeUs);
                _timeUs += ScanBuilder::POINT_INTERVAL_US;
            }
            const int64_t arrival = _timeUs - ScanBuilder::POINT_INTERVAL_US + ScanBuilder::PACKET_ON_WIRE_US;
            for (; _toldUs <= arrival; _toldUs += 5000) _room->addMotion(motion(_toldUs));
            const int64_t before = clockUs();
            if (_room->addPacket(packet, arrival)) return clockUs() - before;
        }
    }

    RoomNavigation& room() { return *_room; }
    int64_t nowUs() const { return _timeUs; }

  private:
    static constexpr LidarMount LIDAR {.x = 0, .y = -0.05f, .z = 0.08f};

    static uint16_t angle(int64_t timeUs) { return timeUs / ScanBuilder::POINT_INTERVAL_US * 72 % 36000; }
    static float along(int64_t timeUs) { return std::min(timeUs * 0.2e-6f, 3.0f); }

    static MotionSample motion(int64_t timeUs) {
        const float tilt = PI / 180 * std::sin(timeUs * 12e-6f);
        return {.timeUs = timeUs,
                .odometry = {0, along(timeUs), 0},
                .up = {0, std::sin(tilt), std::cos(tilt)},
                .height = 0.07f};
    }

    // From the lidar to the nearest side of a box, the walls being the inside of one.
    static float range(int64_t timeUs) {
        struct Box {
            float x0, y0, x1, y1;
        };
        static constexpr Box ROOM {-4, -1.5f, 4, 4.5f};
        static constexpr Box THINGS[] {
            {1.5f, 1, 2.7f, 1.8f}, {-2.5f, -1, -1.8f, 0.2f}, {2.9f, 3, 3.5f, 4}, {-3.4f, 2.6f, -2.4f, 3.2f}};
        const float heading = angle(timeUs) * PI / 18000, dx = std::sin(heading), dy = std::cos(heading);
        const float x = LIDAR.x, y = LIDAR.y + along(timeUs);
        const auto crossing = [&](const Box& b, float& enter, float& leave) {
            const float ax = (b.x0 - x) / dx, bx = (b.x1 - x) / dx, ay = (b.y0 - y) / dy, by = (b.y1 - y) / dy;
            enter = std::max(std::min(ax, bx), std::min(ay, by));
            leave = std::min(std::max(ax, bx), std::max(ay, by));
        };
        float enter, nearest;
        crossing(ROOM, enter, nearest);
        for (const Box& b : THINGS) {
            float leave;
            crossing(b, enter, leave);
            if (enter > 0 && enter < leave) nearest = std::min(nearest, enter);
        }
        return nearest;
    }

    std::unique_ptr<RoomNavigation> _room;
    int64_t _timeUs = 0, _toldUs = 0;
};

struct Spread {
    int64_t total = 0, most = 0;
    int count = 0;

    void add(int64_t us) {
        total += us;
        most = std::max(most, us);
        count++;
    }
    int mean() const { return count > 0 ? static_cast<int>(total / count) : 0; }
};

/** Walks for 150 scans, then plans a way across the room and looks for the place anew. `print` takes a printf's. */
template <typename Clock, typename Print>
void run(Clock clockUs, Print print) {
    Walk walk;
    Spread project, map;
    for (int scan = 0; scan < 150; scan++) {
        project.add(walk.nextScan(clockUs));
        const int64_t before = clockUs();
        walk.room().update(walk.nowUs(), GoalState::IDLE);
        map.add(clockUs() - before);
    }
    const Pose& pose = walk.room().localizer().atLastScan().pose;
    print("MAPPING %d scans, tracking %d, at %.2f %.2f m (true 0.00 3.00)", project.count,
          int(walk.room().localizer().tracking() == Tracking::TRACKING), double(pose.x), double(pose.y));
    print("MAPPING placing the returns: mean %d us, most %d us", project.mean(), int(project.most));
    print("MAPPING matching and drawing: mean %d us, most %d us", map.mean(), int(map.most));

    walk.room().goTo({3.3f, 0.0f}, walk.nowUs());
    int64_t planning = 0;
    for (int look = 0; look < 2; look++) { // the first only ends what was under way
        walk.nextScan(clockUs);
        const int64_t before = clockUs();
        walk.room().update(walk.nowUs(), GoalState::IDLE);
        planning = clockUs() - before;
    }
    print("MAPPING a scan with a plan: %d us, %d corners", int(planning), int(walk.room().navigator().path().count));

    auto search = std::make_unique<PlaceSearch>();
    auto field = std::make_unique<DistanceField>();
    Pose found;
    const int64_t before = clockUs();
    const PlaceSearch::Result result = search->find(walk.room().localizer().map(), walk.room().scan(), *field, found);
    print("MAPPING looking for a lost place: %d us, result %d (0 found)", int(clockUs() - before), int(result));
}

} // namespace mapping::bench
