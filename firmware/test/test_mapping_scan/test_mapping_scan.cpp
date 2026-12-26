// Host tests of the scan's making: where a return lands for a robot that moves, turns and tilts.

#include <unity.h>
#include <cmath>
#include <lidar_room.h>
#include <mapping/scan.h>

using namespace mapping;
using lidar_room::Body;
using lidar_room::Box;
using lidar_room::Rig;

namespace {

constexpr float DEG = PI / 180;
// As the new robot's: behind the middle, some 15 cm above the floor.
constexpr LidarMount MOUNT {.y = -0.05f, .z = 0.08f};

/** How far the farthest of the solid returns lies from the nearest side of any box, in the room's frame. */
float worstMiss(const Scan& scan, const lidar_room::Room& room) {
    float worst = 0;
    for (size_t i = 0; i < scan.count; i++) {
        if (!scan.points[i].solid) continue;
        const Point p = scan.odometry * scan.points[i].at;
        float nearest = INFINITY;
        for (const Box& b : room) {
            const float dx = std::max({b.x0 - p.x, 0.0f, p.x - b.x1}), dy = std::max({b.y0 - p.y, 0.0f, p.y - b.y1});
            const float in = std::min({p.x - b.x0, b.x1 - p.x, p.y - b.y0, b.y1 - p.y});
            nearest = std::min(nearest, in > 0 ? in : std::hypot(dx, dy));
        }
        worst = std::max(worst, nearest);
    }
    return worst;
}

int count(const Scan& scan, bool ScanPoint::*what) {
    int n = 0;
    for (size_t i = 0; i < scan.count; i++) n += scan.points[i].*what;
    return n;
}

} // namespace

void setUp() {}
void tearDown() {}

void test_a_box_ahead_and_one_at_the_right_land_there() {
    Rig rig({{-0.2f, 2.0f, 0.2f, 2.2f}, {1.0f, -0.1f, 1.2f, 0.1f}}, MOUNT, 0);
    const Scan& scan = rig.nextScan();
    int ahead = 0, right = 0;
    for (size_t i = 0; i < scan.count; i++) {
        const Point p = scan.points[i].at;
        if (!scan.points[i].solid) continue;
        const bool isAhead = std::fabs(p.y - 2.0f) < 0.01f && std::fabs(p.x) < 0.21f;
        const bool isRight = std::fabs(p.x - 1.0f) < 0.01f && std::fabs(p.y) < 0.11f;
        TEST_ASSERT_TRUE_MESSAGE(isAhead || isRight, "a return where nothing stands");
        ahead += isAhead, right += isRight;
    }
    TEST_ASSERT_GREATER_THAN(10, ahead);
    TEST_ASSERT_GREATER_THAN(10, right);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -0.05f, scan.lidar.y);
}

void test_a_turning_robots_walls_stay_straight() {
    const lidar_room::Room room = lidar_room::furnished();
    Rig rig(room, MOUNT, 0);
    rig.truth = [](int64_t t) { return Body {.yaw = 1.5f * t / 1e6f}; };
    for (int i = 0; i < 20; i++) {
        const Scan& scan = rig.nextScan();
        TEST_ASSERT_GREATER_THAN(300, count(scan, &ScanPoint::solid));
        TEST_ASSERT_LESS_THAN_FLOAT(0.015f, worstMiss(scan, room));
    }
}

void test_a_walking_rocking_robots_walls_stay_in_place() {
    const lidar_room::Room room = lidar_room::furnished();
    Rig rig(room, MOUNT, 0);
    rig.truth = [](int64_t t) {
        const float s = t / 1e6f;
        return Body {.x = -1.5f + 0.2f * s,
                     .y = 0.1f * s,
                     .yaw = 0.3f,
                     .roll = 2 * DEG * std::sin(8 * s),
                     .pitch = 2 * DEG * std::cos(5 * s)};
    };
    for (int i = 0; i < 40; i++) TEST_ASSERT_LESS_THAN_FLOAT(0.015f, worstMiss(rig.nextScan(), room));
}

// 5 deg down puts the beam on the floor 1.7 m ahead (design.md, section 6).
void test_the_floor_before_a_tilted_robot_is_no_obstacle() {
    Rig rig({}, MOUNT);
    rig.truth = [](int64_t) { return Body {.roll = -5 * DEG}; };
    const Scan& scan = rig.nextScan();
    TEST_ASSERT_GREATER_THAN(100, count(scan, &ScanPoint::floor));
    TEST_ASSERT_EQUAL(0, count(scan, &ScanPoint::solid));
    float nearest = INFINITY;
    for (size_t i = 0; i < scan.count; i++) {
        if (scan.points[i].at.y > 0) nearest = std::min(nearest, scan.points[i].at.y);
        TEST_ASSERT_LESS_THAN_FLOAT(1, scan.points[i].free);
    }
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 1.63f, nearest);
}

// The scanner's own 2 deg (datasheet) is in no attitude the robot knows: such a floor hit must not pass for a wall.
void test_the_floor_under_an_unknown_tilt_is_never_solid() {
    Rig rig({}, MOUNT);
    rig.truth = [](int64_t) { return Body {.pitch = 2 * DEG}; };
    rig.told = [](int64_t t) { return motionOf(Body {}, t); };
    const Scan& scan = rig.nextScan();
    TEST_ASSERT_GREATER_THAN(100, scan.count);
    TEST_ASSERT_EQUAL(0, count(scan, &ScanPoint::solid));
}

void test_the_robots_own_legs_and_surfaces_without_return_are_left_out() {
    Rig rig({{0.12f, 0.1f, 0.15f, 0.13f}, {-1, 1, 1, 1.2f, 2.5f, false}}, MOUNT);
    TEST_ASSERT_EQUAL(0, rig.nextScan().count);
}

void test_a_revolution_without_its_motion_gives_no_scan() {
    lidar_room::Lidar lidar(lidar_room::furnished(), MOUNT);
    static ScanBuilder builder(MOUNT);
    static MotionHistory motion;
    static Scan scan;
    for (int64_t t = 0; t <= 250000; t += 10000) motion.add(motionOf(Body {}, t));
    int scans = 0;
    while (lidar.timeUs() < 900000) {
        const auto [packet, arrival] = lidar.next([](int64_t) { return Body {}; });
        scans += builder.add(packet, arrival, motion, scan);
    }
    TEST_ASSERT_EQUAL(1, scans);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_a_box_ahead_and_one_at_the_right_land_there);
    RUN_TEST(test_a_turning_robots_walls_stay_straight);
    RUN_TEST(test_a_walking_rocking_robots_walls_stay_in_place);
    RUN_TEST(test_the_floor_before_a_tilted_robot_is_no_obstacle);
    RUN_TEST(test_the_floor_under_an_unknown_tilt_is_never_solid);
    RUN_TEST(test_the_robots_own_legs_and_surfaces_without_return_are_left_out);
    RUN_TEST(test_a_revolution_without_its_motion_gives_no_scan);
    return UNITY_END();
}
