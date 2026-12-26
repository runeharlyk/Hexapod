// What the ground sensor's looks say (mapping/ground_look.h), and where a walk stops for it: a robot that sways with
// its steps walks at a made-up floor, seen by a VL53L5CX with the datasheet's errors (fakes/ground_scene.h).

#include <unity.h>
#include <cmath>
#include <cstdio>
#include <memory>
#include <optional>
#include <ground_scene.h>
#include <mapping/ground_watch.h>

using namespace mapping;
using ground_scene::Ground;
using ground_scene::Sensor;
using lidar_room::Body;

namespace {

constexpr float DEG = PI / 180;
constexpr float SPEED = 0.22f; // m/s, RoomWalk::WATCHING_SPEED in MuJoCo
constexpr int64_t LOOK_US = 66667;
constexpr Footprint FEET;

struct Sway {
    float pitch = 0, roll = 0; // rad either way
    float imuPitch = 0;        // rad that the IMU is off, for good
    float lag = 0;             // s that the tilt used is older than the look
};

constexpr Sway STILL {};
constexpr Sway STEPPING {.pitch = 1 * DEG, .roll = 0.5f * DEG, .imuPitch = 0, .lag = 0.02f}; // as in MuJoCo
constexpr Sway ROCKING {.pitch = 3 * DEG, .roll = 2 * DEG, .imuPitch = 0, .lag = 0.02f};

/** Walks up the y axis on a floor and takes a look every 67 ms and stops when GroundWatch says so. */
struct Walk {
    Ground ground;
    Sensor sensor;
    Sway sway;
    GroundWatch watch {sensor.mount, FEET};
    std::unique_ptr<ObstacleLayer> layer = std::make_unique<ObstacleLayer>();
    Navigator navigator {FEET, 1.0f};
    float time = 0, y = 0, phase = 0;
    float height = 0.07f; // m, of the body: the present gait's; the new legs' tuned walk is at 0.087

    Walk(Ground on, Sensor with, Sway swaying, float from = 0)
        : ground(std::move(on)), sensor(with), sway(swaying), y(from) {
        navigator.goTo({0, 50}, 0);
        navigator.update(
            0, {0, y, 0}, true, GoalState::IDLE,
            [this](const Point& goal, Path& path) {
                path.corners[0] = {0, y};
                path.corners[1] = goal;
                path.count = 2;
                return PlanResult::FOUND;
            },
            [](float) { return FloorAhead {}; });
    }

    Body body(float at) const {
        const float turned = 2 * PI * 0.9f * at + phase; // a step of the tripod gait
        return {.x = 0,
                .y = y,
                .yaw = 0,
                .roll = sway.pitch * std::sin(turned),
                .pitch = sway.roll * std::cos(turned),
                .height = height + ground(0, y)};
    }

    /** One look; true when it stops the walk. */
    bool look(float speed = SPEED) {
        time += LOOK_US * 1e-6f;
        y += speed * LOOK_US * 1e-6f;
        Body thought = body(time - sway.lag);
        thought.roll += sway.imuPitch;
        thought.height = height; // the firmware knows it above its feet
        const auto nowUs = static_cast<int64_t>(time * 1e6f);
        return watch.take(sensor.look(ground, body(time), nowUs), lidar_room::motionOf(thought, nowUs), Pose {0, y, 0},
                          navigator, *layer);
    }

    bool seeing() const { return watch.seenUs() == static_cast<int64_t>(time * 1e6f); }

    /** Where the body's middle is when the walk is stopped for something, or nothing within `metres`. */
    std::optional<float> stopsAt(float metres) {
        for (int i = 0; i < 30; i++)
            if (look(0)) return y;
        const float end = y + metres;
        while (y < end)
            if (look()) return y;
        return std::nullopt;
    }
};

/** Over 5 ways the sway can meet the thing, and noise: where the walk stops, the nearest to it. */
float latestStop(const Ground& ground, Sensor sensor, const Sway& sway, float metres = 3) {
    float latest = -1;
    for (int i = 0; i < 5; i++) {
        sensor.random.seed(i);
        Walk walk(ground, sensor, sway);
        walk.phase = i * 2 * PI / 5;
        walk.y = -0.005f * i;
        const std::optional<float> at = walk.stopsAt(metres);
        TEST_ASSERT_TRUE_MESSAGE(at.has_value(), "it walked on");
        latest = std::max(latest, *at);
    }
    return latest;
}

void assertWalksOn(const Ground& ground, Sensor sensor, const Sway& sway, float metres, const char* what) {
    for (int i = 0; i < 5; i++) {
        sensor.random.seed(i);
        Walk walk(ground, sensor, sway);
        walk.phase = i * 2 * PI / 5;
        walk.y = -0.005f * i;
        if (const std::optional<float> at = walk.stopsAt(metres)) {
            char text[120];
            snprintf(text, sizeof(text), "%s: stopped at %.2f m, run %d", what, *at, i);
            TEST_FAIL_MESSAGE(text);
        }
    }
}

// From the look that ends the walk: 0.1 s until the motion hears of it, and the farthest a foot then came to stand
// ahead of where the body's middle was, in MuJoCo: straight ahead, and towards an edge at 45 deg, in y.
constexpr float HEARD_M = 0.1f * SPEED;
constexpr float REACH = HEARD_M + 0.205f, REACH_ASKEW = HEARD_M + 0.327f;

constexpr float EDGE = 1.5f;
float boxOf8cm(float x, float y) { return std::fabs(x) < 0.6f && y > EDGE && y < EDGE + 0.3f ? 0.08f : 0; }
float stairDown(float, float y) { return y > EDGE ? -0.18f : 0; }
float askewStair(float x, float y) { return y > EDGE + x ? -0.18f : 0; }
float rug(float, float y) { return y > EDGE && y < EDGE + 1 ? 0.012f : 0; }

} // namespace

void setUp() {}
void tearDown() {}

void test_a_flat_floor_is_no_hazard_however_the_body_sways() {
    for (const float grey : {0.88f, 0.5f, 0.3f})
        for (const float card : {0.4f, 0.6f, 0.9f}) {
            Sensor sensor;
            sensor.grey = grey;
            sensor.cardRange = card;
            if (0.17f / (card * card) > 1.7f * grey) continue; // too dark for that light, see below
            char what[80];
            snprintf(what, sizeof(what), "floor of %.2f, card seen at %.1f m", grey, card);
            assertWalksOn(ground_scene::flat, sensor, ROCKING, 6, what);
        }
}

void test_a_flat_floor_stays_one_with_the_sensor_and_the_imu_a_degree_off() {
    for (const float off : {-1.0f, 1.0f})
        for (const float longer : {-0.05f, 0.05f}) {
            Sensor sensor;
            sensor.downError = off * DEG;
            sensor.longer = longer;
            char what[80];
            snprintf(what, sizeof(what), "%.0f deg, %.2f too long", off, longer);
            assertWalksOn(ground_scene::flat, sensor, ROCKING, 6, what);
        }
}

// The safe side of a sensor that cannot tell black from nothing.
void test_a_black_floor_passes_for_a_drop() {
    Sensor sensor;
    sensor.grey = 0.08f;
    TEST_ASSERT_LESS_THAN_FLOAT(0.1f, latestStop(ground_scene::flat, sensor, STEPPING));
}

void test_the_edge_of_a_rug_does_not_stop_the_walk() { assertWalksOn(rug, Sensor {}, STEPPING, 4, "rug of 12 mm"); }

void test_a_low_box_stops_the_walk_before_the_feet_reach_it() {
    const float stop = latestStop(boxOf8cm, Sensor {}, STEPPING);
    printf("box: %.2f m before it\n", EDGE - stop);
    TEST_ASSERT_GREATER_THAN_FLOAT(REACH, EDGE - stop);
}

void test_a_stair_down_stops_the_walk_before_the_feet_reach_it() {
    for (const float grey : {0.88f, 0.5f, 0.22f}) {
        Sensor sensor;
        sensor.grey = grey;
        const float stop = latestStop(stairDown, sensor, STEPPING);
        printf("stair, floor of %.2f: %.2f m before it\n", grey, EDGE - stop);
        TEST_ASSERT_GREATER_THAN_FLOAT(REACH, EDGE - stop);
    }
}

// Near the feet the sensor looks at a strip half as wide as the robot.
void test_a_stair_met_askew_stops_the_walk_before_the_nearer_foot_reaches_it() {
    const float stop = latestStop(askewStair, Sensor {}, STEPPING);
    printf("stair at 45 deg: %.2f m before it, the foot needs %.2f\n", EDGE - stop, REACH_ASKEW);
    TEST_ASSERT_GREATER_THAN_FLOAT(REACH_ASKEW, EDGE - stop);
}

void test_a_robot_set_down_before_a_stair_does_not_start() {
    Walk walk(stairDown, Sensor {}, STILL, EDGE - 0.32f);
    for (int i = 0; i < 5; i++) walk.look(0);
    TEST_ASSERT_TRUE(walk.look(0));
}

// So near, a cell holds the box's face and the floor before it, and the look has more zones on that floor. Forgotten,
// the box would stop each new start along the same way.
void test_a_box_right_before_the_feet_is_remembered() {
    for (float away = 0.24f; away < 0.45f; away += 0.03f) {
        Walk walk(boxOf8cm, Sensor {}, STILL, EDGE - away);
        for (int i = 0; i < 15; i++) walk.look(0); // REST_US
        for (const float x : {-0.02f, 0.02f}) {
            const bool known =
                walk.layer->seen(Grid::cellAt({x, EDGE - 0.02f})) || walk.layer->seen(Grid::cellAt({x, EDGE + 0.02f}));
            char text[80];
            snprintf(text, sizeof(text), "%.2f m before it, %.2f m across", away, x);
            TEST_ASSERT_TRUE_MESSAGE(known, text);
        }
    }
}

void test_a_sensor_that_sees_nothing_is_blind_and_makes_no_hazard() {
    Walk walk(ground_scene::flat, Sensor {}, STILL);
    for (int i = 0; i < 30; i++) walk.look();
    TEST_ASSERT_TRUE(walk.seeing());
    walk.sensor.blind = true;
    for (int i = 0; i < 30; i++) TEST_ASSERT_FALSE(walk.look());
    TEST_ASSERT_FALSE(walk.seeing());
}

// The same scene through a sensor mounted each way round: something on the robot's left, and nothing elsewhere.
void test_the_mounts_quarter_turns_put_things_where_they_are() {
    const Ground left = [](float x, float y) { return x < -0.05f && y > 0.4f ? 0.2f : 0; };
    for (int turns = 0; turns < 4; turns++) {
        Sensor sensor;
        sensor.mount.quarterTurns = turns;
        GroundView view(sensor.mount);
        int raised = 0;
        view.sights(sensor.look(left, Body {}, 0), LevelFrame(MotionSample {}), 0.07f, [&](const GroundSight& s) {
            if (s.kind != GroundSight::Kind::RAISED) return;
            raised++;
            TEST_ASSERT_LESS_THAN_FLOAT(0.0f, s.at.x);
            TEST_ASSERT_FLOAT_WITHIN(0.1f, 0.45f, s.at.y);
        });
        TEST_ASSERT_GREATER_THAN(2, raised);
    }
}

// Behind a pane the sensor sees the floor beyond it, which must not take away what the robot walked into.
void test_a_bump_stays_though_the_sensor_sees_floor_there() {
    auto layer = std::make_unique<ObstacleLayer>();
    const Point at {0.3f, 0.4f};
    layer->bump(at);
    for (int i = 0; i < 20; i++) layer->observe(Grid::cellAt(at), ObstacleLayer::FLOOR);
    TEST_ASSERT_TRUE(layer->closed(Grid::cellAt(at)));
    TEST_ASSERT_FALSE(layer->seen(Grid::cellAt(at)));
    const Point other {0.6f, 0.4f};
    for (int i = 0; i < 3; i++) layer->observe(Grid::cellAt(other), ObstacleLayer::HAZARD);
    TEST_ASSERT_TRUE(layer->seen(Grid::cellAt(other)));
    for (int i = 0; i < 3; i++) layer->observe(Grid::cellAt(other), ObstacleLayer::FLOOR);
    TEST_ASSERT_FALSE(layer->closed(Grid::cellAt(other)));
}

void test_the_floor_is_seen_where_the_sensor_looks_and_nowhere_else() {
    Walk walk(ground_scene::flat, Sensor {}, STILL);
    for (int i = 0; i < 15; i++) walk.look(0);
    const auto seen = [&](float x, float y) { return walk.layer->floorSeen(Grid::cellAt({x, y})); };
    for (float y = 0.27f; y < 0.45f; y += Grid::CELL_M / 2) TEST_ASSERT_TRUE(seen(0, y)); // between the rows as well
    for (const float side : {-1.0f, 1.0f}) {
        TEST_ASSERT_TRUE(seen(side * 0.10f, 0.42f));
        TEST_ASSERT_FALSE(seen(side * 0.25f, 0.42f)); // where the outer feet go
    }
    TEST_ASSERT_FALSE(seen(0, 0));
    walk.layer->observe(Grid::cellAt({0, 0.4f}), ObstacleLayer::HAZARD);
    TEST_ASSERT_FALSE(seen(0, 0.4f));
    walk.layer->forgetFloor();
    TEST_ASSERT_FALSE(seen(0, 0.35f));
}

// Whatever the angle the edge runs at, and however the body sways: a cell's width past it is no floor.
void test_no_floor_is_seen_past_an_edge() {
    for (const float slope : {0.0f, 0.36f, 1.0f, 5.7f}) {
        const float length = std::hypot(1.0f, slope);
        const auto past = [=](float x, float y) { return (y - 0.8f - slope * x) / length; };
        for (int i = 0; i < 5; i++) {
            Sensor sensor;
            sensor.random.seed(i);
            Walk walk([=](float x, float y) { return past(x, y) > 0 ? -0.18f : 0; }, sensor, STEPPING);
            walk.phase = i * 2 * PI / 5;
            while (walk.y < 0.55f) walk.look(); // until the feet stand at it
            int floor = 0;
            for (float x = -1; x < 1; x += Grid::CELL_M)
                for (float y = 0; y < 2; y += Grid::CELL_M) {
                    const Point at = Grid::centre(Grid::cellAt({x, y}));
                    if (!walk.layer->floorSeen(Grid::cellAt(at))) continue;
                    floor++;
                    char text[80];
                    snprintf(text, sizeof(text), "slope %.2f, run %d: %.2f, %.2f", slope, i, at.x, at.y);
                    TEST_ASSERT_LESS_THAN_FLOAT_MESSAGE(Grid::CELL_M, past(at.x, at.y), text);
                }
            TEST_ASSERT_GREATER_THAN(20, floor);
        }
    }
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_a_flat_floor_is_no_hazard_however_the_body_sways);
    RUN_TEST(test_a_flat_floor_stays_one_with_the_sensor_and_the_imu_a_degree_off);
    RUN_TEST(test_a_black_floor_passes_for_a_drop);
    RUN_TEST(test_the_edge_of_a_rug_does_not_stop_the_walk);
    RUN_TEST(test_a_low_box_stops_the_walk_before_the_feet_reach_it);
    RUN_TEST(test_a_stair_down_stops_the_walk_before_the_feet_reach_it);
    RUN_TEST(test_a_stair_met_askew_stops_the_walk_before_the_nearer_foot_reaches_it);
    RUN_TEST(test_a_robot_set_down_before_a_stair_does_not_start);
    RUN_TEST(test_a_box_right_before_the_feet_is_remembered);
    RUN_TEST(test_a_sensor_that_sees_nothing_is_blind_and_makes_no_hazard);
    RUN_TEST(test_the_mounts_quarter_turns_put_things_where_they_are);
    RUN_TEST(test_a_bump_stays_though_the_sensor_sees_floor_there);
    RUN_TEST(test_the_floor_is_seen_where_the_sensor_looks_and_nowhere_else);
    RUN_TEST(test_no_floor_is_seen_past_an_edge);
    return UNITY_END();
}
