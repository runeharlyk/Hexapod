// Host tests of the map and the robot's place in it, over made-up rooms and an odometry that errs.

#include <unity.h>
#include <cmath>
#include <cstdio>
#include <memory>
#include <random>
#include <lidar_room.h>
#include <mapping/localizer.h>

using namespace mapping;
using lidar_room::Body;
using lidar_room::Rig;

namespace {

constexpr float DEG = PI / 180;
constexpr LidarMount MOUNT {.y = -0.05f, .z = 0.08f};
constexpr unsigned SEEDS = 6; // one noise may pass by luck
constexpr unsigned CORRIDORS = 20;

/** A robot that walks as the test says, whose odometry takes every step `scale` times as long and turns by `drift`. */
struct Walk {
    Rig rig;
    std::unique_ptr<Localizer> localizer = std::make_unique<Localizer>();
    float scale = 1, drift = 0; // m per m, rad per s
    float speed = 0.2f, turnRate = 0;
    bool held = false; // the feet move and the body does not
    Body body;
    Pose believed;
    int64_t steppedUs = 0;

    explicit Walk(lidar_room::Room room, Pose from = {}, unsigned seed = 1)
        : rig(std::move(room), MOUNT, lidar_room::NOISE_M, seed) {
        body.x = from.x, body.y = from.y, body.yaw = from.yaw;
        localizer->restart();
        rig.truth = [this](int64_t t) {
            step(t);
            return body;
        };
        rig.told = [this](int64_t t) {
            MotionSample s = motionOf(body, t);
            s.odometry = believed;
            return s;
        };
    }

    void step(int64_t t) {
        for (; steppedUs + 1000 <= t; steppedUs += 1000) {
            const float way = speed * 1e-3f, turn = turnRate * 1e-3f;
            const Pose now = Pose {body.x, body.y, body.yaw} * Pose {0, way, turn};
            if (!held) body.x = now.x, body.y = now.y, body.yaw = now.yaw;
            believed = believed * Pose {0, way * scale, turn + drift * 1e-3f};
        }
    }

    const Scan& scan() {
        const Scan& s = rig.nextScan();
        localizer->add(s);
        return s;
    }
    void scans(int n) {
        for (int i = 0; i < n; i++) scan();
    }
    /** Where the robot truly stood at the last scan, in the map's frame, seen from where the map has it. */
    Pose error() const { return inverse(localizer->pose(believed)) * inMap(); }
    Pose inMap() const { return inverse(firstScan) * Pose {body.x, body.y, body.yaw}; }
    void begin() {
        const float to = speed, turn = turnRate;
        speed = turnRate = 0;
        scan();
        firstScan = {body.x, body.y, body.yaw};
        speed = to, turnRate = turn;
    }
    Pose firstScan;
};

int occupiedAround(const Walk& walk, Point room, float radius) {
    const Point p = inverse(walk.firstScan) * room;
    int n = 0;
    for (int row = 0; row < Grid::SIZE; row++)
        for (int column = 0; column < Grid::SIZE; column++)
            n += walk.localizer->map().occupied({column, row}) && distance(Grid::centre({column, row}), p) < radius;
    return n;
}

} // namespace

void setUp() {}
void tearDown() {}

void test_the_map_holds_the_room_where_it_is() {
    Walk walk(lidar_room::furnished(), {-1.0f, 0.5f, 30 * DEG});
    walk.speed = 0;
    walk.begin();
    walk.scans(10);
    TEST_ASSERT_GREATER_THAN(3, occupiedAround(walk, {1.5f, 1.4f}, 0.2f)); // the near side of the table
    TEST_ASSERT_EQUAL(0, occupiedAround(walk, {-1.0f, 0.5f}, 0.8f));
    const auto at = [&](Point p) { return Grid::cellAt(inverse(walk.firstScan) * p); };
    TEST_ASSERT_TRUE(walk.localizer->map().free(at({0.5f, 0.5f})));
    TEST_ASSERT_FALSE(walk.localizer->map().free(at({2.2f, 1.4f}))); // inside the table: never seen
    TEST_ASSERT_FALSE(walk.localizer->map().occupied(at({2.2f, 1.4f})));
}

void test_a_slipping_drifting_walk_keeps_its_place() {
    for (unsigned seed = 1; seed <= SEEDS; seed++) {
        Walk walk(lidar_room::furnished(), {-1.0f, -0.5f, 0}, seed);
        walk.scale = 1.15f, walk.drift = 1 * DEG;
        walk.turnRate = 0.25f;
        walk.begin();
        float worst = 0, worstYaw = 0;
        for (int i = 0; i < 500; i++) { // two circles of 0.8 m
            walk.scan();
            const Pose e = walk.error();
            worst = std::max(worst, std::hypot(e.x, e.y));
            worstYaw = std::max(worstYaw, std::fabs(e.yaw));
        }
        const Pose alone = inverse(walk.believed) * walk.inMap();
        std::printf(
            "walk of 10 m, noise %u: worst %.3f m and %.2f deg off; the odometry alone ends %.3f m and %.1f deg off\n",
            seed, worst, worstYaw / DEG, std::hypot(alone.x, alone.y), std::fabs(alone.yaw) / DEG);
        TEST_ASSERT_GREATER_THAN_FLOAT(0.3f, std::hypot(alone.x, alone.y));
        TEST_ASSERT_LESS_THAN_FLOAT(0.06f, worst);
        TEST_ASSERT_LESS_THAN_FLOAT(1 * DEG, worstYaw);
        TEST_ASSERT_EQUAL(int(Tracking::TRACKING), int(walk.localizer->tracking()));
    }
}

void test_a_fast_turn_keeps_its_heading() {
    Walk walk(lidar_room::furnished(), {-1.0f, 0, 0});
    walk.speed = 0, walk.turnRate = 1.5f, walk.drift = 2 * DEG;
    walk.begin();
    walk.scans(85);
    TEST_ASSERT_LESS_THAN_FLOAT(1.5f * DEG, std::fabs(walk.error().yaw));
    TEST_ASSERT_LESS_THAN_FLOAT(0.05f, std::hypot(walk.error().x, walk.error().y));
}

// Nothing in it shows how far the robot has gone, so the odometry, here 5 % long, must be believed, no more
// and no less, wherever the walls lie on the cells.
void test_a_bare_corridor_is_walked_as_the_odometry_tells() {
    for (unsigned seed = 1; seed <= CORRIDORS; seed++) {
        const float wall = 0.59f + 0.0073f * seed; // on the map's cells in every way
        Walk walk({{-wall - 0.1f, -30, -wall, 30}, {wall, -30, wall + 0.1f, 30}}, {}, seed);
        walk.scale = 1.05f, walk.drift = 0.5f * DEG;
        walk.begin();
        walk.scans(250);
        const Pose e = walk.error();
        const float way = walk.body.y - walk.firstScan.y;
        std::printf("corridor of %.1f m, noise %u: %.3f m off along it, %.3f m across, %.2f deg\n", way, seed, e.y, e.x,
                    e.yaw / DEG);
        TEST_ASSERT_FLOAT_WITHIN(0.02f, -0.05f * way, e.y);
        TEST_ASSERT_FLOAT_WITHIN(Grid::CELL_M, 0, e.x);
        TEST_ASSERT_FLOAT_WITHIN(1 * DEG, 0, e.yaw);
    }
}

void test_the_end_of_a_corridor_corrects_the_way_along_it() {
    Walk walk({{-0.7f, -3, -0.6f, 9}, {0.6f, -3, 0.7f, 9}, {-0.6f, 9, 0.6f, 9.1f}, {-0.6f, -3.1f, 0.6f, -3}});
    walk.scale = 1.05f;
    walk.begin();
    walk.scans(300);
    TEST_ASSERT_FLOAT_WITHIN(0.06f, 0, walk.error().y);
}

void test_a_person_who_leaves_leaves_no_wall() {
    Walk walk(lidar_room::furnished(), {-1.0f, 0, 0});
    walk.speed = 0;
    walk.begin();
    walk.rig.lidar.room.push_back({-1.1f, 1.0f, -0.9f, 1.2f});
    walk.scans(20);
    TEST_ASSERT_GREATER_THAN(1, occupiedAround(walk, {-1.0f, 1.1f}, 0.25f));
    walk.rig.lidar.room.pop_back();
    walk.scans(70);
    TEST_ASSERT_EQUAL(0, occupiedAround(walk, {-1.0f, 1.1f}, 0.25f));
}

void test_a_robot_set_down_elsewhere_is_lost_and_then_found() {
    Walk walk(lidar_room::furnished(), {-1.0f, 0, 0});
    walk.begin();
    walk.scans(60);
    walk.speed = 0;
    walk.body.x = 2.0f, walk.body.y = -1.0f, walk.body.yaw = 140 * DEG;
    walk.scans(3);
    const uint32_t writes = walk.localizer->map().writes();
    walk.scans(10);
    TEST_ASSERT_EQUAL(int(Tracking::LOST), int(walk.localizer->tracking()));
    TEST_ASSERT_EQUAL(writes, walk.localizer->map().writes());

    static DistanceField workspace;
    const Scan& scan = walk.rig.nextScan();
    TEST_ASSERT_EQUAL(int(PlaceSearch::Result::FOUND), int(walk.localizer->findPlace(scan, workspace)));
    TEST_ASSERT_LESS_THAN_FLOAT(0.05f, std::hypot(walk.error().x, walk.error().y));
    TEST_ASSERT_LESS_THAN_FLOAT(1.5f * DEG, std::fabs(walk.error().yaw));
    walk.scans(10);
    TEST_ASSERT_EQUAL(int(Tracking::TRACKING), int(walk.localizer->tracking()));
}

void test_a_place_in_doubt_is_proved_before_the_map_is_drawn_again() {
    Walk walk(lidar_room::furnished(), {-1.0f, 0, 0});
    walk.begin();
    walk.scans(60);
    TEST_ASSERT_TRUE(walk.localizer->sure());
    const uint32_t writes = walk.localizer->map().writes();
    walk.localizer->doubt();
    walk.scans(Localizer::SURE_SCANS - 1);
    TEST_ASSERT_FALSE(walk.localizer->sure());
    TEST_ASSERT_EQUAL(writes, walk.localizer->map().writes());
    walk.scan();
    TEST_ASSERT_TRUE(walk.localizer->sure());
    walk.scans(5);
    TEST_ASSERT_GREATER_THAN(writes, walk.localizer->map().writes());

    // Moved to where the walls still lie much as they did, half of what it sees agrees with the map.
    walk.speed = 0;
    walk.body.x += 1.2f;
    walk.localizer->doubt();
    walk.scans(2 * Localizer::LOST_SCANS);
    TEST_ASSERT_FALSE(walk.localizer->sure() && walk.error().x > 0.1f);
}

void test_a_robot_that_looks_to_and_fro_does_not_make_the_map_creep() {
    constexpr float RATE = 0.4f, ASIDE = 30 * DEG;
    for (unsigned seed = 1; seed <= SEEDS; seed++) {
        Walk walk(lidar_room::furnished(), {-1.0f, -0.5f, 0}, seed);
        walk.speed = 0;
        walk.begin();
        walk.turnRate = RATE;
        float worst = 0;
        for (int i = 0; i < 3000; i++) { // five minutes
            walk.scan();
            if (std::fabs(walk.body.yaw) > ASIDE) walk.turnRate = std::copysign(RATE, -walk.body.yaw);
            worst = std::max(worst, std::hypot(walk.error().x, walk.error().y));
        }
        std::printf("to and fro for 5 min, noise %u: worst %.3f m off\n", seed, worst);
        TEST_ASSERT_LESS_THAN_FLOAT(0.04f, worst);
    }
}

// Not only when all of a scan is drawn: one cell never seen closes a goal.
void test_a_turning_robot_draws_at_once_what_it_sees_for_the_first_time() {
    Walk walk(lidar_room::furnished(), {-1.0f, 0, 0});
    walk.speed = 0;
    const lidar_room::Box screen {0.5f, 0.3f, 0.6f, 1.3f};
    walk.rig.lidar.room.push_back(screen);
    walk.begin();
    const Cell cell = Grid::cellAt(inverse(walk.firstScan) * Point {1.2f, 1.1f});
    const Point table {1.5f, 1.3f};
    TEST_ASSERT_EQUAL(0, walk.localizer->map().value(cell));
    TEST_ASSERT_EQUAL(0, occupiedAround(walk, table, 0.3f));
    walk.rig.lidar.room.pop_back();
    walk.turnRate = 0.4f;
    walk.scans(5);
    TEST_ASSERT_EQUAL(1, walk.localizer->map().writes());
    TEST_ASSERT_TRUE(walk.localizer->map().free(cell));
    TEST_ASSERT_GREATER_THAN(3, occupiedAround(walk, table, 0.3f));
}

// The feet walk on against something that holds the body: at 0.2 m/s the odometry leaves the room in 20 s.
void test_a_robot_held_in_place_does_not_drag_the_map_along() {
    Walk walk(lidar_room::furnished(), {-1.0f, 0, 0});
    walk.begin();
    walk.scans(10);
    walk.held = true;
    walk.scans(200);
    TEST_ASSERT_EQUAL(int(Tracking::TRACKING), int(walk.localizer->tracking()));
    TEST_ASSERT_LESS_THAN_FLOAT(0.05f, std::hypot(walk.error().x, walk.error().y));
}

void test_a_robot_carried_slowly_keeps_its_place_and_its_map() {
    Walk walk(lidar_room::furnished(), {-1.0f, -0.5f, 0});
    walk.speed = 0;
    walk.begin();
    walk.scans(20);
    walk.scale = 0; // the odometry of feet that stand
    walk.speed = 0.25f;
    walk.scans(40);
    walk.speed = 0;
    walk.scans(20);
    TEST_ASSERT_LESS_THAN_FLOAT(0.05f, std::hypot(walk.error().x, walk.error().y));
    TEST_ASSERT_EQUAL(0, occupiedAround(walk, {-1.0f, 0.5f}, 0.8f));
}

// Below Odometry's HAND_TURN_RATE the odometry takes the turn for its gyro's bias, and shows none of it.
// The scans follow it, trailing the more the faster it is, and the map is drawn again as far off.
void test_a_robot_turned_slowly_by_hand_is_followed_by_the_scans() {
    const struct {
        float rate, trails;
    } turns[] = {{0.05f, 2 * DEG}, {0.10f, 3 * DEG}, {0.15f, 6.5f * DEG}};
    for (const auto [rate, trails] : turns) {
        for (unsigned seed = 1; seed <= SEEDS; seed++) {
            Walk walk(lidar_room::furnished(), {-1.0f, -0.5f, 0}, seed);
            walk.speed = 0;
            walk.begin();
            walk.scans(20);
            walk.turnRate = rate, walk.drift = -rate;
            float worst = 0;
            for (int i = 0; i < int(PI / 2 / rate * 10); i++) {
                walk.scan();
                worst = std::max(worst, std::fabs(walk.error().yaw));
            }
            walk.turnRate = walk.drift = 0;
            walk.scans(20);
            const Pose e = walk.error();
            std::printf("turned by 90 deg at %.2f rad/s, noise %u: worst %.2f deg off, %.2f deg and %.3f m after it\n",
                        rate, seed, worst / DEG, e.yaw / DEG, std::hypot(e.x, e.y));
            TEST_ASSERT_FLOAT_WITHIN(0.001f, 0, walk.believed.yaw);
            TEST_ASSERT_EQUAL(int(Tracking::TRACKING), int(walk.localizer->tracking()));
            TEST_ASSERT_LESS_THAN_FLOAT(trails, worst);
            TEST_ASSERT_LESS_THAN_FLOAT(0.05f, std::hypot(e.x, e.y));
        }
    }
}

// The map holds what one place shows. Set down where it shows little, the robot fits the room turned half round, which
// cannot always be told from the truth.
void test_a_lost_robot_is_hardly_ever_put_where_it_is_not() {
    Walk walk(lidar_room::furnished(), {-1.0f, -0.4f, 0});
    walk.speed = 0;
    walk.begin();
    walk.scans(5);
    auto search = std::make_unique<PlaceSearch>();
    static DistanceField workspace;
    std::mt19937 random(5);
    std::uniform_real_distribution<float> x(-3.3f, 3.6f), y(-2.6f, 2.5f), yaw(-PI, PI);
    int right = 0, wrong = 0;
    for (int n = 0; n < 60; n++) {
        walk.body.x = x(random), walk.body.y = y(random), walk.body.yaw = yaw(random);
        walk.rig.nextScan();
        Pose found;
        if (search->find(walk.localizer->map(), walk.rig.nextScan(), workspace, found) != PlaceSearch::Result::FOUND)
            continue;
        const Pose off = inverse(found) * walk.inMap();
        (std::hypot(off.x, off.y) < 0.1f && std::fabs(off.yaw) < 3 * DEG ? right : wrong)++;
    }
    std::printf("set down at 60 places: %d found, %d wrong\n", right, wrong);
    TEST_ASSERT_LESS_THAN(3, wrong);
    TEST_ASSERT_GREATER_THAN(30, right);
}

// The same bare rectangle from either end: a guess would be wrong half the time.
void test_a_place_that_looks_like_another_is_not_guessed() {
    Walk walk({{-3.1f, -2.1f, 3.1f, -2}, {-3.1f, 2, 3.1f, 2.1f}, {-3.1f, -2, -3, 2}, {3, -2, 3.1f, 2}});
    walk.speed = 0;
    walk.begin();
    walk.scans(20);
    walk.body.x = 1.2f, walk.body.y = -0.5f, walk.body.yaw = 80 * DEG;
    walk.scans(10);
    TEST_ASSERT_EQUAL(int(Tracking::LOST), int(walk.localizer->tracking()));
    static DistanceField workspace;
    TEST_ASSERT_EQUAL(int(PlaceSearch::Result::AMBIGUOUS),
                      int(walk.localizer->findPlace(walk.rig.nextScan(), workspace)));
    TEST_ASSERT_EQUAL(int(Tracking::LOST), int(walk.localizer->tracking()));
}

void test_a_robot_carried_to_another_room_is_nowhere() {
    Walk walk(lidar_room::furnished(), {-1.0f, 0, 0});
    walk.speed = 0;
    walk.begin();
    walk.scans(20);
    walk.rig.lidar.room = {{-1.1f, -1.6f, 1.1f, -1.5f},
                           {-1.1f, 1.5f, 1.1f, 1.6f},
                           {-1.1f, -1.5f, -1, 1.5f},
                           {1, -1.5f, 1.1f, 1.5f},
                           {0.4f, 0.8f, 1, 1.5f}};
    walk.body = {};
    walk.scans(10);
    TEST_ASSERT_EQUAL(int(Tracking::LOST), int(walk.localizer->tracking()));
    static DistanceField workspace;
    TEST_ASSERT_EQUAL(int(PlaceSearch::Result::NOWHERE),
                      int(walk.localizer->findPlace(walk.rig.nextScan(), workspace)));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_the_map_holds_the_room_where_it_is);
    RUN_TEST(test_a_slipping_drifting_walk_keeps_its_place);
    RUN_TEST(test_a_fast_turn_keeps_its_heading);
    RUN_TEST(test_a_bare_corridor_is_walked_as_the_odometry_tells);
    RUN_TEST(test_the_end_of_a_corridor_corrects_the_way_along_it);
    RUN_TEST(test_a_person_who_leaves_leaves_no_wall);
    RUN_TEST(test_a_robot_set_down_elsewhere_is_lost_and_then_found);
    RUN_TEST(test_a_place_in_doubt_is_proved_before_the_map_is_drawn_again);
    RUN_TEST(test_a_robot_that_looks_to_and_fro_does_not_make_the_map_creep);
    RUN_TEST(test_a_turning_robot_draws_at_once_what_it_sees_for_the_first_time);
    RUN_TEST(test_a_robot_held_in_place_does_not_drag_the_map_along);
    RUN_TEST(test_a_robot_carried_slowly_keeps_its_place_and_its_map);
    RUN_TEST(test_a_robot_turned_slowly_by_hand_is_followed_by_the_scans);
    RUN_TEST(test_a_lost_robot_is_hardly_ever_put_where_it_is_not);
    RUN_TEST(test_a_place_that_looks_like_another_is_not_guessed);
    RUN_TEST(test_a_robot_carried_to_another_room_is_nowhere);
    return UNITY_END();
}
