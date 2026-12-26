// Host tests of the map and the robot's place in it, over made-up rooms and an odometry that errs.

#include <unity.h>
#include <cmath>
#include <cstdio>
#include <initializer_list>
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
    float slip = Localizer::SLIP;
    float speed = 0.2f, turnRate = 0;
    bool held = false; // the feet move and the body does not
    Body body;         // the robot does not know of its roll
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
            Body level = body;
            level.roll = 0;
            MotionSample s = motionOf(level, t);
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
        localizer->add(s, slip);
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
        float worst = 0, worstYaw = 0, unsure = 0;
        for (int i = 0; i < 500; i++) { // two circles of 0.8 m
            walk.scan();
            const Pose e = walk.error();
            worst = std::max(worst, std::hypot(e.x, e.y));
            worstYaw = std::max(worstYaw, std::fabs(e.yaw));
            unsure = std::max(unsure, walk.localizer->unsureBy());
        }
        const Pose alone = inverse(walk.believed) * walk.inMap();
        std::printf(
            "walk of 10 m, noise %u: worst %.3f m and %.2f deg off; the odometry alone ends %.3f m and %.1f deg off\n",
            seed, worst, worstYaw / DEG, std::hypot(alone.x, alone.y), std::fabs(alone.yaw) / DEG);
        TEST_ASSERT_GREATER_THAN_FLOAT(0.3f, std::hypot(alone.x, alone.y));
        TEST_ASSERT_LESS_THAN_FLOAT(0.06f, worst);
        TEST_ASSERT_LESS_THAN_FLOAT(1 * DEG, worstYaw);
        TEST_ASSERT_LESS_THAN_FLOAT(Localizer::UNSURE_M / 2, unsure);
        TEST_ASSERT_EQUAL(int(Tracking::TRACKING), int(walk.localizer->tracking()));
    }
}

// Along a wall, which still fits, faster than the match can follow. It must not take the place it knew for the new one
// and draw the room there once more.
void test_a_robot_moved_aside_fast_notices_and_finds_its_place() {
    for (const Pose& by : {Pose {-0.2f, 0, 0}, Pose {-0.5f, 0, 0}, Pose {-0.7f, 0.2f, 0}, Pose {0, 0, 9 * DEG}})
        for (unsigned seed = 1; seed <= SEEDS; seed++) {
            Walk walk(lidar_room::furnished(), {}, seed);
            walk.speed = 0;
            walk.begin();
            walk.scans(20);
            const int scans = std::max(3, static_cast<int>(std::lround(std::hypot(by.x, by.y) / 0.1f)));
            for (int i = 0; i < scans; i++) {
                const Pose to =
                    Pose {walk.body.x, walk.body.y, walk.body.yaw} * Pose {by.x / scans, by.y / scans, by.yaw / scans};
                walk.body.x = to.x, walk.body.y = to.y, walk.body.yaw = to.yaw;
                walk.scan();
            }
            const auto field = std::make_unique<DistanceField>();
            for (int i = 0; i < 40; i++) {
                const Scan& scan = walk.scan();
                if (walk.localizer->tracking() == Tracking::LOST) walk.localizer->findPlace(scan, *field);
            }
            TEST_ASSERT_TRUE(walk.localizer->sure());
            TEST_ASSERT_LESS_THAN_FLOAT(Grid::CELL_M, std::hypot(walk.error().x, walk.error().y));
            TEST_ASSERT_LESS_THAN_FLOAT(1 * DEG, std::fabs(walk.error().yaw));
        }
}

void test_someone_who_steps_up_to_it_does_not_cost_the_robot_its_place() {
    Walk walk(lidar_room::furnished());
    walk.speed = 0;
    walk.begin();
    walk.scans(20);
    for (const float x : {-0.1f, 0.1f}) walk.rig.lidar.room.push_back({x - 0.06f, 0.29f, x + 0.06f, 0.41f});
    for (int i = 0; i < 60; i++) {
        walk.scan();
        TEST_ASSERT_TRUE(walk.localizer->sure());
    }
}

// They tell neither that it is where it was nor that it is not.
void test_scans_of_hardly_any_returns_do_not_cost_the_robot_its_place() {
    Walk walk(lidar_room::furnished());
    walk.speed = 0;
    walk.begin();
    walk.scans(20);
    lidar_room::Room& room = walk.rig.lidar.room;
    for (lidar_room::Box& box : room) box.givesReturn = false;
    room.push_back({-0.05f, 0.9f, 0.05f, 1.0f}); // a thing that the map has not
    walk.scans(20);
    TEST_ASSERT_LESS_THAN(Localizer::JUDGED, walk.localizer->fit().known());
    TEST_ASSERT_TRUE(walk.localizer->sure());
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
// and no less, wherever the walls lie on the cells. That it may be wrong must be said.
void test_a_bare_corridor_is_walked_as_the_odometry_tells() {
    for (unsigned seed = 1; seed <= CORRIDORS; seed++) {
        const float wall = 0.59f + 0.0073f * seed; // on the map's cells in every way
        Walk walk({{-wall - 0.1f, -30, -wall, 30}, {wall, -30, wall + 0.1f, 30}}, {}, seed);
        walk.scale = 1.05f, walk.drift = 0.5f * DEG;
        walk.slip = seed % 2 ? Localizer::SLIP : Localizer::WALK_SLIP;
        walk.begin();
        walk.scans(250);
        const Pose e = walk.error();
        const float way = walk.body.y - walk.firstScan.y;
        std::printf("corridor of %.1f m, noise %u: %.3f m off along it, %.3f m across, %.2f deg\n", way, seed, e.y, e.x,
                    e.yaw / DEG);
        TEST_ASSERT_FLOAT_WITHIN(0.02f, -0.05f * way, e.y);
        TEST_ASSERT_FLOAT_WITHIN(Grid::CELL_M, 0, e.x);
        TEST_ASSERT_FLOAT_WITHIN(1 * DEG, 0, e.yaw);
        TEST_ASSERT_FLOAT_WITHIN(0.1f, walk.slip * way * walk.scale, walk.localizer->unsureBy());
    }
}

// The walls are then drawn in steps, which are no sight of the way along them.
void test_a_corridor_aslant_on_the_grid_shows_no_way_along_it_either() {
    for (const float aslant : {20.0f, 42.0f, 45.0f}) {
        for (unsigned seed = 1; seed <= SEEDS; seed++) {
            Walk walk({{-0.8f, -30, -0.7f, 30}, {0.7f, -30, 0.8f, 30}}, {0, 0, aslant * DEG}, seed);
            walk.speed = 0, walk.turnRate = -aslant * DEG;
            walk.slip = Localizer::WALK_SLIP;
            walk.begin();
            const int64_t turned = walk.steppedUs + 1000000;
            while (walk.steppedUs < turned) walk.scan();
            walk.body.yaw = 0, walk.turnRate = 0, walk.speed = 0.2f;
            const float from = walk.body.y;
            walk.scans(250);
            const float way = walk.body.y - from;
            std::printf("corridor of %.1f m, %.0f deg aslant, noise %u: %.3f m off, unsure by %.2f m\n", way, aslant,
                        seed, walk.error().y, walk.localizer->unsureBy());
            TEST_ASSERT_FLOAT_WITHIN(0.1f, 0, walk.error().y);
            TEST_ASSERT_FLOAT_WITHIN(0.05f, walk.slip * way, walk.localizer->unsureBy());
        }
    }
}

// From its middle both ends could be the floor for all the lidar can tell, but not both at once.
void test_a_room_of_8_m_leaves_no_doubt_from_its_middle_on() {
    for (unsigned seed = 1; seed <= SEEDS; seed++) {
        Walk walk({{-1.8f, -4.1f, 1.8f, -4}, {-1.8f, 4, 1.8f, 4.1f}, {-1.9f, -4, -1.8f, 4}, {1.8f, -4, 1.9f, 4}}, {},
                  seed);
        walk.begin();
        float unsure = 0;
        for (int i = 0; i < 150; i++) {
            walk.scan();
            unsure = std::max(unsure, walk.localizer->unsureBy());
        }
        std::printf("3 m from the middle of a room, noise %u: unsure by %.3f m at most\n", seed, unsure);
        TEST_ASSERT_LESS_THAN_FLOAT(Grid::CELL_M, unsure);
    }
}

// Its like niches fit the map again one door farther on, so they do not show how far it has come.
void test_a_row_of_like_doors_does_not_hold_the_place() {
    lidar_room::Room corridor {{-0.9f, -30, -0.8f, 30}, {0.8f, -30, 0.9f, 30}};
    for (float y = -20; y < 20; y += 1.2f)
        for (const float x : {-0.8f, 0.7f}) corridor.push_back({x, y, x + 0.1f, y + 0.4f});
    Walk walk(corridor);
    walk.slip = Localizer::WALK_SLIP;
    walk.begin();
    walk.scans(250);
    const float way = walk.body.y - walk.firstScan.y;
    std::printf("past a row of doors, %.1f m: %.3f m off, unsure by %.2f m\n", way, walk.error().y,
                walk.localizer->unsureBy());
    TEST_ASSERT_FLOAT_WITHIN(0.05f, walk.slip * way, walk.localizer->unsureBy());
}

// Whether what a robot sees from where it stands holds it across and along its way.
void test_only_walls_across_a_way_hold_the_place_along_it() {
    struct Sight {
        lidar_room::Room room;
        float aslant, beamOff;
        bool along;
    };
    const lidar_room::Box left {-0.8f, -30, -0.7f, 30}, right {0.7f, -30, 0.8f, 30};
    const auto end = [](float y) { return lidar_room::Box {-0.7f, y, 0.7f, y + 0.1f}; };
    const Sight sights[] = {{{left, right}, 0, 0, false},
                            {{left, right}, 42, 0, false},
                            {{left, right}, 0, 2.8f, false}, // the floor 3 m ahead
                            {{left, right}, 0, -2.8f, false},
                            {{left, right, end(1.5f)}, 0, 0, true},
                            {{left, right, end(3.5f)}, 0, 0, false}, // it might be the floor
                            {{left, right, end(3.5f), end(-3.6f)}, 0, 0, true},
                            {{left, right, end(3.5f), end(-3.6f)}, 42, 0, true}};
    for (const Sight& s : sights) {
        Walk walk(s.room, {0, 0, s.aslant * DEG});
        walk.speed = 0;
        walk.body.roll = s.beamOff * DEG;
        walk.begin();
        walk.scans(20);
        const Scan& scan = walk.scan();
        const Pose at = walk.localizer->atLastScan().pose;
        const float turned = -s.aslant * DEG;
        const Point along {-std::sin(turned), std::cos(turned)}, across {along.y, -along.x};
        std::printf("%zu walls, %.0f deg aslant, the beam %.1f deg off\n", s.room.size(), s.aslant, s.beamOff);
        TEST_ASSERT_TRUE(ScanMatcher::holds(walk.localizer->map(), scan, at, across));
        TEST_ASSERT_EQUAL(s.along, ScanMatcher::holds(walk.localizer->map(), scan, at, along));
    }
}

// The one behind it, which it stood before, is no floor for being 3.5 m off now.
void test_a_wall_once_seen_from_near_holds_the_place_from_afar() {
    Walk walk({{-0.8f, -30, -0.7f, 30}, {0.7f, -30, 0.8f, 30}, {-0.7f, -1.4f, 0.7f, -1.3f}});
    walk.slip = Localizer::WALK_SLIP;
    walk.begin();
    walk.scans(110);
    const Pose at = walk.localizer->atLastScan().pose;
    TEST_ASSERT_TRUE(ScanMatcher::holds(walk.localizer->map(), walk.scan(), at, {0, 1}));
    TEST_ASSERT_LESS_THAN_FLOAT(0.02f, walk.localizer->unsureBy());
}

// It starts where the corridor is wider. From nowhere else does it see that, as the far walls there are black. On its
// way out it slips by 15 %.
void test_back_from_a_long_corridor_the_robot_knows_its_place_again() {
    const lidar_room::Room corridor {{-0.8f, -30, -0.7f, -1.5f},
                                     {0.7f, -30, 0.8f, -1.5f},
                                     {-0.8f, 1.5f, -0.7f, 30},
                                     {0.7f, 1.5f, 0.8f, 30},
                                     {-2, -1.6f, -0.7f, -1.5f, 2.5f, false},
                                     {0.7f, -1.6f, 2, -1.5f, 2.5f, false},
                                     {-2, 1.5f, -0.7f, 1.6f},
                                     {0.7f, 1.5f, 2, 1.6f},
                                     {-2.1f, -1.6f, -2, 1.6f},
                                     {2, -1.6f, 2.1f, 1.6f}};
    for (unsigned seed = 1; seed <= SEEDS; seed++) {
        Walk walk(corridor, {}, seed);
        walk.scale = 1.15f;
        walk.begin();
        walk.scans(350);
        const float unsure = walk.localizer->unsureBy(), off = std::fabs(walk.error().y);
        walk.scale = 1, walk.speed = -walk.speed;
        float worstWhileSure = 0;
        int shifts = 0;
        for (int i = 0; i < 350; i++) {
            walk.scan();
            if (walk.localizer->unsureBy() < Grid::CELL_M)
                worstWhileSure = std::max(worstWhileSure, std::fabs(walk.error().y));
            shifts += walk.localizer->shifted();
        }
        std::printf("7 m along a corridor, noise %u: %.2f m off and unsure by %.2f m; back again %.3f m off\n", seed,
                    off, unsure, std::fabs(walk.error().y));
        TEST_ASSERT_GREATER_THAN_FLOAT(0.6f, off);
        TEST_ASSERT_GREATER_THAN_FLOAT(off, unsure);
        TEST_ASSERT_LESS_THAN_FLOAT(0.05f, worstWhileSure);
        TEST_ASSERT_LESS_THAN_FLOAT(0.02f, walk.localizer->unsureBy());
        // At the jump, and at most once before it as the place creeps that way.
        TEST_ASSERT_GREATER_THAN(0, shifts);
        TEST_ASSERT_LESS_OR_EQUAL(2, shifts);
        // Nor has it drawn the walls beside the corridor's mouth a second time, 0.8 m off.
        for (const float x : {-1.4f, 1.4f}) TEST_ASSERT_EQUAL(0, occupiedAround(walk, {x, 0.5f}, 0.5f));
    }
}

// The end behind it gives no return while the robot leaves, slipping by 15 %, but does when it comes back.
void test_the_end_of_a_corridor_seen_from_afar_is_not_drawn_at_a_wrong_place() {
    Walk walk({{-0.8f, -30, -0.7f, 30}, {0.7f, -30, 0.8f, 30}, {-0.7f, -1.6f, 0.7f, -1.5f}});
    lidar_room::Box& end = walk.rig.lidar.room.back();
    walk.begin();
    walk.scans(10);
    end.givesReturn = false;
    walk.scale = 1.15f;
    walk.scans(350);
    const float off = std::fabs(walk.error().y);
    end.givesReturn = true;
    walk.scale = 1, walk.speed = -walk.speed;
    walk.scans(355);
    std::printf("back at the end that was not seen: %.2f m off, then %.3f m\n", off, std::fabs(walk.error().y));
    TEST_ASSERT_GREATER_THAN_FLOAT(0.8f, off);
    TEST_ASSERT_LESS_THAN_FLOAT(0.05f, std::fabs(walk.error().y));
    TEST_ASSERT_LESS_THAN_FLOAT(Grid::CELL_M, walk.localizer->unsureBy());
}

// It draws the floor far ahead as a wall across the corridor, which goes along with the robot, and to and fro as the
// body rocks.
void test_the_floor_seen_by_a_tilted_beam_is_not_taken_for_the_end_of_the_corridor() {
    for (const float tilt : {2.0f, -2.0f, 2.8f}) {
        for (const float rocks : {0.0f, 0.7f}) {
            Walk walk({{-0.8f, -30, -0.7f, 30}, {0.7f, -30, 0.8f, 30}});
            walk.body.roll = tilt * DEG;
            walk.slip = Localizer::WALK_SLIP;
            walk.begin();
            for (int i = 0; i < 250; i++) {
                walk.body.roll = (tilt + rocks * std::sin(0.8f * i)) * DEG;
                walk.scan();
            }
            const float way = walk.body.y - walk.firstScan.y;
            std::printf("corridor of %.1f m, the beam %.1f deg off and %.1f to and fro: %.3f m off, unsure by %.2f m\n",
                        way, tilt, rocks, walk.error().y, walk.localizer->unsureBy());
            TEST_ASSERT_FLOAT_WITHIN(0.1f, 0, walk.error().y);
            TEST_ASSERT_FLOAT_WITHIN(0.05f, walk.slip * way, walk.localizer->unsureBy());
        }
    }
}

// Through a door it has seen one wall of the room beside. When it is back the door is shut, and as it opens it shows
// the other wall of that room, 1.6 m from the first.
void test_the_like_wall_of_a_room_beside_is_not_taken_for_the_one_it_knows() {
    const lidar_room::Room corridor {{-0.8f, -30, -0.7f, 30}, {0.7f, -30, 0.8f, 3.6f}, {0.7f, 4.4f, 0.8f, 30}};
    const auto with = [&](std::initializer_list<lidar_room::Box> more) {
        lidar_room::Room room = corridor;
        room.insert(room.end(), more);
        return room;
    };
    const lidar_room::Box known {0.8f, 4.8f, 3, 4.9f}, other {0.8f, 3.1f, 3, 3.2f}, door {0.7f, 3.6f, 0.8f, 4.4f};
    Walk walk(with({known}));
    walk.body.height = 0.12f; // from which the lidar sees that wall well
    walk.begin();
    walk.scans(400);
    walk.rig.lidar.room = with({other, door});
    walk.speed = -walk.speed;
    walk.scans(175);
    walk.rig.lidar.room = with({other});
    float worst = 0;
    for (int i = 0; i < 100; i++) {
        walk.scan();
        worst = std::max(worst, std::fabs(walk.error().y));
    }
    std::printf("past a door with another wall behind it: worst %.3f m off\n", worst);
    TEST_ASSERT_LESS_THAN_FLOAT(0.1f, worst);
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
    RUN_TEST(test_a_robot_moved_aside_fast_notices_and_finds_its_place);
    RUN_TEST(test_someone_who_steps_up_to_it_does_not_cost_the_robot_its_place);
    RUN_TEST(test_scans_of_hardly_any_returns_do_not_cost_the_robot_its_place);
    RUN_TEST(test_a_fast_turn_keeps_its_heading);
    RUN_TEST(test_a_bare_corridor_is_walked_as_the_odometry_tells);
    RUN_TEST(test_a_corridor_aslant_on_the_grid_shows_no_way_along_it_either);
    RUN_TEST(test_a_room_of_8_m_leaves_no_doubt_from_its_middle_on);
    RUN_TEST(test_a_row_of_like_doors_does_not_hold_the_place);
    RUN_TEST(test_only_walls_across_a_way_hold_the_place_along_it);
    RUN_TEST(test_a_wall_once_seen_from_near_holds_the_place_from_afar);
    RUN_TEST(test_back_from_a_long_corridor_the_robot_knows_its_place_again);
    RUN_TEST(test_the_end_of_a_corridor_seen_from_afar_is_not_drawn_at_a_wrong_place);
    RUN_TEST(test_the_floor_seen_by_a_tilted_beam_is_not_taken_for_the_end_of_the_corridor);
    RUN_TEST(test_the_like_wall_of_a_room_beside_is_not_taken_for_the_one_it_knows);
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
