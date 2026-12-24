// Host tests of the way to a goal, over maps drawn by the mapping itself from made-up rooms.

#include <unity.h>
#include <cmath>
#include <cstdio>
#include <memory>
#include <lidar_room.h>
#include <mapping/path_planner.h>

using namespace mapping;
using lidar_room::Body;
using lidar_room::Box;
using lidar_room::Room;

namespace {

constexpr LidarMount MOUNT {.y = -0.05f, .z = 0.08f};
constexpr Clearance CLEARANCE;

/** A room as the robot has it after standing at each of `places` for a second. */
struct Drawn {
    std::unique_ptr<OccupancyMap> map = std::make_unique<OccupancyMap>();
    std::unique_ptr<ObstacleLayer> low = std::make_unique<ObstacleLayer>();
    std::unique_ptr<PathPlanner> planner = std::make_unique<PathPlanner>();
    std::unique_ptr<DistanceField> field = std::make_unique<DistanceField>();
    Path path;

    Drawn(const Room& room, std::initializer_list<Point> places) {
        map->clear();
        for (const Point& at : places) {
            lidar_room::Rig rig(room, MOUNT);
            rig.truth = [at](int64_t) { return Body {.x = at.x, .y = at.y}; };
            for (int i = 0; i < 10; i++)
                map->write(rig.nextScan(), {at.x, at.y, 0}, [](const ScanPoint&) { return false; }, true);
        }
    }

    PlanResult plan(Point from, Point to) { return planner->plan(*map, *low, CLEARANCE, from, to, *field, path); }

    /** The least distance from the path to any box, and its length. */
    float room(const Room& boxes) const {
        float least = INFINITY;
        walk([&](Point p) {
            for (const Box& b : boxes)
                least = std::min(least, std::hypot(std::max({b.x0 - p.x, 0.0f, p.x - b.x1}),
                                                   std::max({b.y0 - p.y, 0.0f, p.y - b.y1})));
        });
        return least;
    }
    float length() const {
        float sum = 0;
        for (size_t i = 1; i < path.count; i++) sum += distance(path.corners[i - 1], path.corners[i]);
        return sum;
    }

  private:
    template <typename Visit>
    void walk(Visit visit) const {
        for (size_t i = 1; i < path.count; i++) {
            const Point a = path.corners[i - 1], b = path.corners[i];
            for (int n = 0; n <= 100; n++) visit({a.x + (b.x - a.x) * n / 100, a.y + (b.y - a.y) * n / 100});
        }
    }
};

/** Two rooms of 4 x 4 m, one above the other, with a door of `width` in the wall between them, off the middle. */
Room twoRooms(float width) {
    return {{-2.1f, -2.1f, 2.1f, -2}, {-2.1f, 6.1f, 2.1f, 6.2f}, {-2.1f, -2, -2, 6.1f},
            {2, -2, 2.1f, 6.1f},      {-2, 2, 0.51f, 2.1f},      {0.51f + width, 2, 2, 2.1f}};
}

void assertResult(PlanResult expected, PlanResult actual) { TEST_ASSERT_EQUAL(int(expected), int(actual)); }

} // namespace

void setUp() {}
void tearDown() {}

void test_the_way_leads_round_the_table_with_room_for_the_robot() {
    const Room room = lidar_room::furnished();
    Drawn drawn(room, {{0, 0}, {0.9f, 2.3f}, {3.3f, 2}});
    assertResult(PlanResult::FOUND, drawn.plan({0.8f, 1.3f}, {3.4f, 1.4f}));
    std::printf("round the table: %.2f m, %zu corners, %.2f m clear\n", drawn.length(), drawn.path.count,
                drawn.room(room));
    TEST_ASSERT_GREATER_THAN_FLOAT(0.27f, drawn.room(room)); // the feet's circle
    TEST_ASSERT_LESS_THAN_FLOAT(3.8f, drawn.length());       // 2.6 m through the table
    TEST_ASSERT_LESS_OR_EQUAL(6, drawn.path.count);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.8f, drawn.path.corners[0].x);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 3.4f, drawn.path.corners[drawn.path.count - 1].x);
}

void test_an_open_room_is_crossed_straight() {
    Drawn drawn(lidar_room::furnished(), {{0, 0}});
    assertResult(PlanResult::FOUND, drawn.plan({-1, -0.5f}, {1.5f, 0.2f}));
    TEST_ASSERT_EQUAL(2, drawn.path.count);
}

void test_a_door_is_passed_in_its_middle_and_a_gap_too_narrow_is_not() {
    for (const float width : {0.90f, 0.80f, 0.75f, 0.70f}) {
        const Room room = twoRooms(width);
        Drawn drawn(room, {{0, 0}, {0.51f + width / 2, 1.5f}, {0, 4}});
        assertResult(PlanResult::FOUND, drawn.plan({0, 0}, {-1, 4}));
        std::printf("door of %.2f m: %.3f m clear\n", width, drawn.room(room));
        TEST_ASSERT_GREATER_THAN_FLOAT(0.27f, drawn.room(room));
    }
    Drawn narrow(twoRooms(0.5f), {{0, 0}, {0.76f, 1.5f}, {0, 4}});
    assertResult(PlanResult::NO_WAY, narrow.plan({0, 0}, {-1, 4}));
}

void test_what_was_never_seen_is_no_place_to_go() {
    // A black cupboard in the middle: no return, so neither it nor what lies behind it is known.
    Room room = lidar_room::furnished();
    room.push_back({0, 1.0f, 0.5f, 1.5f, 2.5f, false});
    Drawn drawn(room, {{0, 0}});
    assertResult(PlanResult::GOAL_CLOSED, drawn.plan({0, 0}, {0.2f, 1.2f}));
    assertResult(PlanResult::GOAL_CLOSED, drawn.plan({0, 0}, {0.3f, 2.0f}));
    assertResult(PlanResult::GOAL_CLOSED, drawn.plan({0, 0}, {2.1f, 1.4f})); // in the table
    assertResult(PlanResult::GOAL_CLOSED, drawn.plan({0, 0}, {50, 50}));
}

void test_a_low_obstacle_closes_the_way_and_the_seen_floor_opens_it() {
    const Room room = twoRooms(0.9f);
    Drawn drawn(room, {{0, 0}, {0.96f, 1.5f}, {0, 4}});
    assertResult(PlanResult::FOUND, drawn.plan({0, 0}, {0, 4}));
    const Point doorstep {0.96f, 2.0f};
    for (int i = 0; i < 3; i++) drawn.low->observe(Grid::cellAt(doorstep), ObstacleLayer::HAZARD);
    assertResult(PlanResult::NO_WAY, drawn.plan({0, 0}, {0, 4}));
    for (int i = 0; i < 5; i++) drawn.low->observe(Grid::cellAt(doorstep), ObstacleLayer::FLOOR);
    assertResult(PlanResult::FOUND, drawn.plan({0, 0}, {0, 4}));
}

// The ground sensor has seen a stretch of a stair's edge; the way leads round its end, and well away from it.
void test_more_room_is_kept_to_a_drop_than_to_other_things() {
    const Room room = lidar_room::furnished();
    const auto roomKept = [&](bool drop) {
        Drawn drawn(room, {{0, 0}});
        Room edge;
        for (float x = -1.2f; x < 0.3f; x += Grid::CELL_M) {
            const Point at = Grid::centre(Grid::cellAt({x, 0.6f}));
            for (int i = 0; i < 3; i++) drawn.low->observe(Grid::cellAt(at), ObstacleLayer::HAZARD, drop);
            edge.push_back({at.x, at.y, at.x, at.y});
        }
        assertResult(PlanResult::FOUND, drawn.plan({-0.4f, 0}, {-0.4f, 1.4f}));
        return drawn.room(edge);
    };
    TEST_ASSERT_GREATER_THAN_FLOAT(0.47f, roomKept(true));
    TEST_ASSERT_LESS_THAN_FLOAT(0.45f, roomKept(false));
}

void test_a_robot_at_a_drop_may_leave_but_not_along_it() {
    Drawn drawn(lidar_room::furnished(), {{0, 0}});
    Room edge;
    for (float x = -1.2f; x < 1.2f; x += Grid::CELL_M) {
        const Point at = Grid::centre(Grid::cellAt({x, 0.4f}));
        for (int i = 0; i < 3; i++) drawn.low->observe(Grid::cellAt(at), ObstacleLayer::HAZARD, true);
        edge.push_back({at.x, at.y, at.x, at.y});
    }
    assertResult(PlanResult::FOUND, drawn.plan({-0.9f, 0.1f}, {0.9f, -0.3f}));
    TEST_ASSERT_GREATER_THAN_FLOAT(0.25f, drawn.room(edge));
    bool away = false;
    for (size_t i = 1; i + 1 < drawn.path.count; i++) away |= drawn.path.corners[i].y < -0.06f;
    TEST_ASSERT_TRUE_MESSAGE(away, "it goes along the edge");
    assertResult(PlanResult::GOAL_CLOSED, drawn.plan({-0.9f, 0.1f}, {0.9f, 0.0f}));
}

void test_a_robot_hemmed_in_too_close_may_leave() {
    Room room = lidar_room::furnished();
    room.push_back({-0.2f, 0.25f, 0.2f, 0.5f});
    Drawn drawn(room, {{0, 0}});
    assertResult(PlanResult::FOUND, drawn.plan({0, 0}, {-1, -0.5f}));
    // But not through what it stands at.
    assertResult(PlanResult::FOUND, drawn.plan({0, 0}, {1.0f, 0.5f}));
    TEST_ASSERT_GREATER_THAN_FLOAT(0.18f, drawn.room(room));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_the_way_leads_round_the_table_with_room_for_the_robot);
    RUN_TEST(test_an_open_room_is_crossed_straight);
    RUN_TEST(test_a_door_is_passed_in_its_middle_and_a_gap_too_narrow_is_not);
    RUN_TEST(test_what_was_never_seen_is_no_place_to_go);
    RUN_TEST(test_a_low_obstacle_closes_the_way_and_the_seen_floor_opens_it);
    RUN_TEST(test_more_room_is_kept_to_a_drop_than_to_other_things);
    RUN_TEST(test_a_robot_at_a_drop_may_leave_but_not_along_it);
    RUN_TEST(test_a_robot_hemmed_in_too_close_may_leave);
    return UNITY_END();
}
