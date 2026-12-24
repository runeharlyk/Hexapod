// Host tests of the navigator's moves, on a motion the test plays: what it asks for, and when it stops.

#include <unity.h>
#include <cmath>
#include <vector>
#include <mapping/navigator.h>

using namespace mapping;

namespace {

constexpr float DEG = PI / 180;
constexpr int64_t SCAN_US = 100000;

/** The robot and its motion, moved by the test. */
struct Play {
    Navigator navigator {Footprint {}, 1.0f};
    Pose robot;
    GoalState motion = GoalState::IDLE;
    bool placeKnown = true;
    PlanResult result = PlanResult::FOUND;
    std::vector<Point> way; // the corners after the robot
    int plans = 0;
    int64_t nowUs = 0;

    MotionRequest look() {
        nowUs += SCAN_US;
        return navigator.update(nowUs, robot, placeKnown, motion, [this](const Point&, Path& path) {
            plans++;
            path.count = 0;
            path.corners[path.count++] = {robot.x, robot.y};
            for (const Point& p : way) path.corners[path.count++] = p;
            return result;
        });
    }
    MotionRequest go(Point goal) {
        navigator.goTo(goal, nowUs);
        look();
        return look();
    }
    void assertState(NavigationState expected) const { TEST_ASSERT_EQUAL(int(expected), int(navigator.state())); }
};

} // namespace

void setUp() {}
void tearDown() {}

void test_it_turns_to_the_way_and_walks_it_in_pieces() {
    Play play;
    play.way = {{2.5f, 0}}; // at its right
    MotionRequest request = play.go({2.5f, 0});
    TEST_ASSERT_TRUE(request.start.has_value());
    TEST_ASSERT_EQUAL(int(GoalKind::TURN), int(request.start->kind));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -90 * DEG, request.start->angle); // clockwise
    play.motion = GoalState::RUNNING;
    TEST_ASSERT_FALSE(play.look().start.has_value());
    play.robot.yaw = -90 * DEG;
    play.motion = GoalState::REACHED;
    play.look();
    for (const float expected : {1.0f, 1.0f, 0.5f}) {
        request = play.look();
        TEST_ASSERT_TRUE(request.start.has_value());
        TEST_ASSERT_EQUAL(int(GoalKind::FORWARD), int(request.start->kind));
        TEST_ASSERT_FLOAT_WITHIN(1e-3f, expected, request.start->distance);
        play.motion = GoalState::RUNNING;
        play.look();
        play.robot.x += expected;
        play.motion = GoalState::REACHED;
        play.look();
    }
    play.look();
    play.assertState(NavigationState::REACHED);
}

void test_something_ahead_ends_the_walk_and_a_new_way_is_sought() {
    Play play;
    play.way = {{0, 3}};
    play.go({0, 3});
    play.motion = GoalState::RUNNING;
    play.look();
    static Scan scan;
    scan.count = 40;
    const auto show = [&](Point at) {
        for (size_t i = 0; i < scan.count; i++) scan.points[i] = {.at = {at.x + 0.001f * i, at.y}, .solid = true};
        return play.navigator.hazard(scan);
    };
    TEST_ASSERT_FALSE(show({0, 0.5f}));      // not yet
    TEST_ASSERT_FALSE(show({0.25f, 0.30f})); // beside the way
    TEST_ASSERT_FALSE(show({0, -0.3f}));     // behind
    TEST_ASSERT_TRUE(show({0, 0.30f}));
    scan.count = 2;
    TEST_ASSERT_FALSE(show({0, 0.30f})); // noise
    TEST_ASSERT_TRUE(play.navigator.avoid(play.nowUs).cancel);
    play.motion = GoalState::CANCELLED;
    const int plans = play.plans;
    TEST_ASSERT_FALSE(play.look().start.has_value());
    TEST_ASSERT_EQUAL(plans, play.plans);
    play.nowUs += Navigator::REST_US;
    TEST_ASSERT_TRUE(play.look().start.has_value());
    TEST_ASSERT_EQUAL(plans + 1, play.plans);
}

// The walk ends 0.10 m on, before the wall the scan shows.
void test_what_lies_past_the_walks_end_does_not_stop_it() {
    Play play;
    play.way = {{0, 0.10f}};
    play.go({0, 0.10f});
    play.motion = GoalState::RUNNING;
    play.robot.y = 0.09f;
    play.look();
    TEST_ASSERT_TRUE(play.navigator.inStrip({0, 0.22f}));
    TEST_ASSERT_FALSE(play.navigator.inStrip({0, 0.25f}));
}

void test_a_walk_that_gets_nowhere_ends_as_a_bump() {
    Play play;
    play.way = {{0, 3}};
    play.go({0, 3});
    play.motion = GoalState::RUNNING;
    for (int scan = 0; scan < 30; scan++) { // 0.02 m a scan: 0.6 m on
        play.robot.y += 0.02f;
        TEST_ASSERT_FALSE(play.look().cancel);
    }
    MotionRequest request;
    int scans = 0;
    while (!request.cancel && scans < 30) request = play.look(), scans++;
    TEST_ASSERT_TRUE(request.bumped);
    TEST_ASSERT_INT_WITHIN(2, Navigator::STUCK_US / SCAN_US, scans);
    play.assertState(NavigationState::WAITING);
}

// A walk slows down to its end and settles there for a second.
void test_a_walk_that_settles_at_its_end_is_no_bump() {
    Play play;
    play.way = {{0, 1}};
    play.go({0, 1});
    play.motion = GoalState::RUNNING;
    for (play.robot.y = 0; play.robot.y < 0.94f; play.robot.y += 0.02f) play.look();
    for (int scan = 0; scan < 30; scan++) TEST_ASSERT_FALSE(play.look().cancel);
}

void test_a_lost_place_stops_the_walk_until_it_is_found() {
    Play play;
    play.way = {{0, 3}};
    play.go({0, 3});
    play.motion = GoalState::RUNNING;
    play.look();
    play.placeKnown = false;
    TEST_ASSERT_TRUE(play.look().cancel);
    play.motion = GoalState::CANCELLED;
    play.nowUs += 5000000;
    TEST_ASSERT_FALSE(play.look().start.has_value());
    play.assertState(NavigationState::WAITING);
    play.placeKnown = true;
    TEST_ASSERT_TRUE(play.look().start.has_value());
}

void test_a_walk_off_its_line_is_planned_again() {
    Play play;
    play.way = {{0, 3}};
    play.go({0, 3});
    play.motion = GoalState::RUNNING;
    play.robot = {0.05f, 0.5f, 0};
    TEST_ASSERT_FALSE(play.look().cancel);
    play.robot = {0.12f, 0.6f, 0};
    TEST_ASSERT_TRUE(play.look().cancel);
}

void test_a_stick_or_a_mode_change_ends_the_journey() {
    Play play;
    play.way = {{0, 3}};
    play.go({0, 3});
    play.motion = GoalState::RUNNING;
    play.look();
    play.motion = GoalState::CANCELLED;
    play.look();
    play.assertState(NavigationState::TAKEN_OVER);
    TEST_ASSERT_FALSE(play.look().start.has_value());
}

void test_without_a_way_it_keeps_looking_and_then_gives_up() {
    Play play;
    play.result = PlanResult::NO_WAY;
    play.go({0, 3});
    int looks = 0;
    for (; looks < 1000 && play.navigator.active(); looks++) TEST_ASSERT_FALSE(play.look().start.has_value());
    play.assertState(NavigationState::FAILED);
    TEST_ASSERT_INT_WITHIN(25, Navigator::GIVE_UP_US / SCAN_US, looks);
    TEST_ASSERT_INT_WITHIN(3, Navigator::GIVE_UP_US / Navigator::RETRY_US, play.plans);
}

void test_a_new_goal_and_a_stop_end_the_move_under_way() {
    Play play;
    play.way = {{0, 3}};
    play.go({0, 3});
    play.motion = GoalState::RUNNING;
    play.look();
    play.navigator.goTo({1, 0}, play.nowUs);
    TEST_ASSERT_TRUE(play.look().cancel);
    play.motion = GoalState::CANCELLED;
    TEST_ASSERT_TRUE(play.look().start.has_value());
    play.motion = GoalState::RUNNING;
    play.look();
    play.navigator.stop();
    TEST_ASSERT_TRUE(play.look().cancel);
    play.assertState(NavigationState::IDLE);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_it_turns_to_the_way_and_walks_it_in_pieces);
    RUN_TEST(test_something_ahead_ends_the_walk_and_a_new_way_is_sought);
    RUN_TEST(test_what_lies_past_the_walks_end_does_not_stop_it);
    RUN_TEST(test_a_walk_that_gets_nowhere_ends_as_a_bump);
    RUN_TEST(test_a_walk_that_settles_at_its_end_is_no_bump);
    RUN_TEST(test_a_lost_place_stops_the_walk_until_it_is_found);
    RUN_TEST(test_a_walk_off_its_line_is_planned_again);
    RUN_TEST(test_a_stick_or_a_mode_change_ends_the_journey);
    RUN_TEST(test_without_a_way_it_keeps_looking_and_then_gives_up);
    RUN_TEST(test_a_new_goal_and_a_stop_end_the_move_under_way);
    return UNITY_END();
}
