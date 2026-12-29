// Host tests of the navigator's moves, on a motion the test plays: what it asks for, and when it stops.

#include <unity.h>
#include <cmath>
#include <vector>
#include <mapping/navigator.h>

using namespace mapping;

namespace {

constexpr float DEG = PI / 180;
constexpr int64_t SCAN_US = 100000;
constexpr float WALKING_SPEED = 0.6f;

/** The robot and its motion, moved by the test. */
struct Play {
    Navigator navigator {Footprint {}, WALKING_SPEED};
    Pose robot;
    GoalState motion = GoalState::IDLE;
    bool placeKnown = true;
    PlanResult result = PlanResult::FOUND;
    std::vector<Point> way; // the corners after the robot
    FloorAhead floor, behind;
    int plans = 0;
    int64_t nowUs = 0;

    MotionRequest look() {
        nowUs += SCAN_US;
        return navigator.update(
            nowUs, robot, placeKnown, motion,
            [this](const Point&, Path& path) {
                plans++;
                path.count = 0;
                path.corners[path.count++] = {robot.x, robot.y};
                for (const Point& p : way) path.corners[path.count++] = p;
                return result;
            },
            [this](float metres) { return metres < 0 ? behind : floor; });
    }
    MotionRequest go(Point goal) {
        navigator.goTo(goal, nowUs);
        return look();
    }
    /** Walks so far and stops for something on the ground, with no floor seen ahead. */
    void stopAfter(float walked) {
        way = {{0, 3}};
        go({0, 3});
        motion = GoalState::RUNNING;
        look();
        robot.y = walked;
        look();
        navigator.avoidGround(nowUs);
        motion = GoalState::CANCELLED;
        nowUs += Navigator::REST_US;
        floor.clear = 0;
    }
    void assertState(NavigationState expected) const { TEST_ASSERT_EQUAL(int(expected), int(navigator.state())); }
    void assertEnded(JourneyEnd why) const {
        assertState(NavigationState::ENDED);
        TEST_ASSERT_EQUAL(int(why), int(navigator.ended()));
    }
};

} // namespace

void setUp() {}
void tearDown() {}

void test_it_turns_to_the_way_at_full_speed_and_walks_it_in_pieces_at_its_own() {
    Play play;
    play.way = {{2.5f, 0}}; // at its right
    MotionRequest request = play.go({2.5f, 0});
    TEST_ASSERT_TRUE(request.start.has_value());
    TEST_ASSERT_EQUAL(int(GoalKind::TURN), int(request.start->kind));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -90 * DEG, request.start->angle); // clockwise
    TEST_ASSERT_EQUAL_FLOAT(1, request.start->speed);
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
        TEST_ASSERT_EQUAL_FLOAT(WALKING_SPEED, request.start->speed);
        play.motion = GoalState::RUNNING;
        play.look();
        play.robot.x += expected;
        play.motion = GoalState::REACHED;
        play.look();
    }
    play.look();
    play.assertEnded(JourneyEnd::REACHED);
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

// Its feet sweep a circle as it turns, so it first goes back from what the ground sensor showed, no farther than it
// came.
void test_before_a_thing_on_the_ground_it_backs_off_over_the_floor_it_came_by() {
    for (const float came : {0.60f, 0.08f, 0.0f}) {
        Play play;
        play.way = {{0, 3}};
        play.go({0, 3});
        play.motion = GoalState::RUNNING;
        play.look();
        play.robot.y = came;
        play.look();
        TEST_ASSERT_TRUE(play.navigator.avoidGround(play.nowUs).cancel);
        play.motion = GoalState::CANCELLED;
        play.nowUs += Navigator::REST_US;
        const int plans = play.plans;
        MotionRequest request = play.look();
        TEST_ASSERT_TRUE(request.start.has_value());
        if (came > 0) {
            TEST_ASSERT_EQUAL(plans, play.plans);
            TEST_ASSERT_EQUAL(int(GoalKind::FORWARD), int(request.start->kind));
            TEST_ASSERT_FLOAT_WITHIN(1e-4f, -std::min(came, Navigator::BACK_OFF_M), request.start->distance);
            play.motion = GoalState::RUNNING;
            play.look();
            // Now what comes up from behind counts, and what lies ahead does not.
            Scan scan;
            while (scan.count < 3) scan.points[scan.count++] = {.at = {0, 0.24f}, .solid = true};
            TEST_ASSERT_FALSE(play.navigator.hazard(scan));
            TEST_ASSERT_FALSE(play.navigator.inGroundStrip({0, 0.24f}));
            for (size_t i = 0; i < scan.count; i++) scan.points[i].at.y = -0.24f;
            TEST_ASSERT_TRUE(play.navigator.hazard(scan));
            play.robot.y += request.start->distance;
            play.motion = GoalState::REACHED;
            play.look();
            request = play.look();
        }
        TEST_ASSERT_EQUAL(plans + 1, play.plans);
        TEST_ASSERT_TRUE(request.start.has_value());
        TEST_ASSERT_GREATER_THAN_FLOAT(0, request.start->distance);
        TEST_ASSERT_EQUAL(1, play.navigator.newWays());
    }
}

// The walk ends 0.10 m on, before the wall the scan shows.
void test_what_lies_past_the_walks_end_does_not_stop_it() {
    Play play;
    play.way = {{0, 0.10f}};
    play.go({0, 0.10f});
    play.motion = GoalState::RUNNING;
    play.robot.y = 0.09f;
    play.look();
    const auto shown = [&](float y) {
        Scan scan;
        while (scan.count < 3) scan.points[scan.count++] = {.at = {0, y}, .solid = true};
        const auto ground = [y](const Point& p) { return std::fabs(p.y - y) < 0.013f; };
        TEST_ASSERT_EQUAL(play.navigator.hazard(scan), play.navigator.groundHazard(ground));
        return play.navigator.hazard(scan);
    };
    TEST_ASSERT_TRUE(shown(0.22f));
    TEST_ASSERT_FALSE(shown(0.25f));
}

void test_a_walk_that_gets_nowhere_ends_as_a_bump_and_goes_back_the_way_it_came() {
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
    play.motion = GoalState::CANCELLED;
    play.floor.crowded = true; // by what it walked into
    for (int scan = 0; scan < 20 && !request.start; scan++) request = play.look();
    TEST_ASSERT_TRUE(request.start.has_value());
    TEST_ASSERT_EQUAL(int(GoalKind::FORWARD), int(request.start->kind));
    TEST_ASSERT_EQUAL_FLOAT(-Navigator::BACK_OFF_M, request.start->distance);
}

// By the odometry it has walked all of it, before it was held for long.
void test_a_walk_that_falls_far_short_ends_as_a_bump() {
    struct Walk {
        float length, walked;
        bool bump;
    };
    for (const GoalState over : {GoalState::REACHED, GoalState::SETTLING})
        for (const Walk& walk :
             {Walk {0.3f, 0.1f, true}, Walk {0.3f, 0.27f, false}, Walk {1, 0.7f, true}, Walk {1, 0.9f, false}}) {
            Play play;
            play.way = {{0, 3}};
            play.floor.clear = walk.length;
            play.go({0, 3});
            play.motion = GoalState::RUNNING;
            play.look();
            play.robot.y = walk.walked;
            TEST_ASSERT_FALSE(play.look().bumped);
            play.motion = over;
            MotionRequest next; // the next walk begins on the same scan
            while (play.navigator.state() == NavigationState::WALKING && !next.start) next = play.look();
            TEST_ASSERT_EQUAL(walk.bump, next.bumped);
        }
}

void test_a_long_settling_before_the_walk_is_no_bump() {
    Play play;
    play.way = {{0, 3}};
    play.go({0, 3});
    play.motion = GoalState::SETTLING;
    for (int scan = 0; scan < 2 * Navigator::STUCK_US / SCAN_US; scan++) TEST_ASSERT_FALSE(play.look().cancel);
    play.motion = GoalState::RUNNING;
    int scans = 0;
    while (!play.look().cancel && scans < 30) scans++;
    TEST_ASSERT_INT_WITHIN(2, Navigator::STUCK_US / SCAN_US, scans);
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

void test_the_next_move_starts_while_the_last_of_the_stop_fades_out() {
    Play play;
    play.way = {{2.5f, 0}};
    play.go({2.5f, 0});
    const auto run = [&] {
        play.motion = GoalState::SETTLING; // of the move before, and then of its own start
        for (int scan = 0; scan < 10; scan++) TEST_ASSERT_FALSE(play.look().start.has_value());
        play.motion = GoalState::RUNNING;
        TEST_ASSERT_FALSE(play.look().start.has_value());
    };
    run();
    play.robot.yaw = -90 * DEG;
    for (const float expected : {1.0f, 1.0f, 0.5f}) {
        play.motion = GoalState::SETTLING;
        for (int64_t us = SCAN_US; us < Navigator::FADED_US; us += SCAN_US)
            TEST_ASSERT_FALSE(play.look().start.has_value());
        const MotionRequest request = play.look();
        TEST_ASSERT_TRUE(request.start.has_value());
        TEST_ASSERT_FLOAT_WITHIN(1e-3f, expected, request.start->distance);
        run();
        play.robot.x += expected;
    }
    // At the goal it judges its place at rest.
    play.motion = GoalState::SETTLING;
    for (int scan = 0; scan < 30; scan++) play.look();
    play.assertState(NavigationState::WALKING);
    play.motion = GoalState::REACHED;
    play.look();
    play.look();
    play.assertEnded(JourneyEnd::REACHED);
}

void test_a_lost_place_ends_the_journey() {
    Play play;
    play.way = {{0, 3}};
    play.go({0, 3});
    play.motion = GoalState::RUNNING;
    play.look();
    play.placeKnown = false;
    TEST_ASSERT_TRUE(play.look().cancel);
    play.assertEnded(JourneyEnd::PLACE_LOST);
    play.motion = GoalState::CANCELLED;
    play.placeKnown = true;
    for (int scan = 0; scan < 100; scan++) TEST_ASSERT_FALSE(play.look().start.has_value());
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

// The next look says what the last turn showed.
void test_before_floor_it_has_not_seen_it_looks_to_both_sides_and_walks_as_far_as_it_then_sees() {
    Play play;
    play.way = {{0, 3}};
    play.floor = {.clear = 0.05f, .left = 50 * DEG, .right = 42 * DEG};
    MotionRequest request = play.go({0, 3});
    for (const float expected : {-30.0f, 68.0f, -38.0f}) { // to the side with less to see, to the other, and back
        TEST_ASSERT_TRUE(request.start.has_value());
        TEST_ASSERT_EQUAL(int(GoalKind::TURN), int(request.start->kind));
        TEST_ASSERT_FLOAT_WITHIN(1e-3f, expected * DEG, request.start->angle);
        play.assertState(NavigationState::TURNING);
        play.robot.yaw += request.start->angle;
        play.motion = GoalState::REACHED;
        play.floor = {.clear = 0.35f, .left = 40 * DEG, .right = 0};
        play.look();
        request = play.look();
    }
    TEST_ASSERT_EQUAL(int(GoalKind::FORWARD), int(request.start->kind));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.35f, request.start->distance);
    TEST_ASSERT_EQUAL(0, play.navigator.newWays());
}

void test_a_turn_ends_for_someone_who_steps_up_and_waits_until_they_are_gone() {
    constexpr float REACH = Footprint {}.turning;
    Play play;
    play.way = {{2.5f, 0}};
    static Scan scan;
    scan.count = 40;
    const auto stands = [&](Point at) {
        for (size_t i = 0; i < scan.count; i++) scan.points[i] = {.at = {at.x, at.y + 0.001f * i}, .solid = true};
    };
    TEST_ASSERT_EQUAL(int(GoalKind::TURN), int(play.go({2.5f, 0}).start->kind));
    play.motion = GoalState::RUNNING;
    play.look();
    stands({-REACH - 0.05f, 0});
    TEST_ASSERT_FALSE(play.navigator.hazard(scan));
    stands({-REACH, 0});
    TEST_ASSERT_TRUE(play.navigator.hazard(scan));
    TEST_ASSERT_TRUE(play.navigator.avoid(play.nowUs).cancel);
    play.motion = GoalState::CANCELLED;
    play.floor.crowded = true;
    for (int64_t t = 0; t < Navigator::GIVE_UP_US / 2; t += SCAN_US) TEST_ASSERT_FALSE(play.look().start.has_value());
    play.floor.crowded = false;
    MotionRequest request;
    for (int64_t t = 0; t <= Navigator::RETRY_US && !request.start; t += SCAN_US) request = play.look();
    TEST_ASSERT_EQUAL(int(GoalKind::TURN), int(request.start->kind));

    play.navigator.avoid(play.nowUs);
    play.floor.crowded = true;
    for (int64_t t = 0; t < Navigator::GIVE_UP_US + 2 * Navigator::RETRY_US; t += SCAN_US)
        TEST_ASSERT_FALSE(play.look().start.has_value());
    play.assertEnded(JourneyEnd::NO_WAY);
}

void test_past_someone_too_near_it_steps_ahead_before_it_turns() {
    constexpr float REACH = Footprint {}.turning;
    Play play;
    play.way = {{2.5f, 0}};
    static Scan scan;
    scan.count = 80;
    const auto stand = [&](Point one, Point other) {
        for (size_t i = 0; i < scan.count; i++)
            scan.points[i] = {.at = {(i % 2 ? one : other).x + 0.0005f * i, (i % 2 ? one : other).y}, .solid = true};
    };
    const Point behind {-0.1f, -REACH + 0.05f};
    stand(behind, {0, 1});
    TEST_ASSERT_TRUE(play.navigator.crowded(scan));
    TEST_ASSERT_EQUAL_FLOAT(Navigator::STEP_AWAY_M, play.navigator.stepAway(scan));
    stand(behind, {0, 0.40f}); // no room to step into
    TEST_ASSERT_EQUAL_FLOAT(0, play.navigator.stepAway(scan));
    stand(behind, {-Footprint {}.halfWidth - 0.08f, 0.05f}); // its feet pass another at its side
    TEST_ASSERT_EQUAL_FLOAT(Navigator::STEP_AWAY_M, play.navigator.stepAway(scan));
    stand(behind, {0.1f, 0.2f}); // but none before its feet
    TEST_ASSERT_EQUAL_FLOAT(0, play.navigator.stepAway(scan));

    play.floor = {.clear = 0.12f, .crowded = true, .away = Navigator::STEP_AWAY_M};
    MotionRequest request = play.go({2.5f, 0});
    TEST_ASSERT_EQUAL(int(GoalKind::FORWARD), int(request.start->kind));
    TEST_ASSERT_EQUAL_FLOAT(0.12f, request.start->distance); // on floor seen
    play.robot.y += 0.12f;
    play.motion = GoalState::REACHED;
    play.floor = {};
    play.look();
    TEST_ASSERT_EQUAL(int(GoalKind::TURN), int(play.look().start->kind));
}

void test_from_what_stands_before_it_it_goes_back_no_farther_than_it_came() {
    static Scan scan;
    scan.count = 40;
    const auto stand = [&](Point one, Point other) {
        for (size_t i = 0; i < scan.count; i++) scan.points[i] = {.at = i % 2 ? one : other, .solid = true};
    };
    const Point besideFront {Footprint {}.turning * 0.8f, 0.1f};
    for (const float came : {0.10f, 0.50f}) {
        Play play;
        play.way = {{0, 3}};
        play.go({0, 3});
        play.motion = GoalState::RUNNING;
        play.look();
        play.robot.y += came;
        play.look();
        play.navigator.avoid(play.nowUs);
        play.motion = GoalState::CANCELLED;
        stand(besideFront, {0, 1});
        const float back = std::min(came, Navigator::STEP_AWAY_M);
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, -back, play.navigator.stepAway(scan));
        stand(besideFront, {0, -0.4f}); // someone behind it, and no room ahead
        TEST_ASSERT_EQUAL_FLOAT(0, play.navigator.stepAway(scan));
        stand({Footprint {}.halfWidth + Navigator::SIDE_MARGIN_M + 0.001f, -0.05f},
              {0, 1}); // not back towards someone behind its middle
        TEST_ASSERT_EQUAL_FLOAT(Navigator::STEP_AWAY_M, play.navigator.stepAway(scan));

        play.way = {{2.5f, play.robot.y}};
        play.floor = {.crowded = true, .away = -back};
        MotionRequest request;
        for (int i = 0; i < 20 && !request.start; i++) request = play.look();
        TEST_ASSERT_EQUAL(int(GoalKind::FORWARD), int(request.start->kind));
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, -back, request.start->distance);
        play.motion = GoalState::RUNNING;
        play.look();
        play.robot.y -= back;
        play.look();
        play.motion = GoalState::REACHED;
        play.look();
        stand(besideFront, {0, 1});
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, came > 0.3f ? -back : 0, play.navigator.stepAway(scan));
        play.floor = {};
        MotionRequest turn;
        for (int i = 0; i < 20 && !turn.start; i++) turn = play.look();
        TEST_ASSERT_EQUAL(int(GoalKind::TURN), int(turn.start->kind));
        stand(besideFront, {0, 1}); // it faces elsewhere now, and does not know what lies behind it
        TEST_ASSERT_EQUAL_FLOAT(0, play.navigator.stepAway(scan));
    }
}

void test_someone_beside_it_does_not_keep_it_from_walking_straight_on() {
    Play play;
    play.way = {{0, 3}};
    play.floor.crowded = true;
    TEST_ASSERT_EQUAL(int(GoalKind::FORWARD), int(play.go({0, 3}).start->kind));
}

void test_a_look_cut_short_starts_again() {
    for (const bool inItsFirstHalf : {true, false}) {
        Play play;
        play.way = {{0, 3}};
        play.floor = {.clear = 0.05f, .left = 50 * DEG, .right = 42 * DEG};
        play.go({0, 3});
        if (inItsFirstHalf) {
            play.navigator.avoid(play.nowUs);
        } else {
            play.motion = GoalState::REACHED;
            play.floor.crowded = true;
            for (int i = 0; i < 3; i++) TEST_ASSERT_FALSE(play.look().start.has_value());
            play.floor.crowded = false;
        }
        play.motion = GoalState::CANCELLED;
        for (const float expected : {-30.0f, 68.0f}) {
            MotionRequest request;
            for (int i = 0; i < 30 && !request.start; i++) request = play.look();
            TEST_ASSERT_TRUE(request.start.has_value());
            TEST_ASSERT_FLOAT_WITHIN(1e-3f, expected * DEG, request.start->angle);
            play.motion = GoalState::REACHED;
        }
    }
}

void test_floor_that_no_look_shows_is_said_to_be_unseen_and_not_walked_on_for_ever() {
    Play play;
    play.way = {{0, 3}};
    play.floor = {.clear = 0, .left = 30 * DEG, .right = 5 * DEG};
    play.navigator.goTo({0, 3}, 0);
    int unseen = 0;
    for (int i = 0; i < 2000 && play.navigator.active(); i++) {
        const MotionRequest request = play.look();
        unseen += request.unseen;
        if (request.start) {
            TEST_ASSERT_EQUAL(int(GoalKind::TURN), int(request.start->kind));
            play.robot.yaw += request.start->angle;
            play.motion = GoalState::REACHED;
        }
    }
    play.assertEnded(JourneyEnd::TOO_MANY_WAYS);
    TEST_ASSERT_EQUAL(Navigator::MOST_NEW_WAYS + 1, unseen);
}

// Its feet touch something as it turns, which moves it on; it would look round there for ever.
void test_moved_by_its_looks_it_is_still_at_the_same_place() {
    Play play;
    play.way = {{0, 3}};
    play.floor = {.clear = 0, .left = 50 * DEG, .right = 50 * DEG};
    MotionRequest request = play.go({0, 3});
    int turns = 0;
    for (; !request.unseen && turns < 20; request = play.look()) {
        if (!request.start) continue;
        turns++;
        play.robot.x += turns % 2 ? 0.06f : -0.06f;
        play.motion = GoalState::REACHED;
    }
    TEST_ASSERT_EQUAL(2 * Navigator::MOST_LOOKS, turns);
}

void test_with_the_edge_of_the_floor_within_its_feet_it_does_not_turn() {
    Play play;
    play.floor.edge = true;
    play.behind.clear = 0;
    play.way = {{0, 1}};
    TEST_ASSERT_EQUAL(int(GoalKind::FORWARD), int(play.go({0, 1}).start->kind)); // straight on it may
    play.floor.clear = 0;
    play.floor.left = 50 * DEG;
    TEST_ASSERT_FALSE(play.go({0, 1}).start.has_value()); // but not look round
    play.floor.clear = 1;
    play.way = {{0, -1}};
    TEST_ASSERT_FALSE(play.go({0, -1}).start.has_value());
    for (int i = 0; i < 400; i++) TEST_ASSERT_FALSE(play.look().start.has_value());
    play.assertEnded(JourneyEnd::NO_WAY);
}

void test_from_an_edge_it_goes_straight_back_over_floor_it_knows_and_turns_there() {
    Play play;
    play.floor.edge = true;
    play.behind.clear = 0.09f;
    play.way = {{0, -1}};
    MotionRequest request = play.go({0, -1});
    TEST_ASSERT_TRUE(request.start.has_value());
    TEST_ASSERT_EQUAL(int(GoalKind::FORWARD), int(request.start->kind));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -0.09f, request.start->distance);
    play.robot.y -= 0.09f;
    play.motion = GoalState::REACHED;
    play.floor.edge = false;
    play.look();
    request = play.look();
    TEST_ASSERT_TRUE(request.start.has_value());
    TEST_ASSERT_EQUAL(int(GoalKind::TURN), int(request.start->kind));
}

// The floor it has seen may be forgotten as it pushes against something, but it has just come over it.
void test_it_goes_back_the_way_it_came_as_far_as_nothing_is_recorded_there() {
    for (const float open : {1.0f, 0.08f, 0.0f}) {
        Play play;
        play.stopAfter(0.6f);
        play.behind = {.clear = 0, .open = open};
        const MotionRequest request = play.look();
        const bool goesBack = request.start && request.start->kind == GoalKind::FORWARD;
        TEST_ASSERT_EQUAL(open > 0, goesBack);
        if (goesBack) TEST_ASSERT_FLOAT_WITHIN(1e-4f, -std::min(open, Navigator::BACK_OFF_M), request.start->distance);
    }
}

void test_only_the_way_back_needs_no_seen_floor() {
    Play play;
    play.stopAfter(0.6f);
    const auto stopsUnseen = [&](float by) {
        const auto unseen = [](const Point&) { return false; };
        play.motion = GoalState::RUNNING;
        play.look();
        const bool atOnce = play.navigator.leavesFloor(play.robot, unseen);
        play.robot.y += by;
        return atOnce || play.navigator.leavesFloor(play.robot, unseen);
    };
    TEST_ASSERT_EQUAL_FLOAT(-Navigator::BACK_OFF_M, play.look().start->distance);
    TEST_ASSERT_FALSE(stopsUnseen(-0.1f));
    play.robot.y = 0.6f - Navigator::BACK_OFF_M;
    play.motion = GoalState::REACHED;
    play.look();
    play.floor.clear = 1;
    TEST_ASSERT_EQUAL_FLOAT(1, play.look().start->distance);
    TEST_ASSERT_TRUE(stopsUnseen(0.1f));
}

void test_moved_as_it_waits_it_goes_back_no_farther_than_where_its_walk_began() {
    struct Moved {
        Pose to;
        float back;
    };
    for (const auto& [to, back] :
         {Moved {{0, 0.12f, 0}, 0.12f}, Moved {{0, 0.05f, 0}, 0.05f}, Moved {{0, -0.05f, 0}, 0},
          Moved {{0.12f, 0.12f, 0}, 0}, Moved {{0, 0.12f, 60 * DEG}, 0}}) {
        Play play;
        play.stopAfter(0.12f);
        play.robot = to;
        play.behind.clear = 0;
        const MotionRequest request = play.look();
        const bool goesBack = request.start && request.start->kind == GoalKind::FORWARD;
        TEST_ASSERT_EQUAL(back > 0, goesBack);
        if (goesBack) TEST_ASSERT_FLOAT_WITHIN(1e-4f, -back, request.start->distance);
    }
}

// The first half of the look showed the edge of the floor within its feet's reach: it does not turn there again.
void test_the_second_half_of_a_look_is_not_begun_over_an_edge() {
    Play play;
    play.way = {{0, 3}};
    play.floor.clear = 0;
    play.floor.left = 0.8f, play.floor.right = 0.9f;
    TEST_ASSERT_EQUAL(int(GoalKind::TURN), int(play.go({0, 3}).start->kind));
    play.motion = GoalState::RUNNING;
    play.look();
    play.motion = GoalState::REACHED;
    play.look();
    play.floor.edge = true;
    play.behind.clear = 0.1f;
    const MotionRequest request = play.look();
    TEST_ASSERT_TRUE(request.start.has_value());
    TEST_ASSERT_EQUAL(int(GoalKind::FORWARD), int(request.start->kind));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -0.1f, request.start->distance);
}

void test_on_floor_seen_it_keeps_closer_to_its_line() {
    Play play;
    play.way = {{0, 3}};
    play.floor.aside = 0.04f;
    play.go({0, 3});
    play.motion = GoalState::RUNNING;
    play.robot = {0.03f, 0.5f, 0};
    TEST_ASSERT_FALSE(play.look().cancel);
    play.robot.x = 0.05f;
    TEST_ASSERT_TRUE(play.look().cancel);
}

void test_a_move_ended_by_another_ends_the_journey() {
    Play play;
    play.way = {{0, 3}};
    play.go({0, 3});
    play.motion = GoalState::RUNNING;
    play.look();
    play.motion = GoalState::CANCELLED;
    play.look();
    play.assertEnded(JourneyEnd::REFUSED);
    TEST_ASSERT_FALSE(play.look().start.has_value());
}

void test_a_goal_no_way_leads_to_is_given_up_at_once() {
    Play play;
    play.result = PlanResult::NO_WAY;
    TEST_ASSERT_FALSE(play.go({0, 3}).start.has_value());
    play.assertEnded(JourneyEnd::NO_WAY);
    play.result = PlanResult::GOAL_CLOSED;
    play.go({0, 3});
    play.assertEnded(JourneyEnd::GOAL_CLOSED);
}

// Someone stands in the door the robot was on its way to.
void test_a_way_that_closes_is_waited_for_and_then_given_up() {
    Play play;
    play.way = {{0, 3}};
    play.go({0, 3});
    play.result = PlanResult::NO_WAY;
    play.navigator.avoid(play.nowUs);
    play.plans = 0;
    int looks = 0;
    for (; looks < 1000 && play.navigator.active(); looks++) TEST_ASSERT_FALSE(play.look().start.has_value());
    play.assertEnded(JourneyEnd::NO_WAY);
    TEST_ASSERT_INT_WITHIN(25, Navigator::GIVE_UP_US / SCAN_US, looks);
    TEST_ASSERT_INT_WITHIN(3, Navigator::GIVE_UP_US / Navigator::RETRY_US, play.plans);
}

// Glass: each walk ends at it, and no way brings the goal nearer for good.
void test_after_too_many_new_ways_the_goal_is_given_up() {
    Play play;
    play.way = {{0, 3}};
    play.navigator.goTo({0, 3}, play.nowUs);
    int walks = 0;
    while (play.navigator.active() && walks < 100) {
        play.motion = GoalState::REACHED;
        play.nowUs += Navigator::REST_US;
        if (!play.look().start) continue;
        walks++;
        play.motion = GoalState::RUNNING;
        play.look();
        play.navigator.avoid(play.nowUs);
    }
    play.assertEnded(JourneyEnd::TOO_MANY_WAYS);
    TEST_ASSERT_EQUAL(Navigator::MOST_NEW_WAYS + 1, walks);
}

// To and fro between two ways, each as long as what is left, with no walk stopped by anything.
void test_moves_that_bring_the_goal_no_nearer_count_as_new_ways() {
    Play play;
    play.navigator.goTo({0, 3}, play.nowUs);
    int moves = 0;
    while (play.navigator.active() && moves < 1000) {
        play.robot.y = moves % 2 ? 0.5f : -0.5f;
        play.way = {{play.robot.y, 3}};
        play.motion = GoalState::REACHED;
        play.nowUs += Navigator::START_US;
        moves += play.look().start.has_value();
    }
    play.assertEnded(JourneyEnd::TOO_MANY_WAYS);
}

void test_a_long_way_without_a_stop_counts_none() {
    Play play;
    play.way = {{0, 30}};
    MotionRequest request = play.go({0, 30});
    for (int moves = 0; moves < 40 && play.navigator.active(); moves++) {
        if (request.start) play.robot.y += request.start->distance;
        play.motion = GoalState::REACHED;
        play.nowUs += Navigator::START_US;
        play.look();
        request = play.look();
    }
    play.assertEnded(JourneyEnd::REACHED);
    TEST_ASSERT_EQUAL(0, play.navigator.newWays());
}

void test_a_stopped_journey_says_why_and_a_new_goal_starts_afresh() {
    Play play;
    play.way = {{0, 3}};
    play.go({0, 3});
    play.navigator.avoid(play.nowUs);
    play.nowUs += Navigator::REST_US;
    play.look();
    TEST_ASSERT_EQUAL(1, play.navigator.newWays());
    play.navigator.stop(JourneyEnd::LINK_LOST);
    play.assertEnded(JourneyEnd::LINK_LOST);
    play.navigator.stop(JourneyEnd::STOPPED); // over already
    play.assertEnded(JourneyEnd::LINK_LOST);
    TEST_ASSERT_TRUE(play.go({0, 3}).start.has_value());
    TEST_ASSERT_EQUAL(int(JourneyEnd::NONE), int(play.navigator.ended()));
    TEST_ASSERT_EQUAL(0, play.navigator.newWays());
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_it_turns_to_the_way_at_full_speed_and_walks_it_in_pieces_at_its_own);
    RUN_TEST(test_something_ahead_ends_the_walk_and_a_new_way_is_sought);
    RUN_TEST(test_before_a_thing_on_the_ground_it_backs_off_over_the_floor_it_came_by);
    RUN_TEST(test_what_lies_past_the_walks_end_does_not_stop_it);
    RUN_TEST(test_a_walk_that_gets_nowhere_ends_as_a_bump_and_goes_back_the_way_it_came);
    RUN_TEST(test_a_walk_that_falls_far_short_ends_as_a_bump);
    RUN_TEST(test_a_long_settling_before_the_walk_is_no_bump);
    RUN_TEST(test_a_walk_that_settles_at_its_end_is_no_bump);
    RUN_TEST(test_the_next_move_starts_while_the_last_of_the_stop_fades_out);
    RUN_TEST(test_a_lost_place_ends_the_journey);
    RUN_TEST(test_a_walk_off_its_line_is_planned_again);
    RUN_TEST(test_before_floor_it_has_not_seen_it_looks_to_both_sides_and_walks_as_far_as_it_then_sees);
    RUN_TEST(test_a_turn_ends_for_someone_who_steps_up_and_waits_until_they_are_gone);
    RUN_TEST(test_past_someone_too_near_it_steps_ahead_before_it_turns);
    RUN_TEST(test_from_what_stands_before_it_it_goes_back_no_farther_than_it_came);
    RUN_TEST(test_someone_beside_it_does_not_keep_it_from_walking_straight_on);
    RUN_TEST(test_a_look_cut_short_starts_again);
    RUN_TEST(test_floor_that_no_look_shows_is_said_to_be_unseen_and_not_walked_on_for_ever);
    RUN_TEST(test_moved_by_its_looks_it_is_still_at_the_same_place);
    RUN_TEST(test_with_the_edge_of_the_floor_within_its_feet_it_does_not_turn);
    RUN_TEST(test_from_an_edge_it_goes_straight_back_over_floor_it_knows_and_turns_there);
    RUN_TEST(test_it_goes_back_the_way_it_came_as_far_as_nothing_is_recorded_there);
    RUN_TEST(test_only_the_way_back_needs_no_seen_floor);
    RUN_TEST(test_moved_as_it_waits_it_goes_back_no_farther_than_where_its_walk_began);
    RUN_TEST(test_the_second_half_of_a_look_is_not_begun_over_an_edge);
    RUN_TEST(test_on_floor_seen_it_keeps_closer_to_its_line);
    RUN_TEST(test_a_move_ended_by_another_ends_the_journey);
    RUN_TEST(test_a_goal_no_way_leads_to_is_given_up_at_once);
    RUN_TEST(test_a_way_that_closes_is_waited_for_and_then_given_up);
    RUN_TEST(test_after_too_many_new_ways_the_goal_is_given_up);
    RUN_TEST(test_moves_that_bring_the_goal_no_nearer_count_as_new_ways);
    RUN_TEST(test_a_long_way_without_a_stop_counts_none);
    RUN_TEST(test_a_stopped_journey_says_why_and_a_new_goal_starts_afresh);
    return UNITY_END();
}
