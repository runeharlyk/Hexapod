// The native env compiles only the test directory, so the host sources are pulled in here.
#include <filesystem_host.cpp>
// Host tests of how the new robot stands up from limp servos (stand_up.h), on the firmware's own motion
// (firmware/host/virtual_robot.h).

#define HEXAPOD_BOARD MAIN_BOARD
#define ANIMATION_DIRECTORY "animations/fixtures"
#define USE_POLICY 1
#define USE_MPU6050 1

#include <unity.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <leg_clearance.h>
#include <virtual_robot.h>

namespace {

constexpr float HIPS_AT_REST = 25.2f, HIPS_STANDING = 67.1f; // above the floor, mm
constexpr float STAND_FEMUR = 25, STAND_TIBIA = -115;
constexpr CommandMsg FORWARD = {0, 1, 0, 0, 0, 0, 0, 0};

std::unique_ptr<VirtualRobot> held;
VirtualRobot &freshRobot() {
    held.reset();
    held = std::make_unique<VirtualRobot>();
    return *held;
}

// The feet's balls above the floor of a robot whose hips are `hips` above it, and how far out they are from the hip.
struct Foot {
    float below, out;
};
Foot footOf(const float *leg) {
    constexpr float DEG = PI_F / 180;
    const float knee = (leg[1] + leg[2]) * DEG;
    return {-(85 * std::sin(leg[1] * DEG) + 95 * std::sin(knee)) + 8,
            85 * std::cos(leg[1] * DEG) + 95 * std::cos(knee)};
}
float hipsAboveFeet(const VirtualRobot &robot) { return footOf(robot.servoAngles()).below; }

struct Run {
    float largestStep = 0; // deg a tick, from the second tick servos were driven on
    float leastRoom = INFINITY;
    float beyondTravel = 0;
};
void tick(VirtualRobot &robot, Run &run) {
    const bool before = robot.servosDriven();
    float old[18];
    std::copy_n(robot.servoAngles(), 18, old);
    robot.tick();
    if (!before || !robot.servosDriven()) return;
    for (int j = 0; j < 18; ++j) {
        run.largestStep = std::max(run.largestStep, std::fabs(robot.servoAngles()[j] - old[j]));
        run.beyondTravel = std::max(run.beyondTravel, std::fabs(robot.servoAngles()[j] - robot.angles()[j]));
    }
    run.leastRoom = std::min(run.leastRoom, legClearance(robot.servoAngles()));
}
void tick(VirtualRobot &robot, Run &run, float seconds, const CommandMsg *stick = nullptr) {
    for (int t = 0; t < static_cast<int>(seconds * 200); ++t) {
        if (stick && t % 40 == 0) robot.command(*stick);
        tick(robot, run);
    }
}

void assertSmooth(const Run &run) {
    TEST_ASSERT_LESS_THAN_FLOAT(3.75f, run.largestStep); // what a servo turns in a tick
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0, run.beyondTravel);
    TEST_ASSERT_GREATER_OR_EQUAL_FLOAT(LEG_CLEARANCE_MM, run.leastRoom);
}
void assertStands(const VirtualRobot &robot) {
    for (int leg = 0; leg < 6; ++leg) {
        TEST_ASSERT_FLOAT_WITHIN(0.5f, 0, robot.servoAngles()[leg * 3]);
        TEST_ASSERT_FLOAT_WITHIN(0.5f, STAND_FEMUR, robot.servoAngles()[leg * 3 + 1]);
        TEST_ASSERT_FLOAT_WITHIN(0.5f, STAND_TIBIA, robot.servoAngles()[leg * 3 + 2]);
    }
}

// Every servo's first pulse by itself, no servo that has one moving on meanwhile: while the last one starts a leg's
// first two have long arrived. `most` is the time from the first to the last.
void assertSwitchedOnInTurn(VirtualRobot &robot, Run &run, float most) {
    uint32_t driven = robot.drivenServos();
    float first[18], since = 0, gap = INFINITY;
    int turns = 0;
    for (int t = 0; driven != ServoController::ALL_SERVOS && t < 2000; ++t) {
        std::copy_n(robot.servoAngles(), 18, first);
        tick(robot, run);
        const uint32_t now = robot.drivenServos(), started = now & ~driven;
        TEST_ASSERT_EQUAL_HEX32(driven, now & driven);
        TEST_ASSERT_TRUE((started & (started - 1)) == 0);
        since += 0.005f;
        if (started) {
            if (turns++) gap = std::min(gap, since);
            since = 0;
        }
        for (int j = 0; j < 18; ++j)
            if (driven & (1u << j)) TEST_ASSERT_FLOAT_WITHIN(0.01f, first[j], robot.servoAngles()[j]);
        driven = now;
        most -= 0.005f;
    }
    TEST_ASSERT_EQUAL_HEX32(ServoController::ALL_SERVOS, driven);
    TEST_ASSERT_GREATER_THAN_INT(5, turns);
    TEST_ASSERT_GREATER_OR_EQUAL_FLOAT(0.14f, gap);
    TEST_ASSERT_GREATER_THAN_FLOAT(0, most);
}

// The body never rises faster than its height may change in any other mode.
constexpr float LARGEST_LIFT_MM = 60 * 0.005f; // a tick

// From limp servos to the stand: one servo after another every foot spread above the floor first, then set down under
// the robot as it lies, then the rise over feet that stay where they are.
void assertRises(VirtualRobot &robot, bool stands = true) {
    Run run;
    if (!robot.drivenServos()) assertSwitchedOnInTurn(robot, run, 2.7f);
    while (!robot.servosDriven()) tick(robot, run);
    for (int leg = 0; leg < 6; ++leg) {
        TEST_ASSERT_LESS_THAN_FLOAT(HIPS_AT_REST - 5, footOf(robot.servoAngles() + leg * 3).below);
        for (int fold = 20; fold >= -155; --fold) { // wherever a limp knee lies
            const float limp[3] = {0, robot.servoAngles()[leg * 3 + 1], static_cast<float>(fold)};
            TEST_ASSERT_LESS_THAN_FLOAT(HIPS_AT_REST - 3, footOf(limp).below);
        }
    }
    float spread = 0, rise = 0, fastest = 0, largestLift = 0, out = 0;
    while (hipsAboveFeet(robot) < HIPS_AT_REST - 5 && spread < 5) {
        tick(robot, run);
        spread += 0.005f;
    }
    float hips = hipsAboveFeet(robot), speed = 0;
    while (hips < HIPS_STANDING - 0.5f && rise < 5) {
        tick(robot, run);
        rise += 0.005f;
        for (int leg = 0; leg < 6; ++leg) {
            const Foot foot = footOf(robot.servoAngles() + leg * 3);
            TEST_ASSERT_FLOAT_WITHIN(0.5f, hipsAboveFeet(robot), foot.below);
            if (foot.below < HIPS_AT_REST + 1) continue; // still being set down
            if (out == 0) out = foot.out;
            TEST_ASSERT_FLOAT_WITHIN(0.5f, out, foot.out);
        }
        const float lift = hipsAboveFeet(robot) - hips, now = lift / 0.005f;
        if (hips > HIPS_AT_REST + 1) largestLift = std::max(largestLift, lift);
        if (rise > 0.0075f) TEST_ASSERT_FLOAT_WITHIN(5, speed, now); // mm/s a tick, so 1 m/s^2
        speed = now;
        fastest = std::max(fastest, speed);
        hips = hipsAboveFeet(robot);
    }
    TEST_ASSERT_GREATER_OR_EQUAL_FLOAT(0.4f, spread); // the last knee's jump
    TEST_ASSERT_FLOAT_WITHIN(0.35f, 1.1f, rise);
    TEST_ASSERT_LESS_THAN_FLOAT(80, fastest); // mm/s, the feet's own way down included
    TEST_ASSERT_LESS_OR_EQUAL_FLOAT(LARGEST_LIFT_MM, largestLift);
    if (stands) {
        for (int t = 0; t < 200; ++t) {
            tick(robot, run);
            TEST_ASSERT_GREATER_THAN_FLOAT(HIPS_STANDING - 0.6f, hipsAboveFeet(robot));
        }
        assertStands(robot);
    }
    assertSmooth(run);
}

VirtualRobot &risingRobot(float seconds) {
    VirtualRobot &robot = freshRobot();
    Run run;
    robot.setMode(MOTION_STATE::STAND);
    tick(robot, run, seconds);
    return robot;
}

} // namespace

void setUp() {}
void tearDown() { held.reset(); }

void test_it_spreads_its_feet_and_rises_slowly_from_boot() {
    VirtualRobot &robot = freshRobot();
    robot.setMode(MOTION_STATE::STAND);
    assertRises(robot);
}

void test_it_rises_again_after_a_sit_down() {
    VirtualRobot &robot = risingRobot(5.5f);
    Run run;
    robot.sitDown();
    tick(robot, run, 4);
    TEST_ASSERT_FALSE(robot.servosAwake());
    robot.setMode(MOTION_STATE::STAND);
    assertRises(robot);
}

void test_a_stop_in_mid_rise_starts_over_from_the_floor() {
    for (const float at : {0.1f, 0.4f, 1.7f, 2.7f, 3.3f, 4.1f, 4.5f}) {
        VirtualRobot &robot = risingRobot(at);
        robot.setMode(MOTION_STATE::DEACTIVATED);
        robot.tick();
        TEST_ASSERT_FALSE(robot.servosAwake());
        robot.setMode(MOTION_STATE::STAND);
        assertRises(robot);
    }
}

// The switch leaves the mode as it is, so the robot rises again once its servos are back, however long they were off.
void test_servos_switched_off_and_on_start_over_from_the_floor() {
    for (const float at : {0.1f, 0.4f, 1.7f, 4.1f, 5.5f}) {
        VirtualRobot &robot = risingRobot(at);
        Run off;
        robot.servoSwitch(false);
        tick(robot, off, 3);
        TEST_ASSERT_FALSE(robot.servosAwake());
        robot.servoSwitch(true);
        assertRises(robot);
    }
}

void test_a_low_stand_whose_servos_went_limp_rises_to_the_neutral_one() {
    VirtualRobot &robot = risingRobot(5.5f);
    Run run;
    const CommandMsg low = {0, 0, 0, 0, 0.4f, 0, 0, 0};
    tick(robot, run, 1, &low);
    robot.servoSwitch(false);
    robot.tick();
    robot.servoSwitch(true);
    assertRises(robot);
}

void test_servos_switched_off_in_a_walk_rise_and_walk_on() {
    VirtualRobot &robot = risingRobot(5.5f);
    Run walk, off, run;
    robot.setMode(MOTION_STATE::WALK);
    tick(robot, walk, 2.13f, &FORWARD);
    TEST_ASSERT_TRUE(gaitIsCommanded(robot.gaitState()));
    const float height = robot.bodyState().zm, distance = robot.odometry().distance;
    robot.servoSwitch(false);
    tick(robot, off, 1, &FORWARD);
    robot.servoSwitch(true);
    tick(robot, run, 4.5f, &FORWARD);
    TEST_ASSERT_FALSE(gaitIsCommanded(robot.gaitState()));
    TEST_ASSERT_LESS_THAN_FLOAT(HIPS_STANDING, hipsAboveFeet(robot));
    tick(robot, run, 0.12f, &FORWARD);
    TEST_ASSERT_FLOAT_WITHIN(0.002f, distance, robot.odometry().distance);
    tick(robot, run, 3, &FORWARD);
    TEST_ASSERT_TRUE(gaitIsCommanded(robot.gaitState()));
    TEST_ASSERT_FLOAT_WITHIN(0.5f, height, robot.bodyState().zm);
    assertSmooth(run);
}

// The stand rested in the walk's own posture, which the robot no longer has once its servos were limp.
void test_a_walk_after_limp_servos_takes_its_posture_again() {
    VirtualRobot &robot = risingRobot(5.5f);
    Run run;
    const new_leg_gaits::Gait &walk = newLegGait(GaitType::WALK);
    const CommandMsg posture = {0, 0, 0, 0, newLegBodyHeight(walk), 0, walk.lift / 20 - 1, newLegFeetDistance(walk)};
    tick(robot, run, 3, &posture);
    robot.servoSwitch(false);
    robot.tick();
    robot.setMode(MOTION_STATE::WALK);
    robot.servoSwitch(true);
    tick(robot, run, 8.5f, &FORWARD);
    TEST_ASSERT_TRUE(gaitIsCommanded(robot.gaitState()));
    TEST_ASSERT_FLOAT_WITHIN(0.5f, bodyHeightMm(newLegBodyHeight(walk)), robot.bodyState().zm);
}

void test_a_stick_that_arrives_in_the_rise_walks_after_it() {
    VirtualRobot &robot = risingRobot(0.5f);
    Run run;
    robot.setMode(MOTION_STATE::WALK);
    tick(robot, run, 4, &FORWARD);
    TEST_ASSERT_FALSE(gaitIsCommanded(robot.gaitState()));
    TEST_ASSERT_EQUAL_FLOAT(0, robot.odometry().distance);
    tick(robot, run, 3, &FORWARD);
    TEST_ASSERT_TRUE(gaitIsCommanded(robot.gaitState()));
    TEST_ASSERT_GREATER_THAN_FLOAT(0.05f, robot.odometry().distance);
    assertSmooth(run);
}

void test_a_walk_asked_of_limp_servos_rises_first() {
    VirtualRobot &robot = freshRobot();
    robot.setMode(MOTION_STATE::WALK);
    assertRises(robot, false); // to the walk's own height
}

void test_a_goal_that_arrives_in_the_rise_is_reached_after_it() {
    VirtualRobot &robot = risingRobot(0.5f);
    Run run;
    TEST_ASSERT_EQUAL_INT(202, robot.goalMove({GoalKind::FORWARD, 0.3f, 0, 0, 1}, {}, GaitType::WALK));
    tick(robot, run, 3.9f);
    TEST_ASSERT_EQUAL_INT(socket_message_GoalState_GOAL_SETTLING, robot.goalStatus().state);
    TEST_ASSERT_EQUAL_FLOAT(0, robot.odometry().distance);
    tick(robot, run, 10);
    TEST_ASSERT_EQUAL_INT(socket_message_GoalState_GOAL_REACHED, robot.goalStatus().state);
    assertSmooth(run);
}

// What it had walked is measured by feet that then went limp.
void test_a_goal_whose_servos_go_limp_ends() {
    VirtualRobot &robot = risingRobot(5.5f);
    Run run, back;
    TEST_ASSERT_EQUAL_INT(202, robot.goalMove({GoalKind::FORWARD, 1, 0, 0, 1}, {}, GaitType::WALK));
    tick(robot, run, 3);
    TEST_ASSERT_EQUAL_INT(socket_message_GoalState_GOAL_RUNNING, robot.goalStatus().state);
    robot.servoSwitch(false);
    tick(robot, run, 0.1f);
    robot.servoSwitch(true);
    tick(robot, back, 7.5f);
    TEST_ASSERT_EQUAL_INT(socket_message_GoalState_GOAL_CANCELLED, robot.goalStatus().state);
    TEST_ASSERT_FALSE(gaitIsCommanded(robot.gaitState()));
    assertSmooth(back);
}

void test_a_sit_down_in_the_rise_lowers_from_where_it_is() {
    for (const float at : {3.8f, 4.1f, 4.5f}) {
        VirtualRobot &robot = risingRobot(at);
        const float reached = std::max(hipsAboveFeet(robot), HIPS_AT_REST);
        robot.sitDown();
        float highest = 0, last = 0;
        int ticks = 0;
        while (++ticks < 800) {
            robot.tick();
            if (!robot.servosAwake()) break;
            last = hipsAboveFeet(robot);
            highest = std::max(highest, last);
        }
        TEST_ASSERT_LESS_THAN_INT(200, ticks);
        TEST_ASSERT_LESS_THAN_FLOAT(reached + 0.5f, highest);
        TEST_ASSERT_LESS_THAN_FLOAT(HIPS_AT_REST, last);
        TEST_ASSERT_EQUAL_INT((int)MOTION_STATE::DEACTIVATED, (int)robot.mode());
    }
}

// The body's height, over the feet that carry it.
float hipsStanding(const VirtualRobot &robot) {
    float highest = 0;
    for (int leg = 0; leg < 6; ++leg) highest = std::max(highest, footOf(robot.servoAngles() + leg * 3).below);
    return highest;
}

void test_the_body_goes_to_a_gaits_height_and_back_slowly() {
    for (const GaitType gait : {GaitType::WALK, GaitType::RUN, GaitType::STEADY_RUN}) {
        VirtualRobot &robot = risingRobot(5.5f);
        robot.setGait(gait);
        const float stood = hipsStanding(robot);
        float last = stood, fastest = 0, highest = 0;
        for (const MOTION_STATE mode : {MOTION_STATE::WALK, MOTION_STATE::STAND}) {
            robot.setMode(mode);
            for (int t = 0; t < 600; ++t) {
                if (t % 40 == 0) robot.command({});
                robot.tick();
                const float hips = hipsStanding(robot);
                fastest = std::max(fastest, std::fabs(hips - last) / 0.005f);
                highest = std::max(highest, hips);
                last = hips;
            }
        }
        TEST_ASSERT_GREATER_THAN_FLOAT(stood + 20, highest);
        TEST_ASSERT_FLOAT_WITHIN(0.5f, stood, last);
        TEST_ASSERT_LESS_THAN_FLOAT(65, fastest); // mm/s
    }
}

void test_a_sit_down_from_a_walk_ends_on_the_floor() {
    for (const GaitType gait : {GaitType::WALK, GaitType::RUN, GaitType::STEADY_RUN}) {
        VirtualRobot &robot = risingRobot(5.5f);
        Run run;
        robot.setGait(gait);
        robot.setMode(MOTION_STATE::WALK);
        tick(robot, run, 4, &FORWARD);
        TEST_ASSERT_GREATER_THAN_FLOAT(HIPS_STANDING + 15, hipsStanding(robot));
        robot.sitDown();
        float last = 0;
        int ticks = 0;
        while (++ticks < 1000) {
            robot.tick();
            if (!robot.servosAwake()) break;
            last = hipsStanding(robot);
        }
        TEST_ASSERT_LESS_THAN_INT(800, ticks); // not cut off by the time limit
        TEST_ASSERT_LESS_THAN_FLOAT(HIPS_AT_REST + 1.5f, last);
    }
}

void test_a_sit_down_with_limp_servos_wakes_none() {
    VirtualRobot &robot = risingRobot(5.5f);
    robot.servoSwitch(false);
    robot.tick();
    robot.sitDown();
    for (int t = 0; t < 100; ++t) {
        robot.tick();
        TEST_ASSERT_FALSE(robot.servosAwake());
    }
    TEST_ASSERT_EQUAL_INT((int)MOTION_STATE::DEACTIVATED, (int)robot.mode());
}

void test_idle_holds_the_rise_and_a_stand_goes_on_with_it() {
    VirtualRobot &robot = risingRobot(4.1f);
    Run run;
    const float reached = hipsAboveFeet(robot);
    robot.setMode(MOTION_STATE::IDLE);
    tick(robot, run, 1);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, reached, hipsAboveFeet(robot));
    robot.setMode(MOTION_STATE::STAND);
    tick(robot, run, 0.1f);
    TEST_ASSERT_LESS_THAN_FLOAT(reached + 10, hipsAboveFeet(robot));
    tick(robot, run, 1.5f);
    assertStands(robot);
    assertSmooth(run);
}

// IDLE reports the angles its servos hold as it is entered, after a rise that left it as well.
void test_idle_reports_the_pose_a_rise_reached() {
    VirtualRobot &robot = freshRobot();
    Run run;
    robot.setMode(MOTION_STATE::IDLE);
    robot.tick();
    robot.setMode(MOTION_STATE::STAND);
    tick(robot, run, 4.1f);
    robot.setMode(MOTION_STATE::IDLE);
    robot.tick();
    ServoAnglesMsg reported {};
    TEST_ASSERT_TRUE(EventBus<ServoAnglesMsg>::peek(reported));
    for (int j = 0; j < 18; ++j) TEST_ASSERT_FLOAT_WITHIN(0.01f, robot.servoAngles()[j], reported.angles[j]);
}

// A joint dragged while the robot idles leaves the others limp.
void test_a_stand_after_one_dragged_joint_rises_too() {
    VirtualRobot &robot = freshRobot();
    robot.setMode(MOTION_STATE::IDLE);
    robot.tick();
    robot.setJoint(4, 40);
    robot.tick();
    TEST_ASSERT_EQUAL_UINT32(1u << 4, robot.drivenServos());
    robot.setMode(MOTION_STATE::STAND);
    assertRises(robot);
    TEST_ASSERT_EQUAL_INT((int)MOTION_STATE::STAND, (int)robot.mode());
}

void test_a_joint_dragged_in_mid_rise_is_eased_home() {
    VirtualRobot &robot = risingRobot(4.1f);
    Run run;
    robot.setMode(MOTION_STATE::IDLE);
    robot.tick();
    robot.setJoint(4, 70);
    robot.tick();
    robot.setMode(MOTION_STATE::STAND);
    tick(robot, run, 4);
    assertStands(robot);
    assertSmooth(run);
    TEST_ASSERT_EQUAL_INT((int)MOTION_STATE::STAND, (int)robot.mode());
}

void test_an_animation_asked_of_limp_servos_rises_first() {
    VirtualRobot &robot = freshRobot();
    robot.setMode(MOTION_STATE::ANIMATE);
    assertRises(robot);
}

void test_servos_switched_off_in_a_clip_end_it() {
    VirtualRobot &robot = risingRobot(5.5f);
    Run run;
    AnimationCommandMsg play {};
    std::snprintf(play.name, sizeof(play.name), "fx_overlay");
    robot.animationPlay(play);
    tick(robot, run, 1.5f);
    TEST_ASSERT_EQUAL_INT((int)MOTION_STATE::ANIMATE, (int)robot.mode());
    robot.servoSwitch(false);
    robot.tick();
    robot.servoSwitch(true);
    assertRises(robot);
    TEST_ASSERT_EQUAL_INT((int)MOTION_STATE::STAND, (int)robot.mode());
}

// The map would place its scans at a height the body does not have yet.
void test_the_map_gets_no_pose_of_the_body_in_the_rise() {
    VirtualRobot &robot = freshRobot();
    robot.setMode(MOTION_STATE::STAND);
    const auto samples = [&](float seconds) {
        int seen = 0;
        for (int t = 0; t < static_cast<int>(seconds * 200); ++t) {
            robot.tick();
            seen += robot.hexapod().bodyMotion(host_clock::nowUs()).has_value();
        }
        return seen;
    };
    TEST_ASSERT_EQUAL_INT(0, samples(4.55f));
    TEST_ASSERT_LESS_THAN_FLOAT(HIPS_STANDING, hipsAboveFeet(robot));
    samples(0.1f);
    TEST_ASSERT_GREATER_THAN_INT(5, samples(0.5f));
}

void test_a_posture_asked_in_the_rise_is_taken_after_it() {
    VirtualRobot &robot = risingRobot(0.5f);
    Run run;
    const CommandMsg low = {0, 0, 0, 0, 0.4f, 0, 0, 0};
    tick(robot, run, 6, &low);
    TEST_ASSERT_FLOAT_WITHIN(1, HIPS_STANDING - 20, hipsAboveFeet(robot));
    assertSmooth(run);
}

// With the height or the feet slider at an end and the sticks near theirs, a stand asks a coxa for more than its knee
// leaves it: the coxa stops, its foot is dragged along, and both come back with the posture.
void test_a_posture_that_turns_a_straight_leg_too_far_stops_its_coxa_and_lets_it_go_again() {
    constexpr struct {
        CommandMsg posture;
        float stoppedShort; // deg, at least
    } POSTURES[] = {{{0.5f, -0.5f, 1, 0.5f, -1, 0, 0, -1}, 4},
                    {{-0.5f, -0.5f, -1, 0.5f, -1, 0, 0, -1}, 4},
                    {{0, -0.5f, 0, 1, -1, 0, 0, 0}, 1.5f},
                    {{1, -0.5f, 0, 1, 0, 0, 0, 1}, 0.3f}};
    constexpr CommandMsg CENTRED = {0, 0, 0, 0, 0, 0, 0, 0};
    constexpr float MOST_DRAGGED_MM = 17;
    for (const auto &[posture, stoppedShort] : POSTURES) {
        VirtualRobot &robot = freshRobot();
        robot.setMode(MOTION_STATE::STAND);
        Run rise;
        tick(robot, rise, 6);
        assertStands(robot);
        float before[18], shortest = 0;
        std::copy_n(robot.servoAngles(), 18, before);
        for (const CommandMsg *stick : {&posture, &CENTRED}) {
            for (int t = 0; t < 600; ++t) {
                float old[18], asked[18];
                std::copy_n(robot.servoAngles(), 18, old);
                std::copy_n(robot.angles(), 18, asked);
                if (t % 4 == 0) robot.command(*stick);
                robot.tick();
                const float *now = robot.servoAngles();
                for (int j = 0; j < 18; ++j) {
                    if (j % 3) {
                        TEST_ASSERT_FLOAT_WITHIN(0.01f, robot.angles()[j], now[j]);
                        continue;
                    }
                    // No faster than the posture turns the coxa or, at a third of its speed, stretches the knee.
                    const float turned = std::fabs(robot.angles()[j] - asked[j]);
                    const float stretched = std::fabs(robot.angles()[j + 2] - asked[j + 2]) / 3;
                    TEST_ASSERT_LESS_OR_EQUAL_FLOAT(std::max(turned, stretched) + 0.01f, std::fabs(now[j] - old[j]));
                    const float held = std::fabs(robot.angles()[j] - now[j]);
                    const Foot foot = footOf(now + j);
                    TEST_ASSERT_LESS_THAN_FLOAT(MOST_DRAGGED_MM, held * PI_F / 180 * (36 + foot.out));
                    shortest = std::max(shortest, held);
                    const float leaves = std::clamp(25 + (-now[j + 2] - 60) / 3, 25.0f, 30.0f);
                    if (held > 0.01f) TEST_ASSERT_FLOAT_WITHIN(0.01f, leaves, std::fabs(now[j]));
                }
                TEST_ASSERT_GREATER_OR_EQUAL_FLOAT(LEG_CLEARANCE_MM, legClearance(now));
            }
        }
        TEST_ASSERT_GREATER_OR_EQUAL_FLOAT(stoppedShort, shortest);
        for (int j = 0; j < 18; j += 3) TEST_ASSERT_FLOAT_WITHIN(0.01f, before[j], robot.servoAngles()[j]);
        assertStands(robot);
    }
}

// Switched off, stopped, idled or sat down while its servos are being switched on, the robot forgets how far it got.
void test_a_break_while_the_servos_are_switched_on_starts_over() {
    const auto limp = [](VirtualRobot &robot) { TEST_ASSERT_EQUAL_HEX32(0, robot.drivenServos()); };
    for (const float at : {0.01f, 0.5f, 1.4f, 2.5f}) {
        VirtualRobot *robot = &risingRobot(at);
        robot->servoSwitch(false);
        robot->tick();
        limp(*robot);
        robot->servoSwitch(true);
        assertRises(*robot);

        robot = &risingRobot(at);
        ServoController::losePower();
        robot->tick();
        TEST_ASSERT_EQUAL_INT((int)MOTION_STATE::DEACTIVATED, (int)robot->mode());
        limp(*robot);
        robot->setMode(MOTION_STATE::WALK);
        assertRises(*robot, false);

        robot = &risingRobot(at);
        robot->sitDown();
        robot->tick();
        TEST_ASSERT_EQUAL_INT((int)MOTION_STATE::DEACTIVATED, (int)robot->mode());
        limp(*robot);
        robot->setMode(MOTION_STATE::STAND);
        assertRises(*robot);
    }
}

// IDLE leaves the servos that had their turn driven and the others limp, and says so.
void test_idle_while_the_servos_are_switched_on_ends_the_rise() {
    VirtualRobot &robot = risingRobot(1.4f);
    Run run;
    const uint32_t reached = robot.drivenServos();
    robot.setMode(MOTION_STATE::IDLE);
    tick(robot, run, 1);
    TEST_ASSERT_EQUAL_HEX32(reached, robot.drivenServos());
    ServoAnglesMsg reported {};
    TEST_ASSERT_TRUE(EventBus<ServoAnglesMsg>::peek(reported));
    TEST_ASSERT_EQUAL_HEX32(ServoController::ALL_SERVOS & ~reached, reported.limp);
    robot.setMode(MOTION_STATE::STAND);
    tick(robot, run, 2.4f);
    TEST_ASSERT_EQUAL_HEX32(reached, robot.drivenServos() & reached);
    TEST_ASSERT_FALSE(robot.servosDriven());
    assertRises(robot);
}

void test_another_mode_while_the_servos_are_switched_on_waits_for_the_rise() {
    VirtualRobot &robot = risingRobot(1.4f);
    Run run;
    robot.setMode(MOTION_STATE::WALK);
    assertSwitchedOnInTurn(robot, run, 1.4f);
    tick(robot, run, 2);
    TEST_ASSERT_FALSE(gaitIsCommanded(robot.gaitState()));
    TEST_ASSERT_LESS_THAN_FLOAT(HIPS_STANDING, hipsAboveFeet(robot));
}

// Lying on the floor with the legs out or raised it only goes limp: lowering itself, it would throw the femurs down.
void test_a_sit_down_before_the_body_is_lifted_only_goes_limp() {
    for (const float at : {0.4f, 1.7f, 2.8f, 3.3f}) {
        VirtualRobot &robot = risingRobot(at);
        robot.sitDown();
        robot.tick();
        TEST_ASSERT_FALSE(robot.servosAwake());
        TEST_ASSERT_EQUAL_INT((int)MOTION_STATE::DEACTIVATED, (int)robot.mode());
    }
}

void assertCentred(const VirtualRobot &robot) {
    TEST_ASSERT_TRUE(robot.servosDriven());
    for (int j = 0; j < 18; ++j) {
        constexpr float CENTRE[3] = {0, 0, -90};
        TEST_ASSERT_EQUAL_FLOAT(CENTRE[j % 3], robot.servoAngles()[j]);
    }
}

VirtualRobot &idleRobot() {
    VirtualRobot &robot = freshRobot();
    robot.setMode(MOTION_STATE::IDLE);
    robot.tick();
    return robot;
}

void test_the_servos_are_centred_one_after_another() {
    VirtualRobot &robot = idleRobot();
    Run run;
    TEST_ASSERT_EQUAL_INT(200, robot.centreServos());
    assertSwitchedOnInTurn(robot, run, 2.7f);
    assertCentred(robot);
}

// From a stand every servo is driven already, and still only one moves at a time.
void test_driven_servos_are_centred_one_after_another() {
    VirtualRobot &robot = risingRobot(5.5f);
    robot.setMode(MOTION_STATE::IDLE);
    robot.tick();
    TEST_ASSERT_EQUAL_INT(200, robot.centreServos());
    for (int t = 0; t < 540; ++t) {
        float before[18];
        std::copy_n(robot.servoAngles(), 18, before);
        robot.tick();
        int moved = 0;
        for (int j = 0; j < 18; ++j) moved += before[j] != robot.servoAngles()[j];
        TEST_ASSERT_LESS_OR_EQUAL_INT(1, moved);
    }
    assertCentred(robot);
}

void test_a_break_in_the_centring_ends_it() {
    const auto centring = [](float seconds) -> VirtualRobot & {
        VirtualRobot &robot = idleRobot();
        TEST_ASSERT_EQUAL_INT(200, robot.centreServos());
        for (int t = 0; t < seconds * 200; ++t) robot.tick();
        return robot;
    };
    for (const float at : {0.01f, 1.4f, 2.5f}) {
        Run run;
        VirtualRobot *robot = &centring(at);
        robot->servoSwitch(false);
        robot->tick();
        robot->servoSwitch(true);
        tick(*robot, run, 3);
        TEST_ASSERT_EQUAL_HEX32(0, robot->drivenServos());
        TEST_ASSERT_EQUAL_INT(200, robot->centreServos());
        assertSwitchedOnInTurn(*robot, run, 2.7f);

        robot = &centring(at);
        robot->setMode(MOTION_STATE::DEACTIVATED);
        robot->tick();
        robot->setMode(MOTION_STATE::IDLE);
        tick(*robot, run, 3);
        TEST_ASSERT_EQUAL_HEX32(0, robot->drivenServos());

        robot = &centring(at);
        robot->setMode(MOTION_STATE::STAND);
        assertRises(*robot);
    }
}

void test_a_mode_after_the_centring_is_not_disturbed_by_it() {
    VirtualRobot &robot = risingRobot(5.5f);
    Run run;
    robot.setMode(MOTION_STATE::IDLE);
    robot.tick();
    TEST_ASSERT_EQUAL_INT(200, robot.centreServos());
    tick(robot, run, 1);
    const unsigned centrings = robot.centrings();
    TEST_ASSERT_GREATER_THAN_UINT(5, centrings);
    robot.setMode(MOTION_STATE::STAND);
    tick(robot, run, 3);
    assertStands(robot);
    robot.setMode(MOTION_STATE::IDLE);
    tick(robot, run, 2);
    TEST_ASSERT_EQUAL_UINT(centrings, robot.centrings());
}

void test_a_centring_with_the_servos_off_moves_none_later() {
    VirtualRobot &robot = idleRobot();
    Run run;
    robot.servoSwitch(false);
    robot.tick();
    TEST_ASSERT_EQUAL_INT(200, robot.centreServos());
    tick(robot, run, 0.5f);
    robot.servoSwitch(true);
    tick(robot, run, 3);
    TEST_ASSERT_EQUAL_HEX32(0, robot.drivenServos());
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_it_spreads_its_feet_and_rises_slowly_from_boot);
    RUN_TEST(test_it_rises_again_after_a_sit_down);
    RUN_TEST(test_a_stop_in_mid_rise_starts_over_from_the_floor);
    RUN_TEST(test_servos_switched_off_and_on_start_over_from_the_floor);
    RUN_TEST(test_a_low_stand_whose_servos_went_limp_rises_to_the_neutral_one);
    RUN_TEST(test_servos_switched_off_in_a_walk_rise_and_walk_on);
    RUN_TEST(test_a_walk_after_limp_servos_takes_its_posture_again);
    RUN_TEST(test_a_stick_that_arrives_in_the_rise_walks_after_it);
    RUN_TEST(test_a_walk_asked_of_limp_servos_rises_first);
    RUN_TEST(test_a_goal_that_arrives_in_the_rise_is_reached_after_it);
    RUN_TEST(test_a_goal_whose_servos_go_limp_ends);
    RUN_TEST(test_a_sit_down_in_the_rise_lowers_from_where_it_is);
    RUN_TEST(test_the_body_goes_to_a_gaits_height_and_back_slowly);
    RUN_TEST(test_a_sit_down_from_a_walk_ends_on_the_floor);
    RUN_TEST(test_a_sit_down_with_limp_servos_wakes_none);
    RUN_TEST(test_idle_holds_the_rise_and_a_stand_goes_on_with_it);
    RUN_TEST(test_idle_reports_the_pose_a_rise_reached);
    RUN_TEST(test_a_stand_after_one_dragged_joint_rises_too);
    RUN_TEST(test_a_joint_dragged_in_mid_rise_is_eased_home);
    RUN_TEST(test_an_animation_asked_of_limp_servos_rises_first);
    RUN_TEST(test_servos_switched_off_in_a_clip_end_it);
    RUN_TEST(test_the_map_gets_no_pose_of_the_body_in_the_rise);
    RUN_TEST(test_a_posture_asked_in_the_rise_is_taken_after_it);
    RUN_TEST(test_a_posture_that_turns_a_straight_leg_too_far_stops_its_coxa_and_lets_it_go_again);
    RUN_TEST(test_a_break_while_the_servos_are_switched_on_starts_over);
    RUN_TEST(test_idle_while_the_servos_are_switched_on_ends_the_rise);
    RUN_TEST(test_another_mode_while_the_servos_are_switched_on_waits_for_the_rise);
    RUN_TEST(test_a_sit_down_before_the_body_is_lifted_only_goes_limp);
    RUN_TEST(test_the_servos_are_centred_one_after_another);
    RUN_TEST(test_driven_servos_are_centred_one_after_another);
    RUN_TEST(test_a_break_in_the_centring_ends_it);
    RUN_TEST(test_a_mode_after_the_centring_is_not_disturbed_by_it);
    RUN_TEST(test_a_centring_with_the_servos_off_moves_none_later);
    return UNITY_END();
}
