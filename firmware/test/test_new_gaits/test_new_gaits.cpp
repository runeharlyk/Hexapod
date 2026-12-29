// Host tests of the new robot's gaits (gait_new_legs.h) on the firmware's own motion
// (firmware/host/virtual_robot.h). simulation/tests/test_new_gaits.py compares their joints with the tuned ones.

#define HEXAPOD_BOARD MAIN_BOARD
#define OFFER_SPRINT 1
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

constexpr GaitType GAITS[] = {GaitType::WALK, GaitType::RUN, GaitType::SPRINT, GaitType::STEADY_RUN};
constexpr float FULL_SPEED = 1;

// Held here and deleted by the next one or by tearDown: a failed assertion jumps out of a test past its destructors.
std::unique_ptr<VirtualRobot> held;
VirtualRobot &freshRobot() {
    held.reset();
    held = std::make_unique<VirtualRobot>();
    return *held;
}

// What the poses of a run came to, as the legs would have to follow them before any joint is held within its travel.
struct Poses {
    bool reachable = true;
    float beyondTravel = 0; // deg
    float leastRoom = INFINITY;
    int fewestDown = 6;
};

void judge(VirtualRobot &robot, Poses &poses) {
    static Kinematics kinematics;
    const BodyStateMsg &body = robot.bodyState();
    int down = 0;
    for (int leg = 0; leg < 6; ++leg) {
        poses.reachable &= kinematics.footReachable(body, leg);
        down += body.feet[leg][2] < new_legs::STANCE[leg][2] + 1.0f;
    }
    for (int j = 0; j < 18; ++j)
        poses.beyondTravel = std::max(poses.beyondTravel, std::fabs(robot.angles()[j] - robot.servoAngles()[j]));
    poses.leastRoom = std::min(poses.leastRoom, legClearance(robot.angles()));
    poses.fewestDown = std::min(poses.fewestDown, down);
}

Poses run(VirtualRobot &robot, float seconds, const CommandMsg *stick = nullptr) {
    Poses poses;
    for (int t = 0; t < static_cast<int>(seconds * 200); ++t) {
        if (stick && t % 4 == 0) robot.command(*stick);
        robot.tick();
        judge(robot, poses);
    }
    return poses;
}

float hipsAboveFeet(const VirtualRobot &robot) { return -(robot.bodyState().feet[1][2] + robot.bodyState().zm); }

CommandMsg stickOf(float lx, float ly, float rx, float s = FULL_SPEED) { return {lx, ly, rx, 0, 0, s, 0, 0}; }

VirtualRobot &standingRobot(GaitType gait) {
    VirtualRobot &robot = freshRobot();
    robot.setGait(gait);
    robot.setMode(MOTION_STATE::STAND);
    run(robot, 5);
    robot.setMode(MOTION_STATE::WALK);
    return robot;
}

const char *describe(GaitType gait, const CommandMsg &c) {
    static char text[96];
    std::snprintf(text, sizeof(text), "gait %d, stick %.2f %.2f %.2f, speed %.1f", (int)gait, c.lx, c.ly, c.rx, c.s);
    return text;
}

void assertWalkable(const Poses &poses, const char *what) {
    TEST_ASSERT_TRUE_MESSAGE(poses.reachable, what);
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.01f, 0, poses.beyondTravel, what);
    TEST_ASSERT_GREATER_OR_EQUAL_FLOAT_MESSAGE(LEG_CLEARANCE_MM, poses.leastRoom, what);
}

} // namespace

void setUp() {}
void tearDown() { held.reset(); }

// Settling, starting, walking, stopping and standing up again, in every direction the sticks can ask for.
void test_every_direction_stays_in_reach_in_travel_and_clear() {
    for (const GaitType gait : GAITS) {
        for (float lx = -1; lx <= 1; lx += 0.5f) {
            for (float ly = -1; ly <= 1; ly += 0.5f) {
                for (float rx = -1; rx <= 1; rx += 0.5f) {
                    for (const float speed : {0.0f, FULL_SPEED}) {
                        const CommandMsg stick = stickOf(lx, ly, rx, speed), centred = stickOf(0, 0, 0);
                        VirtualRobot &robot = standingRobot(gait);
                        assertWalkable(run(robot, 3.5f, &stick), describe(gait, stick));
                        assertWalkable(run(robot, 1, &centred), describe(gait, stick));
                        robot.setMode(MOTION_STATE::STAND);
                        assertWalkable(run(robot, 1), describe(gait, stick));
                    }
                }
            }
        }
    }
}

void test_no_pulse_leaves_the_servos_safe_span() {
    for (const GaitType gait : GAITS) {
        for (const CommandMsg &stick : {stickOf(0, 1, 0), stickOf(1, 0, 0), stickOf(0, 0, 1)}) {
            VirtualRobot &robot = standingRobot(gait);
            for (int t = 0; t < 700; ++t) {
                robot.command(stick);
                robot.tick();
                for (int servo = 0; servo < 18; ++servo) {
                    // As ServoController counts it, from the square knee.
                    const float angle = robot.angles()[servo] + (servo % 3 == 2 ? 90 : 0);
                    const float pulse =
                        (angle + factoryCentreAngle(servo)) * factoryDirection(servo) * FACTORY_CONVERSION +
                        FACTORY_CENTER_PWM;
                    TEST_ASSERT_GREATER_OR_EQUAL_FLOAT_MESSAGE(SERVO_SAFE_PULSE_MIN, pulse, describe(gait, stick));
                    TEST_ASSERT_LESS_OR_EQUAL_FLOAT_MESSAGE(SERVO_SAFE_PULSE_MAX, pulse, describe(gait, stick));
                }
            }
        }
    }
}

void test_the_sticks_shorten_the_stroke_and_keep_the_cadence() {
    for (const GaitType gait : GAITS) {
        const new_leg_gaits::Gait &own = newLegGait(gait);
        const struct {
            float ly, s, share;
        } cases[] = {{1, 1, 1}, {0.5f, 1, 0.5f}, {1, 0, 0.6f}, {-1, 1, -1}};
        for (const auto &c : cases) {
            VirtualRobot &robot = standingRobot(gait);
            const CommandMsg stick = stickOf(0, c.ly, 0, c.s);
            run(robot, 4, &stick);
            TEST_ASSERT_FLOAT_WITHIN(0.1f, c.share * own.stroke, robot.gaitState().step_y);
            TEST_ASSERT_FLOAT_WITHIN(0.001f, own.cadence, robot.gaitState().phase_rate);
            TEST_ASSERT_FLOAT_WITHIN(0.05f, own.lift, robot.gaitState().step_height);
        }
    }
}

// The legs that rise and land together: three of a tripod, two of the run.
void test_each_gait_walks_its_own_leg_order() {
    for (const GaitType gait : GAITS) {
        VirtualRobot &robot = standingRobot(gait);
        const CommandMsg forward = stickOf(0, 1, 0);
        run(robot, 4, &forward);
        bool together[6][6];
        std::fill_n(together[0], 36, true);
        bool lifted[6] = {};
        for (int t = 0; t < 400; ++t) {
            run(robot, 0.005f, t % 4 == 0 ? &forward : nullptr);
            bool up[6];
            for (int leg = 0; leg < 6; ++leg) {
                up[leg] = robot.bodyState().feet[leg][2] > new_legs::STANCE[leg][2] + 1;
                lifted[leg] |= up[leg];
            }
            for (int a = 0; a < 6; ++a)
                for (int b = 0; b < 6; ++b) together[a][b] &= up[a] == up[b];
        }
        for (int a = 0; a < 6; ++a) {
            TEST_ASSERT_TRUE(lifted[a]);
            for (int b = 0; b < 6; ++b)
                TEST_ASSERT_EQUAL_MESSAGE(gait == GaitType::RUN ? b == a || b == 5 - a : (a - b) % 2 == 0,
                                          together[a][b], describe(gait, forward));
        }
    }
}

// The runs' own feet are all in the air at once, on which nothing can step to another stance.
void test_three_feet_stand_while_the_robot_steps_to_a_gaits_feet_and_back() {
    for (const GaitType gait : GAITS) {
        VirtualRobot &robot = standingRobot(gait);
        const CommandMsg centred = stickOf(0, 0, 0);
        TEST_ASSERT_GREATER_OR_EQUAL_INT(3, run(robot, 3.5f, &centred).fewestDown);
        const float radius = std::hypot(robot.bodyState().feet[0][0] - new_legs::CONFIG.mountX[0],
                                        robot.bodyState().feet[0][1] - new_legs::CONFIG.mountY[0]);
        TEST_ASSERT_FLOAT_WITHIN(0.6f, newLegGait(gait).radius, radius);
        TEST_ASSERT_FLOAT_WITHIN(0.6f, newLegGait(gait).height, hipsAboveFeet(robot));
        robot.setMode(MOTION_STATE::STAND);
        const CommandMsg neutral {};
        TEST_ASSERT_GREATER_OR_EQUAL_INT(3, run(robot, 3.5f, &neutral).fewestDown);
        TEST_ASSERT_FLOAT_WITHIN(0.6f, new_legs::STANCE[0][0], robot.bodyState().feet[0][0]);
        TEST_ASSERT_FLOAT_WITHIN(0.6f, 0, robot.bodyState().zm);
    }
}

void test_a_lost_link_stops_the_walk_in_its_own_posture() {
    for (const GaitType gait : GAITS) {
        VirtualRobot &robot = standingRobot(gait);
        const CommandMsg forward = stickOf(0, 1, 0);
        run(robot, 4, &forward);
        assertWalkable(run(robot, 3), describe(gait, forward));
        TEST_ASSERT_TRUE(robot.linkLost());
        TEST_ASSERT_FALSE(gaitIsCommanded(robot.gaitState()));
        TEST_ASSERT_EQUAL_INT((int)MOTION_STATE::WALK, (int)robot.mode());
        TEST_ASSERT_FLOAT_WITHIN(0.6f, newLegGait(gait).height, hipsAboveFeet(robot));
    }
}

// The mm a foot moves in a tick: a walk at full stick is the most a change of gait or a start may come to.
float fastestFoot(VirtualRobot &robot, float seconds, const CommandMsg *stick, Poses *poses = nullptr) {
    float fastest = 0;
    for (int t = 0; t < static_cast<int>(seconds * 200); ++t) {
        float before[6][4];
        std::copy_n(robot.bodyState().feet[0], 24, before[0]);
        const Poses one = run(robot, 0.005f, t % 4 == 0 ? stick : nullptr);
        if (poses) {
            poses->reachable &= one.reachable;
            poses->beyondTravel = std::max(poses->beyondTravel, one.beyondTravel);
            poses->leastRoom = std::min(poses->leastRoom, one.leastRoom);
            poses->fewestDown = std::min(poses->fewestDown, one.fewestDown);
        }
        for (int leg = 0; leg < 6; ++leg)
            fastest = std::max(fastest, std::hypot(robot.bodyState().feet[leg][0] - before[leg][0],
                                                   robot.bodyState().feet[leg][1] - before[leg][1],
                                                   robot.bodyState().feet[leg][2] - before[leg][2]));
    }
    return fastest;
}

float walkedFoot(GaitType gait, const CommandMsg &stick) {
    VirtualRobot &robot = standingRobot(gait);
    run(robot, 4, &stick);
    return fastestFoot(robot, 1, &stick);
}

// On the way to a gait's feet a swing goes up to 20 mm farther, in a third of a second at the least: 0.6 mm more in its
// fastest tick.
constexpr float FARTHER_MM = 1;

bool walksFully(const VirtualRobot &robot, GaitType gait) {
    const gait_state_t &walked = robot.gaitState(), &asked = robot.gaitCommand();
    const float stroke = std::hypot(asked.step_x, asked.step_y);
    return walked.gait_type == gait && stroke > newLegGait(gait).stroke / 2 &&
           std::hypot(walked.step_x, walked.step_y) > 0.9f * stroke;
}

void test_a_walk_starts_at_once_while_the_body_rises() {
    const CommandMsg forward = stickOf(0, 1, 0);
    for (const GaitType gait : GAITS) {
        const float walked = walkedFoot(gait, forward);
        VirtualRobot &robot = standingRobot(gait);
        TEST_ASSERT_LESS_THAN_FLOAT_MESSAGE(FARTHER_MM + walked, fastestFoot(robot, 0.4f, &forward),
                                            describe(gait, forward));
        TEST_ASSERT_TRUE_MESSAGE(walksFully(robot, gait), describe(gait, forward));
        run(robot, 1.5f, &forward);
        TEST_ASSERT_FLOAT_WITHIN(0.6f, -(newLegGait(gait).height + new_legs::STANCE[0][2]), robot.bodyState().zm);
    }
}

// The stick let go before every foot is in its place, and pushed while the robot steps on the spot.
void test_a_start_cut_short_or_late_drops_no_foot() {
    const CommandMsg forward = stickOf(0, 1, 0), centred = stickOf(0, 0, 0);
    for (const GaitType gait : GAITS) {
        const float most = FARTHER_MM + walkedFoot(gait, forward);
        for (float first = 0.05f; first < 1.2f; first += 0.05f) {
            for (const bool pushed : {true, false}) {
                VirtualRobot &robot = standingRobot(gait);
                Poses poses;
                float fastest = fastestFoot(robot, first, pushed ? &forward : &centred, &poses);
                fastest = std::max(fastest, fastestFoot(robot, 3, pushed ? &centred : &forward, &poses));
                char what[96];
                std::snprintf(what, sizeof(what), "gait %d, %s for %.2f s", (int)gait, pushed ? "pushed" : "centred",
                              first);
                assertWalkable(poses, what);
                TEST_ASSERT_LESS_THAN_FLOAT_MESSAGE(most, fastest, what);
                TEST_ASSERT_EQUAL_MESSAGE(!pushed, walksFully(robot, gait), what);
                TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.6f, robot.bodyCommand().zm, robot.bodyState().zm, what);
            }
        }
    }
}

void test_a_gait_asked_for_in_mid_walk_is_walked_without_letting_go_of_the_stick() {
    for (const CommandMsg &stick : {stickOf(0, 1, 0), stickOf(1, 0, 0), stickOf(-0.7f, 0.7f, 0)}) {
        float walked[std::size(GAITS)];
        for (size_t i = 0; i < std::size(GAITS); ++i) walked[i] = walkedFoot(GAITS[i], stick);
        for (size_t a = 0; a < std::size(GAITS); ++a) {
            for (size_t b = 0; b < std::size(GAITS); ++b) {
                if (a == b) continue;
                const GaitType from = GAITS[a], to = GAITS[b];
                const float most = FARTHER_MM + std::max(walked[a], walked[b]);
                VirtualRobot &robot = standingRobot(from);
                run(robot, 3, &stick);
                TEST_ASSERT_TRUE(robot.setGait(to));
                Poses poses;
                const float fastest = fastestFoot(robot, 2, &stick, &poses);
                assertWalkable(poses, describe(to, stick));
                TEST_ASSERT_LESS_THAN_FLOAT_MESSAGE(most, fastest, describe(to, stick));
                TEST_ASSERT_TRUE_MESSAGE(walksFully(robot, to), describe(to, stick));
            }
        }
    }
}

void test_a_gait_is_taken_only_once_every_foot_stands() {
    const CommandMsg forward = stickOf(0, 1, 0);
    for (const GaitType to : {GaitType::WALK, GaitType::STEADY_RUN}) {
        VirtualRobot &robot = standingRobot(GaitType::RUN);
        run(robot, 3, &forward);
        robot.setGait(to);
        const float height = robot.bodyCommand().zm;
        for (int t = 0; t < 400 && robot.bodyCommand().zm == height; ++t)
            run(robot, 0.005f, t % 4 == 0 ? &forward : nullptr);
        TEST_ASSERT_TRUE(robot.bodyCommand().zm != height);
        for (int leg = 0; leg < 6; ++leg)
            TEST_ASSERT_FLOAT_WITHIN(1, new_legs::STANCE[leg][2], robot.bodyState().feet[leg][2]);
    }
}

// The goal sends no stick of a client's, whose arrival sets the dip of the gait in force too.
void test_a_goal_asked_for_in_mid_run_walks_without_the_runs_dip() {
    const CommandMsg forward = stickOf(0, 1, 0);
    VirtualRobot &robot = standingRobot(GaitType::RUN);
    run(robot, 3, &forward);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -new_leg_gaits::RUN.dip, robot.gaitState().step_depth);
    TEST_ASSERT_EQUAL_INT(202, robot.goalMove({GoalKind::FORWARD, 0.5f, 0, 0, 1}, {}, GaitType::WALK));
    run(robot, 3);
    TEST_ASSERT_TRUE(walksFully(robot, GaitType::WALK));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0, robot.gaitState().step_depth);
}

// Whatever the robot is doing when it is asked: the last gait asked for is the one it walks.
void test_no_gait_asked_for_is_lost() {
    const CommandMsg forward = stickOf(0, 1, 0), centred = stickOf(0, 0, 0);
    for (float after = 0; after < 2; after += 0.1f) {
        VirtualRobot &robot = standingRobot(GaitType::WALK);
        run(robot, 3, &forward);
        robot.setGait(GaitType::RUN);
        run(robot, after, &forward);
        robot.setGait(GaitType::STEADY_RUN);
        run(robot, 3, &forward);
        TEST_ASSERT_TRUE(walksFully(robot, GaitType::STEADY_RUN));
        robot.setGait(GaitType::RUN);
        run(robot, after, &forward);
        robot.setGait(GaitType::STEADY_RUN);
        run(robot, 3, &forward);
        TEST_ASSERT_TRUE(walksFully(robot, GaitType::STEADY_RUN));
        robot.setGait(GaitType::WALK);
        run(robot, after, &centred);
        robot.setMode(MOTION_STATE::STAND);
        run(robot, 0.3f, &centred);
        robot.setMode(MOTION_STATE::WALK);
        run(robot, 3, &forward);
        TEST_ASSERT_TRUE(walksFully(robot, GaitType::WALK));
    }
}

void test_a_gait_asked_for_while_the_robot_sits_down_is_walked_after() {
    const CommandMsg forward = stickOf(0, 1, 0);
    VirtualRobot &robot = standingRobot(GaitType::WALK);
    run(robot, 3, &forward);
    robot.sitDown();
    run(robot, 0.5f);
    TEST_ASSERT_TRUE(robot.setGait(GaitType::RUN));
    run(robot, 5);
    TEST_ASSERT_EQUAL_INT((int)MOTION_STATE::DEACTIVATED, (int)robot.mode());
    robot.setMode(MOTION_STATE::STAND);
    run(robot, 5);
    robot.setMode(MOTION_STATE::WALK);
    run(robot, 3, &forward);
    TEST_ASSERT_TRUE(walksFully(robot, GaitType::RUN));
}

// What the current sensors show on every tick.
void walkUnder(VirtualRobot &robot, float seconds, int milliamps) {
    const CommandMsg forward = stickOf(0, 1, 0);
    for (int t = 0; t < seconds * 200; ++t) {
        ServoController::showLoad({milliamps, false});
        run(robot, 0.005f, t % 4 == 0 ? &forward : nullptr);
    }
}

float stepRate(VirtualRobot &robot, GaitType gait) { return robot.gaitCommand().phase_rate / newLegGait(gait).cadence; }

void test_measured_currents_set_the_step_rate_and_leave_the_stroke() {
    for (const GaitType gait : GAITS) {
        VirtualRobot &robot = standingRobot(gait);
        const CommandMsg centred = stickOf(0, 0, 0);
        ServoController::showLoad({0, false});
        run(robot, 3.5f, &centred);
        walkUnder(robot, 0.2f, 8000);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.4f, stepRate(robot, gait));
        walkUnder(robot, 6, 8000);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 1, stepRate(robot, gait));
        walkUnder(robot, 0.35f, 18000);
        TEST_ASSERT_LESS_THAN_FLOAT(0.9f, stepRate(robot, gait));
        // Between two commands too, 0.2 s apart from the app.
        const float before = stepRate(robot, gait);
        for (int t = 0; t < 70 && stepRate(robot, gait) == before; ++t) {
            ServoController::showLoad({18000, false});
            run(robot, 0.005f);
        }
        TEST_ASSERT_LESS_THAN_FLOAT(before - 0.1f, stepRate(robot, gait));
        TEST_ASSERT_FLOAT_WITHIN(0.1f, newLegGait(gait).stroke, robot.gaitState().step_y);
    }
}

void test_a_walk_starts_at_the_step_rate_its_gait_had_reached() {
    VirtualRobot &robot = standingRobot(GaitType::WALK);
    const CommandMsg forward = stickOf(0, 1, 0), centred = stickOf(0, 0, 0);
    walkUnder(robot, 8, 5000);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1, stepRate(robot, GaitType::WALK));
    run(robot, 3, &centred);
    robot.setMode(MOTION_STATE::DEACTIVATED);
    run(robot, 1);
    robot.setMode(MOTION_STATE::STAND);
    run(robot, 4.5f);
    robot.setMode(MOTION_STATE::WALK);
    run(robot, 3.5f, &centred);
    run(robot, 0.05f, &forward);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1, stepRate(robot, GaitType::WALK));
    run(robot, 3, &centred);
    TEST_ASSERT_TRUE(robot.setGait(GaitType::RUN));
    run(robot, 3.5f, &centred);
    run(robot, 0.05f, &forward);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.4f, stepRate(robot, GaitType::RUN));
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_every_direction_stays_in_reach_in_travel_and_clear);
    RUN_TEST(test_no_pulse_leaves_the_servos_safe_span);
    RUN_TEST(test_the_sticks_shorten_the_stroke_and_keep_the_cadence);
    RUN_TEST(test_each_gait_walks_its_own_leg_order);
    RUN_TEST(test_three_feet_stand_while_the_robot_steps_to_a_gaits_feet_and_back);
    RUN_TEST(test_a_lost_link_stops_the_walk_in_its_own_posture);
    RUN_TEST(test_a_walk_starts_at_once_while_the_body_rises);
    RUN_TEST(test_a_start_cut_short_or_late_drops_no_foot);
    RUN_TEST(test_a_gait_asked_for_in_mid_walk_is_walked_without_letting_go_of_the_stick);
    RUN_TEST(test_a_gait_is_taken_only_once_every_foot_stands);
    RUN_TEST(test_a_goal_asked_for_in_mid_run_walks_without_the_runs_dip);
    RUN_TEST(test_no_gait_asked_for_is_lost);
    RUN_TEST(test_a_gait_asked_for_while_the_robot_sits_down_is_walked_after);
    RUN_TEST(test_measured_currents_set_the_step_rate_and_leave_the_stroke);
    RUN_TEST(test_a_walk_starts_at_the_step_rate_its_gait_had_reached);
    return UNITY_END();
}
