// Host tests of the new robot's goal moves, which it walks in WALK, on the firmware's own motion
// (firmware/host/virtual_robot.h), with its step rate limited by what the current sensors show (step_rate_limit.h).

#define HEXAPOD_BOARD MAIN_BOARD
#define OFFER_SPRINT 1
#define ANIMATION_DIRECTORY "animations/fixtures"
#define USE_POLICY 1
#define USE_MPU6050 1

#include <unity.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <memory>
#include <imu_frame.h>
#include <virtual_robot.h>

namespace {

constexpr float DEG = PI_F / 180;
constexpr float DT = 0.005f;
constexpr int CALM_MA = 5000;

// The servos' highest total at a time since the goal was sent, in mA; none is shown by a robot that measures nothing.
using Load = std::function<int(float)>;

struct Outcome {
    socket_message_GoalStatus status;
    float right, forward, turned, seconds, leastRate, mostRate;
};

std::unique_ptr<VirtualRobot> held;

// The robot on a floor its feet do not slip on, so its IMU's yaw is the turn they made.
void tick(VirtualRobot &robot) {
    Peripherals::Imu imu;
    imu.rpyRad[2] = imu_frame::YAW_SIGN * robot.odometry().kinematicYaw;
    robot.setImu(imu);
    robot.tick();
}

bool active(const socket_message_GoalStatus &s) {
    return s.state == socket_message_GoalState_GOAL_SETTLING || s.state == socket_message_GoalState_GOAL_RUNNING;
}

VirtualRobot &standingRobot() {
    held.reset();
    held = std::make_unique<VirtualRobot>();
    held->setMode(MOTION_STATE::STAND);
    for (int t = 0; t < 1000; ++t) tick(*held);
    return *held;
}

Outcome walkGoal(const Goal &goal, const Load &load = nullptr) {
    VirtualRobot &robot = standingRobot();
    const OdometryEstimate start = robot.odometry();
    TEST_ASSERT_EQUAL_INT(202, robot.goalMove(goal, {}, GaitType::WALK));
    Outcome out {.status = {}, .right = 0, .forward = 0, .turned = 0, .seconds = 0, .leastRate = 9, .mostRate = 0};
    int ticks = 0;
    do {
        if (load) ServoController::showLoad({load(ticks * DT), false});
        tick(robot);
        const gait_state_t &command = robot.gaitCommand();
        if (gaitIsCommanded(command)) {
            const float share = command.phase_rate / new_leg_gaits::WALK.cadence;
            out.leastRate = std::min(out.leastRate, share);
            out.mostRate = std::max(out.mostRate, share);
        }
        out.status = robot.goalStatus();
    } while (active(out.status) && ++ticks < 60 / DT);
    const OdometryEstimate end = robot.odometry();
    const float dx = end.x - start.x, dy = end.y - start.y, c = std::cos(start.yaw), s = std::sin(start.yaw);
    out.right = c * dx + s * dy;
    out.forward = -s * dx + c * dy;
    out.turned = std::remainder(end.yaw - start.yaw, 2 * PI_F);
    out.seconds = ticks * DT;
    return out;
}

constexpr Goal GOALS[] = {
    {GoalKind::FORWARD, 1.0f, 0, 0, 1},      {GoalKind::FORWARD, 0.95f, 0, 0, 0.5f},
    {GoalKind::FORWARD, -0.6f, 0, 0, 1},     {GoalKind::FORWARD, 0.1f, 0, 0, 1},
    {GoalKind::FORWARD, 0.03f, 0, 0, 1},     {GoalKind::SIDEWAYS, 1.05f, 0, 0, 1},
    {GoalKind::SIDEWAYS, -0.5f, 0, 0, 0.5f}, {GoalKind::TURN, 0, 90 * DEG, 0, 1},
    {GoalKind::TURN, 0, -70 * DEG, 0, 0.5f}, {GoalKind::TURN, 0, 10 * DEG, 0, 1},
    {GoalKind::ARC, 0, 90 * DEG, 0.5f, 1},   {GoalKind::ARC, 0, -60 * DEG, 0.6f, 0.5f},
};

// Walks every goal and returns how many passes it took beyond one each.
int assertReached(const char *name, const Load &load, float leastRate, float mostRate) {
    int corrective = 0;
    float least = 9, most = 0;
    for (const Goal &goal : GOALS) {
        const Outcome end = walkGoal(goal, load);
        const float side = std::copysign(1.0f, goal.angle);
        const bool arc = goal.kind == GoalKind::ARC, turn = goal.kind == GoalKind::TURN;
        const float right = goal.kind == GoalKind::SIDEWAYS ? goal.distance
                            : arc                           ? -side * goal.radius * (1 - std::cos(goal.angle))
                                                            : 0;
        const float forward = goal.kind == GoalKind::FORWARD ? goal.distance
                              : arc                          ? goal.radius * std::sin(std::fabs(goal.angle))
                                                             : 0;
        const float off = std::hypot(end.right - right, end.forward - forward);
        char msg[200];
        std::snprintf(msg, sizeof(msg),
                      "%s, kind %d, %.2f m %.0f deg at %.1f: state %d, %u passes, %.1f mm and %.2f deg off, %.1f s, "
                      "rate %.2f to %.2f",
                      name, (int)goal.kind, goal.distance, goal.angle / DEG, goal.speed, (int)end.status.state,
                      (unsigned)end.status.passes, off * 1000, (end.turned - goal.angle) / DEG, end.seconds,
                      end.leastRate, end.mostRate);
        TEST_ASSERT_EQUAL_MESSAGE(socket_message_GoalState_GOAL_REACHED, end.status.state, msg);
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(GoalController::REACHED_RAD, goal.angle, end.turned, msg);
        if (!turn) TEST_ASSERT_LESS_OR_EQUAL_FLOAT_MESSAGE(arc ? GoalController::ARC_REACHED_M : 0.0224f, off, msg);
        if (!turn && !arc)
            TEST_ASSERT_FLOAT_WITHIN_MESSAGE(GoalController::REACHED_M, goal.distance,
                                             goal.kind == GoalKind::FORWARD ? end.forward : end.right, msg);
        corrective += static_cast<int>(end.status.passes) - 1;
        least = std::min(least, end.leastRate);
        most = std::max(most, end.mostRate);
    }
    // The load did to the step rate what the case is about.
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.011f, leastRate, least, name);
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.011f, mostRate, most, name);
    return corrective;
}

} // namespace

void setUp() {}
void tearDown() { held.reset(); }

void test_every_kind_of_goal_is_reached_in_one_pass_at_the_full_step_rate() {
    TEST_ASSERT_LESS_OR_EQUAL_INT(1, assertReached("no limit", nullptr, 1, 1));
}

void test_a_goal_is_reached_while_the_step_rate_rises() {
    TEST_ASSERT_LESS_OR_EQUAL_INT(1, assertReached("rising", [](float) { return CALM_MA; }, 0.4f, 1));
}

void test_a_goal_is_reached_at_the_least_step_rate() {
    TEST_ASSERT_LESS_OR_EQUAL_INT(1, assertReached("held down", [](float) { return 17500; }, 0.4f, 0.4f));
}

void test_a_goal_is_reached_while_the_step_rate_falls() {
    // Up in the first seconds and down in steps from then on, the approach of the longer goals and their stop included.
    const Load load = [](float t) { return t > 3.6f && std::fmod(t, 0.8f) < 0.01f ? 18000 : CALM_MA; };
    TEST_ASSERT_LESS_OR_EQUAL_INT(1, assertReached("falling", load, 0.4f, 1));
}

void test_a_goal_walks_in_no_other_gait() {
    VirtualRobot &robot = standingRobot();
    const Goal goal {GoalKind::FORWARD, 0.5f, 0, 0, 1};
    for (int gait = 0; gait <= (int)GaitType::SPRINT; ++gait)
        TEST_ASSERT_EQUAL_INT(gait == (int)GaitType::WALK ? 202 : 422, robot.goalMove(goal, {}, (GaitType)gait));
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_every_kind_of_goal_is_reached_in_one_pass_at_the_full_step_rate);
    RUN_TEST(test_a_goal_is_reached_while_the_step_rate_rises);
    RUN_TEST(test_a_goal_is_reached_at_the_least_step_rate);
    RUN_TEST(test_a_goal_is_reached_while_the_step_rate_falls);
    RUN_TEST(test_a_goal_walks_in_no_other_gait);
    return UNITY_END();
}
