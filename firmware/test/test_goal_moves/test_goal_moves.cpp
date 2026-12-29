// MotionService's goal moves through the virtual robot (firmware/host/virtual_robot.h): a goal walks the classic gait
// on its own sticks and odometry, and what an operator, a script or a transport does meanwhile ends it or leaves it
// alone (docs/superpowers/specs/2026-10-17-goal-moves-design.md).

#define USE_POLICY 1
#define USE_MPU6050 1

#include <unity.h>
#include <pb_encode.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <functional>
#include <memory>
#include <vector>
#include <communication/comm_base.hpp>
#include <gait_speed.h>
#include <imu_frame.h>
#include <virtual_robot.h>
#include <event_bus.h>

namespace {

constexpr int TICKS_PER_SECOND = 200;
constexpr float DT = 1.0f / TICKS_PER_SECOND;
constexpr int COMMAND_PERIOD_TICKS = 4; // the app's 20 ms stick period
constexpr float TWO_PI = 2 * PI_F;
constexpr float DEG = PI_F / 180;
constexpr float GOAL_LIMIT_S = 40;

int ticksFor(float seconds) { return static_cast<int>(std::lround(seconds * TICKS_PER_SECOND)); }

Goal forward(float metres, float speed = 0.5f) { return {GoalKind::FORWARD, metres, 0, 0, speed}; }
Goal turn(float angle, float speed = 0.5f) { return {GoalKind::TURN, 0, angle, 0, speed}; }
Goal arc(float radius, float angle, float speed = 0.5f) { return {GoalKind::ARC, 0, angle, radius, speed}; }

// The style's posture and stride; its sticks are the goal's own.
CommandMsg style(float s1 = 0, float h = 0, float fd = 0, float stride = 0) {
    return {0, 0, 0, 0, h, 0, s1, fd, stride};
}

// The pose `end` reached from `start`, in the frame the robot faced at `start`.
OdometryEstimate relative(const OdometryEstimate &start, const OdometryEstimate &end) {
    const float dx = end.x - start.x, dy = end.y - start.y, c = std::cos(start.yaw), s = std::sin(start.yaw);
    return {.x = c * dx + s * dy,
            .y = -s * dx + c * dy,
            .yaw = std::remainder(end.yaw - start.yaw, TWO_PI),
            .kinematicYaw = std::remainder(end.kinematicYaw - start.kinematicYaw, TWO_PI),
            .distance = end.distance - start.distance};
}

bool running(GoalState s) { return s == GoalState::SETTLING || s == GoalState::RUNNING; }

// The robot as a script finds it on the floor: its feet do not slip, so its DMP's yaw is the turn its feet made. Every
// goal status pushed is recorded.
struct Rig {
    VirtualRobot robot;
    std::vector<socket_message_GoalStatus> pushes;
    GoalStatusBus::Handle listener =
        GoalStatusBus::subscribe([this](const socket_message_GoalStatus &s) { pushes.push_back(s); });

    int ticks = 0;

    void tick() {
        ++ticks;
        Peripherals::Imu imu;
        imu.rpyRad[2] = imu_frame::YAW_SIGN * robot.odometry().kinematicYaw;
        robot.setImu(imu);
        robot.tick();
    }

    void run(float seconds) {
        for (int t = 0; t < ticksFor(seconds); ++t) tick();
    }

    GoalState state() const { return static_cast<GoalState>(robot.goalStatus().state); }

    // Ticks until the goal ends, `before` called ahead of each tick with its number; returns the ticks run.
    int runGoal(const std::function<void(int)> &before = {}) {
        int t = 0;
        for (; t < ticksFor(GOAL_LIMIT_S) && running(state()); ++t) {
            if (before) before(t);
            tick();
        }
        return t;
    }

    // Runs while the goal is in `phase`, at most `seconds`.
    void runWhile(GoalState phase, float seconds = GOAL_LIMIT_S) {
        for (int t = 0; t < ticksFor(seconds) && state() == phase; ++t) tick();
    }

    float largestStep(float seconds) {
        float previous[18], largest = 0;
        std::copy_n(robot.angles(), 18, previous);
        for (int t = 0; t < ticksFor(seconds); ++t) {
            tick();
            for (int j = 0; j < 18; ++j) largest = std::max(largest, std::fabs(robot.angles()[j] - previous[j]));
            std::copy_n(robot.angles(), 18, previous);
        }
        return largest;
    }
};

// One rig at a time, as one VirtualRobot exists at a time. A failed assertion leaves its test without unwinding, so the
// rig is held here and deleted by the next rig or by tearDown, never left subscribed to the bus from a dead stack.
std::unique_ptr<Rig> currentRig;

Rig &newRig() {
    currentRig.reset();
    currentRig = std::make_unique<Rig>();
    return *currentRig;
}

void standUp(Rig &rig) {
    rig.robot.setMode(MOTION_STATE::STAND);
    rig.run(1.0f);
}

// Stood up, a 1 m forward goal accepted and walking.
void walkingForward(Rig &rig) {
    standUp(rig);
    TEST_ASSERT_EQUAL_INT(202, rig.robot.goalMove(forward(1.0f), style(), GaitType::TRI_GATE));
    rig.run(1.5f);
    TEST_ASSERT_EQUAL(GoalState::RUNNING, rig.state());
    TEST_ASSERT_GREATER_THAN_FLOAT(GAIT_STRIDE_DEADBAND_MM, rig.robot.gaitCommand().step_y);
}

// Standing at rest with no cadence left: the gait is still and so is every joint, and nothing would step it again. A
// goal is judged once every foot is within FEET_AT_REST_MM of its place, which a stop that ends with every foot down
// near it reaches on the first tick of the ease home, so the whole ease is let run first. The stillness is watched
// for a quarter of a second, which ends before a dead-man stop after the goal (its link times out 0.6 s on) moves a
// joint.
void assertAtRest(Rig &rig) {
    rig.run(FEET_EASE_S);
    const gait_state_t &live = rig.robot.gaitState(), &target = rig.robot.gaitCommand();
    TEST_ASSERT_FALSE(gaitIsCommanded(live));
    TEST_ASSERT_EQUAL_FLOAT(0, live.phase_rate);
    TEST_ASSERT_EQUAL_FLOAT(0, target.step_x);
    TEST_ASSERT_EQUAL_FLOAT(0, target.step_y);
    TEST_ASSERT_EQUAL_FLOAT(0, target.step_angle);
    TEST_ASSERT_EQUAL_FLOAT(0, target.phase_rate);
    TEST_ASSERT_LESS_THAN_FLOAT(1e-3f, rig.largestStep(0.25f));
}

// The longest stroke a goal lets its walk take along its axis is what remains of it from its rest pose, so no step
// carries the robot past the target: in mm forward or sideways, in rad for a turn, and in rad of turn for an arc, by
// the angle its position has left to sweep about the arc's centre. Never less than the least stroke the gait steps
// (its deadband), or the gait would stop short with the goal still running.
void test_a_goal_strides_no_further_than_what_remains() {
    struct Case {
        Goal goal;
        int axis;
        float full; // the cap at the start
        OdometryEstimate along;
        float left; // the cap there
        OdometryEstimate close;
        float least; // the cap within a deadband of the target
    };
    OdometryEstimate ahead {}, right {}, turned {}, nearlyAhead {}, nearlyRight {}, nearlyTurned {};
    ahead.y = 0.9f;
    right.x = 0.25f;
    turned.yaw = 1.0f;
    nearlyAhead.y = 0.9995f;
    nearlyRight.x = 0.2999f;
    nearlyTurned.yaw = 90 * DEG - 0.001f;
    // On a left arc of 0.5 m, swept `angle` about its centre and facing along it.
    const auto onArc = [](float angle) {
        OdometryEstimate p {};
        p.x = -0.5f * (1 - std::cos(angle));
        p.y = 0.5f * std::sin(angle);
        p.yaw = angle;
        return p;
    };
    const Case cases[] = {
        {forward(1.0f), 0, 1000.0f, ahead, 100.0f, nearlyAhead, GAIT_STRIDE_DEADBAND_MM},
        {{GoalKind::SIDEWAYS, 0.3f, 0, 0, 0.5f}, 1, 300.0f, right, 50.0f, nearlyRight, GAIT_STRIDE_DEADBAND_MM},
        {turn(90 * DEG), 2, 90 * DEG, turned, 90 * DEG - 1.0f, nearlyTurned, GAIT_YAW_DEADBAND_RAD},
        {{GoalKind::ARC, 0, 90 * DEG, 0.5f, 0.5f},
         2,
         90 * DEG,
         onArc(1.0f),
         90 * DEG - 1.0f,
         onArc(90 * DEG - 0.001f),
         GAIT_YAW_DEADBAND_RAD}};
    for (const Case &c : cases) {
        GoalController controller;
        controller.start(c.goal, {}, 300.0f, 2.0f);
        TEST_ASSERT_EQUAL(c.axis, controller.strokeCap().axis);
        TEST_ASSERT_FLOAT_WITHIN(1e-3f * c.full, c.full, controller.strokeCap().limit);
        controller.update(c.along, false, 0.005f);
        TEST_ASSERT_FLOAT_WITHIN(1e-3f * c.full, c.left, controller.strokeCap().limit);
        controller.update(c.close, false, 0.005f);
        TEST_ASSERT_EQUAL_FLOAT(c.least, controller.strokeCap().limit);
    }
}

// The slow gaits' goals at half speed, whose approach the stroke cap shortens most: each reaches its target. With the
// cap drawn down to what remains, under the gait's deadband the gait stopped short of the target with the goal still
// running, until it timed out (WAVE stopped 1.6 mm short of 5 cm).
void test_the_slow_gaits_reach_their_goals_at_half_speed() {
    for (const GaitType gait : {GaitType::WAVE, GaitType::RIPPLE}) {
        for (const Goal &goal : {forward(0.05f), forward(0.2f), Goal {GoalKind::SIDEWAYS, 0.3f, 0, 0, 0.5f}}) {
            Rig &rig = newRig();
            standUp(rig);
            const OdometryEstimate start = rig.robot.odometry();
            TEST_ASSERT_EQUAL_INT(202, rig.robot.goalMove(goal, style(), gait));
            rig.runGoal();
            const OdometryEstimate end = relative(start, rig.robot.odometry());
            const bool sideways = goal.kind == GoalKind::SIDEWAYS;
            char msg[120];
            std::snprintf(msg, sizeof(msg), "gait %d %s %.2f: state %d, %u passes, at %.4f %.4f", (int)gait,
                          sideways ? "sideways" : "forward", goal.distance, (int)rig.state(),
                          (unsigned)rig.robot.goalStatus().passes, end.x, end.y);
            TEST_ASSERT_EQUAL_MESSAGE(GoalState::REACHED, rig.state(), msg);
            TEST_ASSERT_FLOAT_WITHIN_MESSAGE(GoalController::REACHED_M, goal.distance, sideways ? end.x : end.y, msg);
        }
    }
}

// A slow gait's approach, its stroke capped to what remains at the short strokes' top cadence, slows in proportion to
// what remains, and so does its rest's advance per call: half that advance never exceeds the remainder before the cap
// reaches the deadband, and the pass arrives once its rest is within GoalController::ARRIVE_SLACK of the tolerance
// instead. WAVE's and RIPPLE's 90 deg turns at full speed took 5.8 s on this rig (2026-11-03), and 6.8 s and 6.9 s
// arriving on the rest's advance alone; 6.2 s holds them with 0.4 s to spare.
void test_a_slow_gaits_turn_arrives_within_its_tolerance_without_crawling() {
    for (const GaitType gait : {GaitType::WAVE, GaitType::RIPPLE}) {
        Rig &rig = newRig();
        standUp(rig);
        const OdometryEstimate start = rig.robot.odometry();
        TEST_ASSERT_EQUAL_INT(202, rig.robot.goalMove(turn(90 * DEG, 1.0f), style(), gait));
        const float seconds = static_cast<float>(rig.runGoal()) / TICKS_PER_SECOND;
        const OdometryEstimate end = relative(start, rig.robot.odometry());
        char msg[100];
        std::snprintf(msg, sizeof(msg), "gait %d: %.2f s, %u passes, at %.2f deg", (int)gait, seconds,
                      (unsigned)rig.robot.goalStatus().passes, end.yaw / DEG);
        TEST_ASSERT_EQUAL_MESSAGE(GoalState::REACHED, rig.state(), msg);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, rig.robot.goalStatus().passes, msg);
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(GoalController::REACHED_RAD, 90 * DEG, end.yaw, msg);
        TEST_ASSERT_LESS_THAN_FLOAT_MESSAGE(6.2f, seconds, msg);
    }
}

// A transport's client registry as transport_setup.cpp wires it: a client that leaves is reported with its adapter and
// id.
class FakeAdapter : public CommAdapterBase {
  public:
    bool hasClient() const override { return true; }
    void leave(int id) { removeClient(id); }
    // A ping from client `id`, as any client's keep-alive arrives.
    void ping(int id) {
        socket_message_Message msg = socket_message_Message_init_zero;
        msg.which_message = socket_message_Message_pingmsg_tag;
        uint8_t frame[16];
        pb_ostream_t stream = pb_ostream_from_buffer(frame, sizeof(frame));
        TEST_ASSERT_TRUE(pb_encode(&stream, socket_message_Message_fields, &msg));
        handleIncoming(frame, stream.bytes_written, id);
    }

  protected:
    bool send(const uint8_t *, size_t, int) override { return true; }
};

// A goal walked from a stand to its end: every tick's joint angles, and the body height the walk held at the end.
struct GoalRun {
    std::vector<std::array<float, 18>> angles;
    float bodyHeight;
};

GoalRun walkGoal(const Goal &goal, const CommandMsg &style, const std::function<void(Rig &, int)> &before = {}) {
    Rig &rig = newRig();
    standUp(rig);
    TEST_ASSERT_EQUAL_INT(202, rig.robot.goalMove(goal, style, GaitType::TRI_GATE));
    GoalRun run;
    rig.runGoal([&](int t) {
        if (before) before(rig, t);
        run.angles.emplace_back();
        std::copy_n(rig.robot.angles(), 18, run.angles.back().begin());
    });
    TEST_ASSERT_EQUAL(GoalState::REACHED, rig.state());
    run.bodyHeight = rig.robot.bodyCommand().zm;
    // The IMU read and the angles' publish run on process-wide timers (EXECUTE_EVERY_N_MS, 25 and 20 ms): a run that
    // ends on a whole period of both leaves the next one starting in the same phase.
    while (rig.ticks % 20 != 0) rig.tick();
    return run;
}

void assertSameWalk(const GoalRun &expected, const GoalRun &actual) {
    TEST_ASSERT_GREATER_THAN(ticksFor(2), expected.angles.size());
    TEST_ASSERT_EQUAL(expected.angles.size(), actual.angles.size());
    for (size_t t = 0; t < expected.angles.size(); ++t)
        TEST_ASSERT_EQUAL_FLOAT_ARRAY(expected.angles[t].data(), actual.angles[t].data(), 18);
}

} // namespace

void setUp() { host_bus::resetAll(); }
// The rig and the IMU stand-in are process-wide, so a test must not hand them on, even when it fails.
void tearDown() {
    currentRig.reset();
    Peripherals::setImu({});
}

// From a stand, the goal enters WALK through a mode request, walks 1 m on the odometry and ends standing at rest.
void test_a_forward_goal_walks_one_metre_and_ends_at_rest() {
    Rig &rig = newRig();
    standUp(rig);
    std::vector<ModeMsg> modes;
    auto modeListener = EventBus<ModeMsg>::subscribe([&modes](const ModeMsg &m) { modes.push_back(m); });
    const OdometryEstimate start = rig.robot.odometry();
    TEST_ASSERT_EQUAL_INT(202, rig.robot.goalMove(forward(1.0f), style(), GaitType::TRI_GATE));
    const int ticks = rig.runGoal();
    TEST_ASSERT_EQUAL(GoalState::REACHED, rig.state());
    TEST_ASSERT_EQUAL(MOTION_STATE::WALK, rig.robot.mode());
    TEST_ASSERT_TRUE(std::any_of(modes.begin(), modes.end(), [](const ModeMsg &m) {
        return m.mode == MOTION_STATE::WALK && m.kind == ModeMsgKind::REQUEST;
    }));
    const OdometryEstimate end = rig.robot.odometry();
    const OdometryEstimate walked = relative(start, end);
    TEST_ASSERT_FLOAT_WITHIN(GoalController::REACHED_M, 1.0f, walked.y);
    TEST_ASSERT_FLOAT_WITHIN(GoalController::CROSS_REACHED_M, 0, walked.x);
    TEST_ASSERT_LESS_THAN_INT(ticksFor(20), ticks);
    const socket_message_GoalStatus status = rig.robot.goalStatus();
    TEST_ASSERT_EQUAL(socket_message_GoalKind_GOAL_FORWARD, status.kind);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, status.target);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, status.progress);
    TEST_ASSERT_EQUAL_FLOAT(end.x, status.x);
    TEST_ASSERT_EQUAL_FLOAT(end.y, status.y);
    TEST_ASSERT_EQUAL_FLOAT(end.yaw, status.yaw);
    assertAtRest(rig);
    TEST_ASSERT_EQUAL(MOTION_STATE::WALK, rig.robot.mode());
}

// A sideways goal is positive to the right, in the firmware's body frame; its stick is the lateral one.
void test_a_sideways_goal_walks_to_the_right() {
    Rig &rig = newRig();
    standUp(rig);
    const OdometryEstimate start = rig.robot.odometry();
    TEST_ASSERT_EQUAL_INT(202, rig.robot.goalMove({GoalKind::SIDEWAYS, 0.3f, 0, 0, 0.5f}, style(), GaitType::TRI_GATE));
    rig.runGoal();
    TEST_ASSERT_EQUAL(GoalState::REACHED, rig.state());
    const OdometryEstimate walked = relative(start, rig.robot.odometry());
    TEST_ASSERT_FLOAT_WITHIN(GoalController::REACHED_M, 0.3f, walked.x);
    TEST_ASSERT_FLOAT_WITHIN(GoalController::CROSS_REACHED_M, 0, walked.y);
    assertAtRest(rig);
}

void test_a_turn_goal_turns_90_degrees_in_place() {
    Rig &rig = newRig();
    standUp(rig);
    const OdometryEstimate start = rig.robot.odometry();
    TEST_ASSERT_EQUAL_INT(202, rig.robot.goalMove(turn(90 * DEG), style(), GaitType::TRI_GATE));
    rig.runGoal();
    TEST_ASSERT_EQUAL(GoalState::REACHED, rig.state());
    const OdometryEstimate turned = relative(start, rig.robot.odometry());
    TEST_ASSERT_FLOAT_WITHIN(GoalController::REACHED_RAD, 90 * DEG, turned.yaw);
    TEST_ASSERT_LESS_THAN_FLOAT(0.03f, std::hypot(turned.x, turned.y));
    assertAtRest(rig);
}

// A left arc of radius r through 90 deg ends r ahead and r left, facing left: 0.5 m, and a tight 0.15 m, on which the
// end tolerance of 3 cm allows 11 deg of the arc.
void test_an_arc_goal_ends_on_its_arc() {
    for (const float radius : {0.5f, 0.15f}) {
        Rig &rig = newRig();
        standUp(rig);
        const OdometryEstimate start = rig.robot.odometry();
        TEST_ASSERT_EQUAL_INT(202, rig.robot.goalMove(arc(radius, 90 * DEG), style(), GaitType::TRI_GATE));
        rig.runGoal();
        TEST_ASSERT_EQUAL(GoalState::REACHED, rig.state());
        const OdometryEstimate end = relative(start, rig.robot.odometry());
        TEST_ASSERT_FLOAT_WITHIN(GoalController::REACHED_RAD, 90 * DEG, end.yaw);
        TEST_ASSERT_LESS_OR_EQUAL_FLOAT(GoalController::ARC_REACHED_M, std::hypot(end.x + radius, end.y - radius));
        assertAtRest(rig);
    }
}

// A left arc of 0.5 m through 90 deg in every classic gait, at full and half speed, ends on its arc. WAVE's ended 34 to
// 39 mm off with the 50.5 deg coxa, past ARC_REACHED_M, and 19 to 22 mm off with the 90 deg coxa while an arc was
// judged on its yaw; judged on its position's angle about the centre, it ends 10 to 18 mm off (2026-11-03).
void test_every_gait_ends_an_arc_on_it() {
    for (const GaitType gait : {GaitType::TRI_GATE, GaitType::BI_GATE, GaitType::WAVE, GaitType::RIPPLE}) {
        for (const float speed : {1.0f, 0.5f}) {
            Rig &rig = newRig();
            standUp(rig);
            const OdometryEstimate start = rig.robot.odometry();
            TEST_ASSERT_EQUAL_INT(202, rig.robot.goalMove(arc(0.5f, 90 * DEG, speed), style(), gait));
            rig.runGoal();
            const OdometryEstimate end = relative(start, rig.robot.odometry());
            const float off = std::hypot(end.x + 0.5f, end.y - 0.5f);
            char msg[120];
            std::snprintf(msg, sizeof(msg), "gait %d speed %.1f: state %d, %u passes, %.1f mm off the end, %.2f deg",
                          (int)gait, speed, (int)rig.state(), (unsigned)rig.robot.goalStatus().passes, off * 1000.0f,
                          (end.yaw - 90 * DEG) / DEG);
            TEST_ASSERT_FLOAT_WITHIN_MESSAGE(GoalController::REACHED_RAD, 90 * DEG, end.yaw, msg);
            TEST_ASSERT_EQUAL_MESSAGE(GoalState::REACHED, rig.state(), msg);
            TEST_ASSERT_LESS_OR_EQUAL_FLOAT_MESSAGE(GoalController::ARC_REACHED_M, off, msg);
        }
    }
}

// A fast goal slows over a zone that grows with its speed, so TRI and BI at full speed, BI near 630 mm/s, reach it
// within the tolerances as they do at half of it. A goal judges where a stop now would come to rest, walking the stop
// ahead on copies of the ramp, the gait and the odometry every 20 ms, so it centres its sticks on the call that
// stopping lands nearest the target and needs no corrective pass: each of 21 forward goals (0.90 to 1.10 m) and 21
// turns (70 to 110 deg) per classic gait at full and half speed ended in one pass on the msys2 host (2026-11-03),
// within 3.4 mm and 1.9 deg, and five of each are walked here. The pass count is held as a budget, at most one second
// pass among the ten goals of a gait and speed: another toolchain's float functions can move an arrival by one 20 ms
// call, about the 1.1 deg BI's full-speed turns have left, while a systematic return of corrective passes still fails;
// an arrival judged on a predicted coast took seven in TRI's ten at half speed. At a quarter of the speed the stop
// steps too slowly to move the feet off their stance and a corrective pass may walk on until a step has carried the
// robot to where the ease home sets it down, so only TRI's and BI's metre and right angle are walked, with no pass
// budget; WAVE's and RIPPLE's metre outlasts GOAL_LIMIT_S there. Returns the passes the goal took.
static int walkToTarget(GaitType gait, const Goal &goal) {
    Rig &rig = newRig();
    standUp(rig);
    const OdometryEstimate start = rig.robot.odometry();
    TEST_ASSERT_EQUAL_INT(202, rig.robot.goalMove(goal, style(), gait));
    rig.runGoal();
    const OdometryEstimate end = relative(start, rig.robot.odometry());
    const bool turning = goal.kind == GoalKind::TURN;
    char msg[140];
    std::snprintf(msg, sizeof(msg), "gait %d speed %.2f %s %.4f: %u passes, at %.4f %.4f %.4f", (int)gait, goal.speed,
                  turning ? "turn" : "forward", turning ? goal.angle : goal.distance,
                  (unsigned)rig.robot.goalStatus().passes, end.x, end.y, end.yaw);
    TEST_ASSERT_EQUAL_MESSAGE(GoalState::REACHED, rig.state(), msg);
    if (turning) {
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(GoalController::REACHED_RAD, goal.angle, end.yaw, msg);
    } else {
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(GoalController::REACHED_M, goal.distance, end.y, msg);
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(GoalController::CROSS_REACHED_M, 0, end.x, msg);
    }
    return static_cast<int>(rig.robot.goalStatus().passes);
}

void test_fast_and_slow_goals_reach_their_targets() {
    for (const GaitType gait : {GaitType::TRI_GATE, GaitType::BI_GATE, GaitType::WAVE, GaitType::RIPPLE}) {
        for (const float speed : {1.0f, 0.5f}) {
            int corrective = 0;
            for (int i = -10; i <= 10; i += 5) {
                corrective += walkToTarget(gait, forward(1 + 0.01f * i, speed)) - 1;
                corrective += walkToTarget(gait, turn((90 + 2 * i) * DEG, speed)) - 1;
            }
            char msg[60];
            std::snprintf(msg, sizeof(msg), "gait %d speed %.2f: %d corrective passes", (int)gait, speed, corrective);
            TEST_ASSERT_LESS_OR_EQUAL_INT_MESSAGE(1, corrective, msg);
        }
    }
    for (const GaitType gait : {GaitType::TRI_GATE, GaitType::BI_GATE}) {
        walkToTarget(gait, forward(1.0f, 0.25f));
        walkToTarget(gait, turn(90 * DEG, 0.25f));
    }
}

// A goal in the crab predicts its rest on the crab's feet, from the strokes the crab's envelope gives it, capped to
// what remains (test_stance holds the cap): its sideways walk, the crab's own axis, its turn and a short forward walk
// end in one pass at full and half speed, as the default stance's goals do. Measured 2026-11-03 on TRI and BI, five
// sideways targets (0.90 to 1.10 m), five turns (70 to 110 deg) and a forward 0.2 m per gait and speed ended in one
// pass, within 2.5 mm and 0.7 deg; an arrival judged on a predicted coast took three corrective passes in TRI's five
// sideways targets at half speed, and three in BI's. A prediction that eased home onto the default stance's feet ended
// TRI's 1.05 m at both speeds and its 0.95 m at half speed, and BI's 90 deg turn at full speed, TIMED_OUT, while TRI's
// 1.0 m still reached it. The pass count is held to the budget of test_fast_and_slow_goals_reach_their_targets, at most
// one second pass among a gait's eight goals here.
void test_a_goal_in_the_crab_ends_in_one_pass() {
    for (const GaitType gait : {GaitType::TRI_GATE, GaitType::BI_GATE}) {
        int corrective = 0;
        for (const float speed : {1.0f, 0.5f}) {
            for (const Goal &goal :
                 {Goal {GoalKind::SIDEWAYS, 0.95f, 0, 0, speed}, Goal {GoalKind::SIDEWAYS, 1.05f, 0, 0, speed},
                  turn(90 * DEG, speed), forward(0.2f, speed)}) {
                Rig &rig = newRig();
                standUp(rig);
                rig.robot.setStance(Stance::CRAB);
                rig.run(3.0f);
                TEST_ASSERT_EQUAL(Stance::CRAB, rig.robot.feetStance());
                const OdometryEstimate start = rig.robot.odometry();
                TEST_ASSERT_EQUAL_INT(202, rig.robot.goalMove(goal, style(), gait));
                rig.runGoal();
                const OdometryEstimate end = relative(start, rig.robot.odometry());
                char msg[120];
                std::snprintf(msg, sizeof(msg), "gait %d kind %d speed %.1f: state %d, %u passes, at %.4f %.4f %.4f",
                              (int)gait, (int)goal.kind, speed, (int)rig.state(),
                              (unsigned)rig.robot.goalStatus().passes, end.x, end.y, end.yaw);
                TEST_ASSERT_EQUAL_MESSAGE(GoalState::REACHED, rig.state(), msg);
                TEST_ASSERT_EQUAL_MESSAGE(Stance::CRAB, rig.robot.feetStance(), msg);
                switch (goal.kind) {
                    case GoalKind::SIDEWAYS:
                        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(GoalController::REACHED_M, goal.distance, end.x, msg);
                        break;
                    case GoalKind::TURN:
                        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(GoalController::REACHED_RAD, goal.angle, end.yaw, msg);
                        break;
                    default: TEST_ASSERT_FLOAT_WITHIN_MESSAGE(GoalController::REACHED_M, goal.distance, end.y, msg);
                }
                corrective += static_cast<int>(rig.robot.goalStatus().passes) - 1;
            }
        }
        char msg[60];
        std::snprintf(msg, sizeof(msg), "gait %d: %d corrective passes in the crab", (int)gait, corrective);
        TEST_ASSERT_LESS_OR_EQUAL_INT_MESSAGE(1, corrective, msg);
    }
}

// The remainder a metre's walk in MuJoCo leaves for its corrective pass, a centimetre or a few degrees. The classic
// gait keeps its full stroke at a slow stick and slows its cadence, so a stop from it ends cycling almost at once and
// eases the feet that just landed back home: predicted from a fixed share of the cadence, such a pass stopped on a
// coast that never came, three times over, and TRI's 12 mm walked 1.3 mm and TIMED OUT (measured 2026-10-17).
void test_a_goal_of_a_centimetre_or_a_few_degrees_reaches_it() {
    for (const GaitType gait : {GaitType::TRI_GATE, GaitType::BI_GATE}) {
        for (const Goal &goal : {forward(0.011f), forward(0.012f), forward(-0.012f), forward(0.02f), turn(4 * DEG),
                                 turn(-5 * DEG), Goal {GoalKind::SIDEWAYS, 0.012f, 0, 0, 0.5f}}) {
            Rig &rig = newRig();
            standUp(rig);
            const OdometryEstimate start = rig.robot.odometry();
            TEST_ASSERT_EQUAL_INT(202, rig.robot.goalMove(goal, style(), gait));
            rig.runGoal();
            const OdometryEstimate end = relative(start, rig.robot.odometry());
            char msg[120];
            std::snprintf(msg, sizeof(msg), "gait %d kind %d %.3f %.3f: %u passes, at %.4f %.4f %.4f", (int)gait,
                          (int)goal.kind, goal.distance, goal.angle, (unsigned)rig.robot.goalStatus().passes, end.x,
                          end.y, end.yaw);
            TEST_ASSERT_EQUAL_MESSAGE(GoalState::REACHED, rig.state(), msg);
            if (goal.kind == GoalKind::TURN)
                TEST_ASSERT_FLOAT_WITHIN_MESSAGE(GoalController::REACHED_RAD, goal.angle, end.yaw, msg);
            else
                TEST_ASSERT_FLOAT_WITHIN_MESSAGE(GoalController::REACHED_M, goal.distance,
                                                 goal.kind == GoalKind::FORWARD ? end.y : end.x, msg);
        }
    }
}

// The app's heartbeat, the facade's keep-alive and the ESP-NOW controller's centred packets carry a posture, a speed, a
// stride and a tilt of their own; during a goal none of it changes a single joint angle.
void test_centred_commands_during_a_goal_change_nothing() {
    const CommandMsg centred {0, 0, 0, 0.7f, -0.5f, -1, 1, 0.5f, -1};
    socket_message_ControllerInputData input = socket_message_ControllerInputData_init_zero;
    input.has_left = input.has_right = true;
    input.right.y = 0.7f;
    input.height = -0.5f;
    input.speed = -1;
    input.s1 = 1;
    input.feet_distance = 0.5f;
    input.stride = -1;
    const GoalRun quiet = walkGoal(forward(0.3f), style());
    const GoalRun heard = walkGoal(forward(0.3f), style(), [&](Rig &rig, int t) {
        if (t % COMMAND_PERIOD_TICKS != 0) return;
        if (t % (2 * COMMAND_PERIOD_TICKS) == 0)
            rig.robot.command(centred);
        else
            rig.robot.input(input);
    });
    assertSameWalk(quiet, heard);
}

// The handheld controller's frame, its axes as shares of full scale.
controller_packet_t handheldFrame(float lx, float ly, float rx = 0, float ry = 0) {
    const auto axis = [](float v) { return static_cast<int16_t>(std::lround(v * AXIS_FULL_SCALE)); };
    return {CONTROLLER_PACKET_VERSION, 0, axis(lx), axis(ly), axis(rx), axis(ry), 0};
}

// The handheld drives while it moves a stick (MotionInbox::HANDHELD_PRIORITY_MS): a goal asked for meanwhile is
// refused, 423, and leaves the robot as it was; once the handheld has been still for 600 ms a goal is taken.
void test_a_goal_is_refused_while_the_handheld_drives() {
    Rig &rig = newRig();
    standUp(rig);
    rig.robot.handheld(handheldFrame(0.3f, 0));
    rig.tick();
    TEST_ASSERT_EQUAL_INT(423, rig.robot.goalMove(forward(0.3f), style(), GaitType::TRI_GATE));
    rig.tick();
    TEST_ASSERT_EQUAL(GoalState::IDLE, rig.state());
    TEST_ASSERT_EQUAL(MOTION_STATE::STAND, rig.robot.mode());
    rig.robot.handheld(handheldFrame(0, 0));
    rig.run(0.6f);
    TEST_ASSERT_EQUAL_INT(202, rig.robot.goalMove(forward(0.3f), style(), GaitType::TRI_GATE));
}

// The handheld moving any axis ends a running goal and drives the walk at once, its tilt stick included, which a
// client's command may hold off centre without ending the goal.
void test_the_handheld_moving_a_stick_cancels_the_goal() {
    {
        Rig &rig = newRig();
        walkingForward(rig);
        rig.robot.handheld(handheldFrame(0, -0.5f));
        rig.tick();
        TEST_ASSERT_EQUAL(GoalState::CANCELLED, rig.state());
        rig.run(0.3f);
        TEST_ASSERT_LESS_THAN_FLOAT(-GAIT_STRIDE_DEADBAND_MM, rig.robot.gaitCommand().step_y);
    }
    Rig &rig = newRig();
    walkingForward(rig);
    rig.robot.handheld(handheldFrame(0, 0, 0, 0.5f));
    rig.tick();
    TEST_ASSERT_EQUAL(GoalState::CANCELLED, rig.state());
}

// A client walks and asks for a goal with its stick still off centre; once the goal is reached, the frames of a
// handheld switched on beside it walk no stale stick, whether they are dropped for the client's command in force or
// taken as the handheld's own centred commands.
void test_an_idle_handheld_after_a_goal_walks_no_stale_stick() {
    Rig &rig = newRig();
    standUp(rig);
    rig.robot.setMode(MOTION_STATE::WALK);
    rig.tick();
    rig.robot.command({0, 0.6f, 0, 0, 0, 0, 0, 0, 0});
    rig.run(0.2f);
    TEST_ASSERT_EQUAL_INT(202, rig.robot.goalMove(forward(0.15f), style(), GaitType::TRI_GATE));
    rig.runGoal();
    TEST_ASSERT_EQUAL(GoalState::REACHED, rig.state());
    for (int t = 0; t < ticksFor(3.0f); ++t) {
        if (t % 40 == 0) rig.robot.handheld(handheldFrame(0, 0));
        rig.tick();
        TEST_ASSERT_EQUAL_FLOAT(0, rig.robot.gaitCommand().step_y);
    }
}

// Any stick off centre, from any source, cancels the goal and walks as the operator asks at once.
void test_an_off_centre_stick_cancels_the_goal_and_drives_the_walk() {
    for (int axis = 0; axis < 3; ++axis) {
        Rig &rig = newRig();
        walkingForward(rig);
        CommandMsg stick {};
        (axis == 0 ? stick.lx : axis == 1 ? stick.ly : stick.rx) = axis == 1 ? -0.5f : 0.5f;
        rig.robot.command(stick);
        rig.tick();
        TEST_ASSERT_EQUAL(GoalState::CANCELLED, rig.state());
        rig.run(0.3f);
        TEST_ASSERT_EQUAL(GoalState::CANCELLED, rig.state());
        const gait_state_t &target = rig.robot.gaitCommand();
        if (axis == 0)
            TEST_ASSERT_GREATER_THAN_FLOAT(GAIT_STRIDE_DEADBAND_MM, target.step_x); // lx > 0 walks right
        else
            TEST_ASSERT_EQUAL_FLOAT(0, target.step_x);
        if (axis == 1)
            TEST_ASSERT_LESS_THAN_FLOAT(-GAIT_STRIDE_DEADBAND_MM, target.step_y);
        else
            TEST_ASSERT_EQUAL_FLOAT(0, target.step_y);
        if (axis == 2)
            TEST_ASSERT_LESS_THAN_FLOAT(-GAIT_YAW_DEADBAND_RAD, target.step_angle); // rx > 0 turns clockwise
        else
            TEST_ASSERT_EQUAL_FLOAT(0, target.step_angle);
    }
}

// A mode change cancels and the new mode stands the robot at rest; a request for the walk it is in changes no mode.
void test_a_mode_change_cancels_the_goal() {
    {
        Rig &rig = newRig();
        walkingForward(rig);
        rig.robot.setMode(MOTION_STATE::WALK);
        rig.run(0.5f);
        TEST_ASSERT_EQUAL(GoalState::RUNNING, rig.state());
    }
    Rig &rig = newRig();
    walkingForward(rig);
    rig.robot.setMode(MOTION_STATE::STAND);
    rig.tick();
    TEST_ASSERT_EQUAL(GoalState::CANCELLED, rig.state());
    TEST_ASSERT_EQUAL(MOTION_STATE::STAND, rig.robot.mode());
    rig.run(2.0f);
    TEST_ASSERT_EQUAL(GoalState::CANCELLED, rig.state());
    assertAtRest(rig);
}

// A gait asked for over the wire cancels, and the walk stops before it takes the gait; a selection of the gait already
// asked for is no change.
void test_a_gait_change_over_the_wire_cancels_the_goal() {
    {
        Rig &rig = newRig();
        walkingForward(rig);
        rig.robot.setGait(GaitType::TRI_GATE);
        rig.run(0.5f);
        TEST_ASSERT_EQUAL(GoalState::RUNNING, rig.state());
    }
    Rig &rig = newRig();
    walkingForward(rig);
    rig.robot.setGait(GaitType::BI_GATE);
    rig.tick();
    TEST_ASSERT_EQUAL(GoalState::CANCELLED, rig.state());
    rig.run(2.0f);
    TEST_ASSERT_EQUAL(GaitType::BI_GATE, rig.robot.gait());
    assertAtRest(rig);
}

// The gait a goal walks becomes the selection: a client sending it, as the app sends the gait it was shown, is no gait
// change.
void test_a_client_sending_the_goals_own_gait_keeps_the_goal() {
    Rig &rig = newRig();
    standUp(rig);
    TEST_ASSERT_EQUAL_INT(202, rig.robot.goalMove(forward(1.0f), style(), GaitType::BI_GATE));
    rig.run(1.5f);
    TEST_ASSERT_EQUAL(GoalState::RUNNING, rig.state());
    TEST_ASSERT_EQUAL(GaitType::BI_GATE, rig.robot.gait());
    rig.robot.setGait(GaitType::BI_GATE);
    rig.run(0.5f);
    TEST_ASSERT_EQUAL(GoalState::RUNNING, rig.state());
}

// The goal's own gait replaced the operator's as the selection, so the operator's gait, sent again, is a gait change
// and ends the goal.
void test_the_operators_earlier_gait_sent_during_a_goal_cancels_it() {
    Rig &rig = newRig();
    standUp(rig);
    TEST_ASSERT_EQUAL(GaitType::TRI_GATE, rig.robot.gait());
    TEST_ASSERT_EQUAL_INT(202, rig.robot.goalMove(forward(1.0f), style(), GaitType::BI_GATE));
    rig.run(1.5f);
    TEST_ASSERT_EQUAL(GoalState::RUNNING, rig.state());
    TEST_ASSERT_EQUAL(GaitType::BI_GATE, rig.robot.gait());
    rig.robot.setGait(GaitType::TRI_GATE);
    rig.tick();
    TEST_ASSERT_EQUAL(GoalState::CANCELLED, rig.state());
}

// AUTO picks the gait from the goal's own sticks and swaps it while the gait is at rest; that is no gait change.
void test_an_auto_swap_at_rest_does_not_cancel_the_goal() {
    Rig &rig = newRig();
    standUp(rig);
    TEST_ASSERT_EQUAL(GaitType::TRI_GATE, rig.robot.gait());
    TEST_ASSERT_EQUAL_INT(202, rig.robot.goalMove(forward(0.5f, 1.0f), style(), GaitType::AUTO));
    bool swappedWhileRunning = false;
    GaitType last = rig.robot.gait();
    GoalState lastState = rig.state();
    rig.runGoal([&](int) {
        swappedWhileRunning |=
            lastState == GoalState::RUNNING && rig.state() == GoalState::RUNNING && rig.robot.gait() != last;
        last = rig.robot.gait();
        lastState = rig.state();
    });
    TEST_ASSERT_TRUE(swappedWhileRunning);
    TEST_ASSERT_EQUAL(GoalState::REACHED, rig.state());
}

// The dead-man stop guards the operator's stick; a goal walks on with no command at all, in the posture of its style,
// after both the steering and the link timeouts would have stopped a walk.
void test_the_dead_man_timeout_does_not_stop_a_goal() {
    Rig &rig = newRig();
    standUp(rig);
    rig.robot.setMode(MOTION_STATE::WALK);
    rig.tick();
    rig.robot.command({0, 1, 0, 0, 0, 0, 0, 0});
    rig.run(0.2f);
    TEST_ASSERT_TRUE(gaitIsCommanded(rig.robot.gaitState()));
    // A raised body, which the dead-man's neutral posture would lower.
    float s1 = 0, h = 0.4f, fd = 0;
    clampPosture(s1, h, fd, Stance::DEFAULT);
    TEST_ASSERT_GREATER_THAN_FLOAT(0.1f, h);
    TEST_ASSERT_EQUAL_INT(202, rig.robot.goalMove(forward(0.6f, 0.3f), style(s1, h, fd), GaitType::TRI_GATE));
    rig.runWhile(GoalState::SETTLING);
    TEST_ASSERT_EQUAL(GoalState::RUNNING, rig.state());
    int runningTicks = 0;
    rig.runGoal([&](int) {
        runningTicks += rig.state() == GoalState::RUNNING;
        TEST_ASSERT_EQUAL_FLOAT(bodyHeightMm(h), rig.robot.bodyCommand().zm);
    });
    TEST_ASSERT_GREATER_THAN(ticksFor(2.5f), runningTicks);
    TEST_ASSERT_EQUAL(GoalState::REACHED, rig.state());
    assertAtRest(rig);
}

// The telemetry's dead-man flag follows the stop: a goal taken after the stop fired ends it, as a command would, the
// goal runs with it down, and once the goal ends a silent link stops the robot again after the 2 s link timeout.
void test_a_goal_ends_the_dead_man_stop_and_the_stop_returns_after_it() {
    Rig &rig = newRig();
    standUp(rig);
    rig.robot.setMode(MOTION_STATE::WALK);
    rig.tick();
    rig.robot.command({0, 1, 0, 0, 0, 0, 0, 0});
    rig.run(1.0f);
    TEST_ASSERT_TRUE(rig.robot.linkLost());
    TEST_ASSERT_EQUAL_INT(202, rig.robot.goalMove(forward(0.3f), style(), GaitType::TRI_GATE));
    rig.tick();
    TEST_ASSERT_FALSE(rig.robot.linkLost());
    rig.runGoal([&](int) { TEST_ASSERT_FALSE(rig.robot.linkLost()); });
    TEST_ASSERT_EQUAL(GoalState::REACHED, rig.state());
    int silent = 0;
    for (; silent < ticksFor(3.0f) && !rig.robot.linkLost(); ++silent) rig.tick();
    TEST_ASSERT_INT_WITHIN(1, ticksFor(2.0f), silent);
}

// The pose is a running goal's origin, so a reset is refused, and resets nothing, from the goal's acceptance until it
// ends; one after it is taken.
void test_an_odometry_reset_is_refused_while_a_goal_runs() {
    Rig &rig = newRig();
    standUp(rig);
    const OdometryEstimate start = rig.robot.odometry();
    TEST_ASSERT_EQUAL_INT(202, rig.robot.goalMove(forward(0.3f), style(), GaitType::TRI_GATE));
    TEST_ASSERT_FALSE(rig.robot.resetOdometry());
    rig.runWhile(GoalState::SETTLING);
    rig.run(1.0f);
    TEST_ASSERT_EQUAL(GoalState::RUNNING, rig.state());
    const float walked = relative(start, rig.robot.odometry()).y;
    TEST_ASSERT_GREATER_THAN_FLOAT(0.05f, walked);
    TEST_ASSERT_FALSE(rig.robot.resetOdometry());
    rig.tick();
    TEST_ASSERT_FLOAT_WITHIN(0.002f, walked, relative(start, rig.robot.odometry()).y);
    rig.runGoal();
    TEST_ASSERT_EQUAL(GoalState::REACHED, rig.state());
    TEST_ASSERT_FLOAT_WITHIN(GoalController::REACHED_M, 0.3f, relative(start, rig.robot.odometry()).y);
    TEST_ASSERT_TRUE(rig.robot.resetOdometry());
    rig.tick();
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0, rig.robot.odometry().y);
}

// A cancel mid-stride stops the walk through the stop ramp and leaves no cadence.
void test_a_cancelled_goal_stops_with_no_cadence_left() {
    Rig &rig = newRig();
    walkingForward(rig);
    rig.robot.goalCancel();
    rig.tick();
    TEST_ASSERT_EQUAL(GoalState::CANCELLED, rig.state());
    rig.run(2.0f);
    TEST_ASSERT_EQUAL(GoalState::CANCELLED, rig.state());
    TEST_ASSERT_EQUAL(MOTION_STATE::WALK, rig.robot.mode());
    assertAtRest(rig);
}

// A goal belongs to the client that asked for it, by transport and id. Another client leaving, on the same transport or
// with the same id on another, leaves it walking; its own leaving cancels it.
void test_the_owner_leaving_cancels_the_goal_and_another_client_leaving_does_not() {
    Rig &rig = newRig();
    // Each holds a Message and an encode buffer, some 4 KB: on the heap.
    const auto websocket = std::make_unique<FakeAdapter>(), serial = std::make_unique<FakeAdapter>();
    for (FakeAdapter *adapter : {websocket.get(), serial.get()})
        adapter->onClientGone([&rig](const CommAdapterBase *from, int id) { rig.robot.clientGone({from, id}); });
    websocket->onClientHeard([&rig](const CommAdapterBase *from, int id) { rig.robot.ownerHeard({from, id}); });
    standUp(rig);
    const GoalOwner owner {static_cast<const CommAdapterBase *>(websocket.get()), 7};
    TEST_ASSERT_EQUAL_INT(202, rig.robot.goalMove(forward(1.0f), style(), GaitType::TRI_GATE, owner));
    // The owner's keep-alive, as the facade sends it.
    const auto runHeard = [&](float seconds) {
        for (int t = 0; t < ticksFor(seconds); ++t) {
            if (t % ticksFor(0.2f) == 0) websocket->ping(7);
            rig.tick();
        }
    };
    runHeard(1.5f);
    TEST_ASSERT_EQUAL(GoalState::RUNNING, rig.state());
    websocket->leave(8);
    serial->leave(7);
    runHeard(0.5f);
    TEST_ASSERT_EQUAL(GoalState::RUNNING, rig.state());
    websocket->leave(7);
    rig.tick();
    TEST_ASSERT_EQUAL(GoalState::CANCELLED, rig.state());
    rig.run(2.0f);
    assertAtRest(rig);
}

// A USB serial port the script closed is not reported while the host still polls the bus, so an owner that sends
// nothing for OWNER_SILENCE_MS has gone. Its keep-alive every 0.2 s keeps the goal; another client's does not.
void test_an_owner_that_falls_silent_loses_its_goal() {
    Rig &rig = newRig();
    const auto serial = std::make_unique<FakeAdapter>();
    serial->onClientHeard([&rig](const CommAdapterBase *from, int id) { rig.robot.ownerHeard({from, id}); });
    standUp(rig);
    TEST_ASSERT_EQUAL_INT(202, rig.robot.goalMove(forward(1.0f), style(), GaitType::TRI_GATE,
                                                  {static_cast<const CommAdapterBase *>(serial.get()), 0}));
    for (int t = 0; t < ticksFor(4.0f); ++t) {
        if (t % ticksFor(0.2f) == 0) serial->ping(0);
        rig.tick();
    }
    TEST_ASSERT_EQUAL(GoalState::RUNNING, rig.state());
    // From here only another client speaks: 0.2 s after the owner's last ping, 1.7 s more leave it 1.9 s silent.
    for (int t = 0; t < ticksFor(1.7f); ++t) {
        if (t % ticksFor(0.2f) == 0) serial->ping(1);
        rig.tick();
    }
    TEST_ASSERT_EQUAL(GoalState::RUNNING, rig.state());
    rig.run(0.2f);
    TEST_ASSERT_EQUAL(GoalState::CANCELLED, rig.state());
    rig.run(2.0f);
    assertAtRest(rig);
}

// A goal asked for while TUNED walks on its last stick stops that walk, since TUNED steps on until a stop, and then
// walks its own gait; left walking, TUNED would never come to rest for the swap.
void test_a_goal_stops_a_tuned_walk_and_walks_its_own_gait() {
    Rig &rig = newRig();
    standUp(rig);
    rig.robot.setMode(MOTION_STATE::WALK);
    rig.robot.setGait(GaitType::TUNED);
    rig.tick();
    for (int t = 0; t < ticksFor(0.5f); ++t) {
        if (t % COMMAND_PERIOD_TICKS == 0) rig.robot.command({0, 0.5f, 0, 0, 0, 0, 0, 0});
        rig.tick();
    }
    TEST_ASSERT_EQUAL(GaitType::TUNED, rig.robot.gait());
    TEST_ASSERT_TRUE(gaitIsCommanded(rig.robot.gaitState()));
    const OdometryEstimate start = rig.robot.odometry();
    TEST_ASSERT_EQUAL_INT(202, rig.robot.goalMove(forward(0.3f), style(), GaitType::TRI_GATE));
    rig.runGoal();
    TEST_ASSERT_EQUAL(GoalState::REACHED, rig.state());
    TEST_ASSERT_EQUAL(GaitType::TRI_GATE, rig.robot.gait());
    // The goal's frame starts where TUNED came to rest, a short coast past `start`.
    TEST_ASSERT_LESS_THAN_FLOAT(0.5f, relative(start, rig.robot.odometry()).distance);
}

// The stance change and the body height a style settles into before the walk are no travel.
void test_settling_into_the_style_adds_no_travel() {
    Rig &rig = newRig();
    standUp(rig);
    const OdometryEstimate start = rig.robot.odometry();
    TEST_ASSERT_EQUAL_INT(202, rig.robot.goalMove(forward(0.2f), style(0, 0.3f, 0.6f), GaitType::TRI_GATE));
    float before[18];
    std::copy_n(rig.robot.angles(), 18, before);
    rig.runWhile(GoalState::SETTLING);
    TEST_ASSERT_EQUAL(GoalState::RUNNING, rig.state());
    float moved = 0;
    for (int j = 0; j < 18; ++j) moved = std::max(moved, std::fabs(rig.robot.angles()[j] - before[j]));
    TEST_ASSERT_GREATER_THAN_FLOAT(5.0f, moved);
    const OdometryEstimate settled = relative(start, rig.robot.odometry());
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0, settled.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0, settled.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0, settled.yaw);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0, settled.distance);
    rig.runGoal();
    TEST_ASSERT_EQUAL(GoalState::REACHED, rig.state());
}

// A style outside the walkable region walks exactly as the walkable posture the sliders' clamp gives it.
void test_an_unwalkable_style_is_clamped_like_the_sliders() {
    float s1 = 0, h = 1, fd = -1;
    TEST_ASSERT_FALSE(postureWalkable(s1, h, fd, Stance::DEFAULT));
    clampPosture(s1, h, fd, Stance::DEFAULT);
    TEST_ASSERT_TRUE(h > 0.1f && h < 1 && fd > -1 && fd < -0.1f);
    const GoalRun asked = walkGoal(forward(0.3f), style(0, 1, -1));
    const GoalRun clamped = walkGoal(forward(0.3f), style(s1, h, fd));
    assertSameWalk(clamped, asked);
    TEST_ASSERT_EQUAL_FLOAT(bodyHeightMm(h), asked.bodyHeight);
}

// TUNED has no speed envelope to walk a goal on; it is refused, and nothing changes.
void test_a_tuned_style_is_refused() {
    Rig &rig = newRig();
    standUp(rig);
    TEST_ASSERT_EQUAL_INT(422, rig.robot.goalMove(forward(0.3f), style(), GaitType::TUNED));
    rig.run(0.5f);
    TEST_ASSERT_EQUAL(MOTION_STATE::STAND, rig.robot.mode());
    TEST_ASSERT_EQUAL(GaitType::TRI_GATE, rig.robot.gait());
    TEST_ASSERT_EQUAL(GoalState::IDLE, rig.state());
    TEST_ASSERT_EQUAL_UINT32(0, rig.robot.goalStatus().id);
    TEST_ASSERT_EQUAL(0, rig.pushes.size());
}

// Only a stand or a classic walk takes a goal: not deactivated, idle, animating or walking the policy.
void test_a_goal_is_refused_unless_standing_or_walking() {
    for (const MOTION_STATE mode :
         {MOTION_STATE::DEACTIVATED, MOTION_STATE::IDLE, MOTION_STATE::ANIMATE, MOTION_STATE::WALK_NN}) {
        Rig &rig = newRig();
        standUp(rig);
        rig.robot.setMode(mode);
        rig.run(0.2f);
        TEST_ASSERT_EQUAL(mode, rig.robot.mode());
        TEST_ASSERT_EQUAL_INT(409, rig.robot.goalMove(forward(0.3f), style(), GaitType::TRI_GATE));
        rig.run(0.5f);
        TEST_ASSERT_EQUAL(mode, rig.robot.mode());
        TEST_ASSERT_EQUAL(GoalState::IDLE, rig.state());
        TEST_ASSERT_EQUAL(0, rig.pushes.size());
    }
}

// A script asks for a stand and waits until the robot reports it applied before it sends a goal, as Robot.stand() then
// move_forward() does through RealBackend.set_mode: that goal walks. A goal sent before the report, while the stand is
// only queued, finds the robot deactivated and is refused.
void test_a_goal_sent_once_the_stand_is_reported_walks_and_one_sent_before_is_refused() {
    Rig &rig = newRig();
    rig.tick();
    TEST_ASSERT_EQUAL(MOTION_STATE::DEACTIVATED, rig.robot.mode());
    std::vector<MOTION_STATE> reported;
    auto listener = EventBus<ModeMsg>::subscribe([&reported](const ModeMsg &m) {
        if (m.kind == ModeMsgKind::APPLIED) reported.push_back(m.mode);
    });
    rig.robot.setMode(MOTION_STATE::STAND);
    host_bus::drainAll();
    TEST_ASSERT_TRUE(reported.empty());
    TEST_ASSERT_EQUAL_INT(409, rig.robot.goalMove(forward(0.3f), style(), GaitType::TRI_GATE));
    for (int t = 0; t < 10 && reported.empty(); ++t) rig.tick();
    TEST_ASSERT_EQUAL_size_t(1, reported.size());
    TEST_ASSERT_EQUAL(MOTION_STATE::STAND, reported[0]);
    TEST_ASSERT_EQUAL_INT(202, rig.robot.goalMove(forward(0.3f), style(), GaitType::TRI_GATE));
    rig.runGoal();
    TEST_ASSERT_EQUAL(GoalState::REACHED, rig.state());
}

void test_a_malformed_goal_is_refused() {
    Rig &rig = newRig();
    standUp(rig);
    const float nan = std::nanf("");
    CommandMsg nanStyle = style();
    nanStyle.fd = nan;
    TEST_ASSERT_EQUAL_INT(400, rig.robot.goalMove(forward(0.3f, 0), style(), GaitType::TRI_GATE));
    TEST_ASSERT_EQUAL_INT(400, rig.robot.goalMove(forward(0.3f, 1.5f), style(), GaitType::TRI_GATE));
    TEST_ASSERT_EQUAL_INT(400, rig.robot.goalMove(forward(nan), style(), GaitType::TRI_GATE));
    TEST_ASSERT_EQUAL_INT(400, rig.robot.goalMove(forward(0), style(), GaitType::TRI_GATE));
    TEST_ASSERT_EQUAL_INT(400, rig.robot.goalMove(arc(0, 90 * DEG), style(), GaitType::TRI_GATE));
    TEST_ASSERT_EQUAL_INT(
        400, rig.robot.goalMove({static_cast<GoalKind>(9), 0.3f, 0.3f, 0.3f, 0.5f}, style(), GaitType::TRI_GATE));
    TEST_ASSERT_EQUAL_INT(400, rig.robot.goalMove(forward(0.3f), nanStyle, GaitType::TRI_GATE));
    TEST_ASSERT_EQUAL_INT(400, rig.robot.goalMove(forward(0.3f), style(), static_cast<GaitType>((int)LAST_GAIT + 1)));
    rig.run(0.5f);
    TEST_ASSERT_EQUAL(MOTION_STATE::STAND, rig.robot.mode());
    TEST_ASSERT_EQUAL(GoalState::IDLE, rig.state());
    TEST_ASSERT_EQUAL(0, rig.pushes.size());
}

// A goal asked for while another runs takes over: the one in progress ends cancelled and the new one walks.
void test_a_new_goal_replaces_the_one_in_progress() {
    Rig &rig = newRig();
    walkingForward(rig);
    const uint32_t first = rig.robot.goalStatus().id;
    TEST_ASSERT_EQUAL_INT(202, rig.robot.goalMove(turn(-45 * DEG), style(), GaitType::TRI_GATE));
    const uint32_t second = rig.robot.goalStatus().id;
    TEST_ASSERT_GREATER_THAN_UINT32(first, second);
    rig.runGoal();
    TEST_ASSERT_TRUE(std::any_of(rig.pushes.begin(), rig.pushes.end(), [first](const socket_message_GoalStatus &s) {
        return s.id == first && s.state == socket_message_GoalState_GOAL_CANCELLED;
    }));
    TEST_ASSERT_EQUAL_UINT32(second, rig.robot.goalStatus().id);
    TEST_ASSERT_EQUAL(GoalState::REACHED, rig.state());
}

// The status is pushed on every change of state and on every 5 % of progress, and on nothing else. A one-pass goal goes
// SETTLING (its posture), RUNNING, SETTLING (coming to rest) and REACHED, and its progress crosses each of the 20 steps
// once on the way up, never back. TRI's metre at half speed is such a goal.
void test_the_status_is_pushed_on_state_changes_and_every_5_percent() {
    Rig &rig = newRig();
    standUp(rig);
    TEST_ASSERT_EQUAL_INT(202, rig.robot.goalMove(forward(1.0f), style(), GaitType::TRI_GATE));
    const uint32_t id = rig.robot.goalStatus().id;
    rig.runGoal();
    TEST_ASSERT_EQUAL(GoalState::REACHED, rig.state());
    TEST_ASSERT_EQUAL_UINT32(1, rig.robot.goalStatus().passes);
    const auto step = [](float p) { return static_cast<int>(std::floor(p * 20)); };
    const std::vector<socket_message_GoalStatus> &pushes = rig.pushes;
    std::vector<int> states;
    int backs = 0;
    for (size_t i = 0; i < pushes.size(); ++i) {
        TEST_ASSERT_EQUAL_UINT32(id, pushes[i].id);
        if (states.empty() || states.back() != pushes[i].state) states.push_back(pushes[i].state);
        if (i > 0) backs += step(pushes[i].progress) < step(pushes[i - 1].progress);
    }
    const std::vector<int> expected {socket_message_GoalState_GOAL_SETTLING, socket_message_GoalState_GOAL_RUNNING,
                                     socket_message_GoalState_GOAL_SETTLING, socket_message_GoalState_GOAL_REACHED};
    TEST_ASSERT_TRUE(states == expected);
    // The progress is the furthest the predicted rest has come, which moves back and forth by a few millimetres within
    // each step: it never steps back.
    TEST_ASSERT_EQUAL_INT(0, backs);
    // At most four state changes and twenty steps up; a state change on a new step is one push for both.
    TEST_ASSERT_LESS_OR_EQUAL(4 + 20, pushes.size());
    for (int k = 0; k <= 20; ++k)
        TEST_ASSERT_TRUE(std::any_of(pushes.begin(), pushes.end(),
                                     [&](const socket_message_GoalStatus &s) { return step(s.progress) == k; }));
}

// They are the main board's, made for other legs than this build's.
void test_a_goal_in_another_robots_gait_is_refused_and_changes_nothing() {
    Rig &rig = newRig();
    TEST_ASSERT_TRUE(rig.robot.setGait(GaitType::WAVE));
    standUp(rig);
    for (const GaitType gait : {GaitType::WALK, GaitType::RUN, GaitType::SPRINT, GaitType::STEADY_RUN}) {
        TEST_ASSERT_EQUAL_INT(422, rig.robot.goalMove(forward(0.3f), style(), gait));
        rig.run(0.5f);
        TEST_ASSERT_EQUAL_INT((int)GaitType::WAVE, (int)rig.robot.gait());
        TEST_ASSERT_EQUAL_INT((int)MOTION_STATE::STAND, (int)rig.robot.mode());
    }
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_a_forward_goal_walks_one_metre_and_ends_at_rest);
    RUN_TEST(test_a_sideways_goal_walks_to_the_right);
    RUN_TEST(test_a_turn_goal_turns_90_degrees_in_place);
    RUN_TEST(test_an_arc_goal_ends_on_its_arc);
    RUN_TEST(test_fast_and_slow_goals_reach_their_targets);
    RUN_TEST(test_a_goal_in_the_crab_ends_in_one_pass);
    RUN_TEST(test_a_goal_of_a_centimetre_or_a_few_degrees_reaches_it);
    RUN_TEST(test_centred_commands_during_a_goal_change_nothing);
    RUN_TEST(test_an_off_centre_stick_cancels_the_goal_and_drives_the_walk);
    RUN_TEST(test_a_goal_is_refused_while_the_handheld_drives);
    RUN_TEST(test_the_handheld_moving_a_stick_cancels_the_goal);
    RUN_TEST(test_an_idle_handheld_after_a_goal_walks_no_stale_stick);
    RUN_TEST(test_a_mode_change_cancels_the_goal);
    RUN_TEST(test_a_gait_change_over_the_wire_cancels_the_goal);
    RUN_TEST(test_a_client_sending_the_goals_own_gait_keeps_the_goal);
    RUN_TEST(test_the_operators_earlier_gait_sent_during_a_goal_cancels_it);
    RUN_TEST(test_an_auto_swap_at_rest_does_not_cancel_the_goal);
    RUN_TEST(test_the_dead_man_timeout_does_not_stop_a_goal);
    RUN_TEST(test_a_goal_ends_the_dead_man_stop_and_the_stop_returns_after_it);
    RUN_TEST(test_a_cancelled_goal_stops_with_no_cadence_left);
    RUN_TEST(test_the_owner_leaving_cancels_the_goal_and_another_client_leaving_does_not);
    RUN_TEST(test_an_owner_that_falls_silent_loses_its_goal);
    RUN_TEST(test_a_goal_stops_a_tuned_walk_and_walks_its_own_gait);
    RUN_TEST(test_settling_into_the_style_adds_no_travel);
    RUN_TEST(test_an_unwalkable_style_is_clamped_like_the_sliders);
    RUN_TEST(test_a_tuned_style_is_refused);
    RUN_TEST(test_a_goal_is_refused_unless_standing_or_walking);
    RUN_TEST(test_a_goal_sent_once_the_stand_is_reported_walks_and_one_sent_before_is_refused);
    RUN_TEST(test_a_malformed_goal_is_refused);
    RUN_TEST(test_a_new_goal_replaces_the_one_in_progress);
    RUN_TEST(test_a_goal_strides_no_further_than_what_remains);
    RUN_TEST(test_the_slow_gaits_reach_their_goals_at_half_speed);
    RUN_TEST(test_a_slow_gaits_turn_arrives_within_its_tolerance_without_crawling);
    RUN_TEST(test_every_gait_ends_an_arc_on_it);
    RUN_TEST(test_the_status_is_pushed_on_state_changes_and_every_5_percent);
    RUN_TEST(test_an_odometry_reset_is_refused_while_a_goal_runs);
    RUN_TEST(test_a_goal_in_another_robots_gait_is_refused_and_changes_nothing);
    return UNITY_END();
}
