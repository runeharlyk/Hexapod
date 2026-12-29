// Host tests of the main board's robot, whose legs are drawn and not built (leg_design.h): its geometry against the
// feet the CAD places, and the firmware's motion on it (firmware/host/virtual_robot.h).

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
#include <settings/servo_settings.h>
#include <virtual_robot.h>

namespace {

// A pose of the CAD's assembly (cad/robot.json of the main-board record, 2026-12-24): the joints it was drawn with, and
// where that puts each foot's centre, in mm from the body's middle at the height of the femur axes.
struct CadPose {
    const char *name;
    float angles[18];
    float feet[6][3];
};
constexpr CadPose CAD_POSES[] = {
    {"test",
     {-20, -10, -50, -13, 1, -63, -6, 12, -76, 1, 23, -89, 8, 34, -102, 15, 45, -115},
     {{221.5112f, 158.2768f, -97.0325f},
      {241.3429f, -37.2489f, -82.3966f},
      {181.3481f, -220.4863f, -67.7129f},
      {-186.7457f, 200.4910f, -53.5747f},
      {-220.6733f, -19.7703f, -40.5511f},
      {-142.6599f, -213.5102f, -29.1667f}}},
    {"standing",
     {0, 25, -115, 0, 25, -115, 0, 25, -115, 0, 25, -115, 0, 25, -115, 0, 25, -115},
     {{152.5938f, 179.8349f, -59.0774f},
      {193.0362f, 0, -59.0774f},
      {152.5938f, -179.8349f, -59.0774f},
      {-152.5938f, 179.8349f, -59.0774f},
      {-193.0362f, 0, -59.0774f},
      {-152.5938f, -179.8349f, -59.0774f}}},
};

BodyStateMsg levelBody() {
    BodyStateMsg body {};
    for (auto &foot : body.feet) foot[3] = 1;
    return body;
}

// Held here and deleted by the next one or by tearDown: a failed assertion jumps out of a test past its destructors.
std::unique_ptr<VirtualRobot> held;
VirtualRobot &freshRobot() {
    held.reset();
    held = std::make_unique<VirtualRobot>();
    return *held;
}

void run(VirtualRobot &robot, float seconds, const CommandMsg *stick = nullptr) {
    for (int t = 0; t < static_cast<int>(seconds * 200); ++t) {
        if (stick && t % 4 == 0) robot.command(*stick);
        robot.tick();
    }
}

} // namespace

void setUp() {}
void tearDown() { held.reset(); }

void test_the_joints_of_the_cads_feet_are_the_cads_joints() {
    Kinematics kinematics;
    for (const CadPose &pose : CAD_POSES) {
        BodyStateMsg body = levelBody();
        for (int leg = 0; leg < 6; ++leg) std::copy_n(pose.feet[leg], 3, body.feet[leg]);
        float angles[18];
        kinematics.inverseKinematics(body, angles);
        for (int j = 0; j < 18; ++j) {
            char msg[40];
            std::snprintf(msg, sizeof(msg), "%s, joint %d", pose.name, j);
            TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.01f, pose.angles[j], angles[j], msg);
        }
    }
}

void test_it_stands_as_the_cad_stands() {
    VirtualRobot &robot = freshRobot();
    robot.setMode(MOTION_STATE::STAND);
    run(robot, 5.5f);
    TEST_ASSERT_EQUAL_INT((int)MOTION_STATE::STAND, (int)robot.mode());
    for (int j = 0; j < 18; ++j) TEST_ASSERT_FLOAT_WITHIN(0.2f, CAD_POSES[1].angles[j], robot.servoAngles()[j]);
}

void test_it_sits_down_onto_its_belly_before_it_goes_limp() {
    VirtualRobot &robot = freshRobot();
    robot.setMode(MOTION_STATE::STAND);
    run(robot, 5.5f);
    robot.sitDown();
    for (int t = 0; t < 1000 && robot.mode() != MOTION_STATE::DEACTIVATED; ++t) robot.tick();
    TEST_ASSERT_EQUAL_INT((int)MOTION_STATE::DEACTIVATED, (int)robot.mode());
    TEST_ASSERT_LESS_THAN_FLOAT(15.0f, -(robot.bodyState().feet[0][2] + robot.bodyState().zm));
}

// Half a stick on any axis, at the lowest and the highest stand, keeps every joint within its travel and the legs
// apart.
void test_half_a_stick_poses_the_stand_within_travel() {
    for (const float h : {-1.0f, 0.0f, 1.0f}) {
        for (int axis = 0; axis < 4; ++axis) {
            for (const float deflection : {-0.5f, 0.5f}) {
                VirtualRobot &robot = freshRobot();
                robot.setMode(MOTION_STATE::STAND);
                run(robot, 5);
                CommandMsg stick {0, 0, 0, 0, h, 0.5f, 0.5f, 0};
                float *const axes[] = {&stick.lx, &stick.ly, &stick.rx, &stick.ry};
                *axes[axis] = deflection;
                run(robot, 2, &stick);
                for (int j = 0; j < 18; ++j) TEST_ASSERT_FLOAT_WITHIN(0.01f, robot.angles()[j], robot.servoAngles()[j]);
                TEST_ASSERT_TRUE(legsClear(robot.servoAngles()));
            }
        }
    }
}

// Asked for in any way and in any mode, each is refused, and what it stands in or walks stays its own.
void test_it_refuses_the_first_robots_gaits_and_the_sprint() {
    const CommandMsg forward {0, 1, 0, 0, 0, 0, 0, 0};
    constexpr GaitType OWN[] = {GaitType::WALK, GaitType::RUN, GaitType::STEADY_RUN};
    for (const GaitType own : OWN) {
        for (const MOTION_STATE mode : {MOTION_STATE::STAND, MOTION_STATE::WALK}) {
            VirtualRobot &robot = freshRobot();
            robot.setMode(mode);
            TEST_ASSERT_TRUE(robot.setGait(own));
            run(robot, 4, &forward);
            TEST_ASSERT_EQUAL_INT((int)own, (int)robot.gait());
            for (int gait = 0; gait <= (int)LAST_GAIT; ++gait) {
                if (std::find(std::begin(OWN), std::end(OWN), (GaitType)gait) != std::end(OWN)) continue;
                TEST_ASSERT_FALSE(robot.setGait((GaitType)gait));
                // As the handheld's button does, past the check of a client's.
                EventBus<GaitMsg>::publish({(GaitType)gait});
                run(robot, 0.1f, &forward);
                TEST_ASSERT_EQUAL_INT((int)own, (int)robot.gait());
                GaitMsg reported {};
                TEST_ASSERT_TRUE(EventBus<GaitMsg>::peek(reported));
                TEST_ASSERT_EQUAL_INT((int)own, (int)reported.gait);
            }
            TEST_ASSERT_EQUAL_INT((int)mode, (int)robot.mode());
        }
    }
}

void test_it_refuses_the_policy_and_the_crab() {
    VirtualRobot &robot = freshRobot();
    robot.setMode(MOTION_STATE::STAND);
    run(robot, 5.5f);
    robot.setMode(MOTION_STATE::WALK_NN);
    run(robot, 0.5f);
    TEST_ASSERT_EQUAL_INT((int)MOTION_STATE::STAND, (int)robot.mode());
    robot.setStance(Stance::CRAB);
    run(robot, 1);
    TEST_ASSERT_EQUAL_INT((int)Stance::DEFAULT, (int)robot.stance());
    TEST_ASSERT_EQUAL_INT((int)GaitType::WALK, (int)robot.gait());
}

// As the checker and the player judge a clip, and as the robot's servos hold what it sends them.
void test_a_clips_pose_that_folds_a_knee_onto_its_coxa_is_marked_and_held() {
    Kinematics kinematics;
    const struct {
        float femur, asked, held;
    } cases[] = {{-65, -155, -140.6f}, {-50, -155, -145.4f}, {-20, -155, -155}, {-65, -140, -140}};
    for (const auto &c : cases) {
        anim::Pose pose {};
        for (auto &leg : pose.legs) leg = {true, {0, c.femur, c.asked}};
        float angles[18];
        const uint32_t mask = anim::poseToAngles(pose, kinematics, new_legs::STANCE, angles);
        for (int leg = 0; leg < 6; ++leg) {
            TEST_ASSERT_EQUAL((mask >> (leg * 3 + 2)) & 1, c.held != c.asked);
            TEST_ASSERT_FLOAT_WITHIN(0.01f, c.held, angles[leg * 3 + 2]);
        }
        ServoController servos;
        float sent[18];
        for (int j = 0; j < 18; ++j) sent[j] = pose.legs[j / 3].v[j % 3];
        servos.setAngles(sent, CoxaTravel::SERVO);
        for (int leg = 0; leg < 6; ++leg)
            TEST_ASSERT_FLOAT_WITHIN(0.01f, c.held, ServoController::output().angles[leg * 3 + 2]);
    }
}

void test_a_calibration_from_the_first_robot_is_refused() {
    const ServoSettings stored = ServoSettings_defaults();
    TEST_ASSERT_EQUAL_STRING("main-board", stored.robot);
    TEST_ASSERT_FALSE(ServoSettings_calibrated(stored));
    ServoSettings settings = stored, asked = stored;
    asked.servos[4].center_pwm = 300;
    TEST_ASSERT_EQUAL(StateUpdateResult::CHANGED, ServoSettings_update(asked, settings));
    asked.robot[0] = '\0';
    asked.servos[4].center_pwm = 310;
    TEST_ASSERT_EQUAL(StateUpdateResult::ERROR, ServoSettings_update(asked, settings));
    TEST_ASSERT_EQUAL_FLOAT(300, settings.servos[4].center_pwm);
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_the_joints_of_the_cads_feet_are_the_cads_joints);
    RUN_TEST(test_it_stands_as_the_cad_stands);
    RUN_TEST(test_it_sits_down_onto_its_belly_before_it_goes_limp);
    RUN_TEST(test_half_a_stick_poses_the_stand_within_travel);
    RUN_TEST(test_it_refuses_the_first_robots_gaits_and_the_sprint);
    RUN_TEST(test_it_refuses_the_policy_and_the_crab);
    RUN_TEST(test_a_clips_pose_that_folds_a_knee_onto_its_coxa_is_marked_and_held);
    RUN_TEST(test_a_calibration_from_the_first_robot_is_refused);
    return UNITY_END();
}
