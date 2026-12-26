// The bundled animations (animations/, packed by scripts/pack_animations.py) on the main board's robot: the first
// robot's clips on longer legs, whose coxas turn 30 or 35 deg where the first robot's turn 45 and 90.

#define HEXAPOD_BOARD MAIN_BOARD
#define ANIMATION_DIRECTORY "firmware/data/animations"
#define USE_POLICY 1
#define USE_MPU6050 1

#include <unity.h>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <vector>
#include <virtual_robot.h>

namespace {

constexpr const char *CLIPS[] = {"body_roll_test", "crouch", "play_dead", "spooked", "stretch", "wave", "wiggle"};
constexpr float FEET_DISTANCES[] = {-1, -0.5f, 0, 0.5f, 1};

Kinematics kin;

AnimationRunner &runner() {
    static AnimationRunner r;
    static const bool ready = r.begin(kin, DEFAULT_STANCE);
    TEST_ASSERT_TRUE(ready);
    return r;
}

socket_message_AnimationReport validate(const char *name, float feetDistance,
                                        const std::vector<anim::ParamValue> &values = {}) {
    float feet[6][4];
    stanceFeet(Stance::DEFAULT, feetScale(feetDistance), feet);
    socket_message_AnimationReport report = socket_message_AnimationReport_init_zero;
    runner().validate(name, values.data(), static_cast<int>(values.size()), report, feet);
    return report;
}

// Every choice of each parameter's least and greatest value.
std::vector<std::vector<anim::ParamValue>> extremes(const char *name) {
    AnimationStore store;
    TEST_ASSERT_TRUE(store.begin());
    static anim::Clip clip;
    const char *error = nullptr;
    TEST_ASSERT_TRUE_MESSAGE(store.load(name, clip, error), name);
    std::vector<std::vector<anim::ParamValue>> all;
    for (int choice = 0; choice < 1 << clip.paramCount; ++choice) {
        auto &values = all.emplace_back();
        for (int i = 0; i < clip.paramCount; ++i)
            values.push_back({clip.params[i].id, choice >> i & 1 ? clip.params[i].max : clip.params[i].min});
    }
    return all;
}

std::unique_ptr<VirtualRobot> held;

VirtualRobot &standingRobot(float feetDistance) {
    held.reset();
    held = std::make_unique<VirtualRobot>();
    held->setMode(MOTION_STATE::STAND);
    const CommandMsg posture {.fd = feetDistance};
    for (int t = 0; t < 1200; ++t) {
        if (t % 4 == 0) held->command(posture);
        held->tick();
    }
    return *held;
}

AnimationCommandMsg turningWide() {
    AnimationCommandMsg play {};
    strcpy(play.name, "body_roll_test");
    play.paramCount = 1;
    play.params[0] = {anim::BODY_YAW, 1.09f};
    return play;
}

} // namespace

void setUp() {}
void tearDown() { held.reset(); }

void test_the_bundled_clips_stay_within_travel_and_apart() {
    for (const char *name : CLIPS) {
        const auto report = validate(name, 0);
        TEST_ASSERT_TRUE_MESSAGE(report.ok, report.error);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, report.clamped_mask, name);
    }
}

void test_only_the_turns_of_the_body_roll_test_can_leave_the_travel() {
    for (const char *name : CLIPS) {
        const bool turns = !strcmp(name, "body_roll_test");
        int refused = 0;
        for (const auto &values : extremes(name))
            for (const float feetDistance : FEET_DISTANCES) {
                const auto report = validate(name, feetDistance, values);
                refused += !report.ok;
                if (!turns) TEST_ASSERT_TRUE_MESSAGE(report.ok, (std::string(name) + ": " + report.error).c_str());
                if (!report.ok)
                    TEST_ASSERT_NOT_NULL_MESSAGE(strstr(report.error, "coxa out of its travel"), report.error);
            }
        TEST_ASSERT_EQUAL(turns, refused > 0);
    }
}

void test_a_play_that_leaves_the_travel_is_refused_and_the_robot_stands_on() {
    VirtualRobot &robot = standingRobot(0);
    robot.animationPlay(turningWide());
    for (int t = 0; t < 400; ++t) {
        robot.tick();
        TEST_ASSERT_EQUAL_INT((int)MOTION_STATE::STAND, (int)robot.mode());
    }
}

void test_a_refused_play_leaves_the_one_that_waits_alone() {
    VirtualRobot &robot = standingRobot(0);
    AnimationCommandMsg crouch {};
    strcpy(crouch.name, "crouch");
    robot.animationPlay(crouch);
    robot.animationPlay(turningWide());
    for (int t = 0; t < 100; ++t) robot.tick();
    TEST_ASSERT_EQUAL_INT((int)MOTION_STATE::ANIMATE, (int)robot.mode());
    socket_message_AnimationStatus status = socket_message_AnimationStatus_init_zero;
    EventBus<socket_message_AnimationStatus>::peek(status);
    TEST_ASSERT_EQUAL_STRING("crouch", status.name);
}

// The same turn asks less of the coxas with the feet further out.
void test_the_same_play_runs_on_a_stance_that_fits_it() {
    VirtualRobot &robot = standingRobot(1);
    robot.animationPlay(turningWide());
    float most = 0;
    int ticks = 0;
    for (int t = 0; t < 2500; ++t) {
        robot.tick();
        if (robot.mode() != MOTION_STATE::ANIMATE) continue;
        ++ticks;
        for (int leg = 0; leg < 6; ++leg) most = std::fmax(most, std::fabs(robot.servoAngles()[leg * 3]));
    }
    TEST_ASSERT_GREATER_THAN(1800, ticks);
    TEST_ASSERT_GREATER_THAN_FLOAT(25, most);
    TEST_ASSERT_LESS_THAN_FLOAT(35, most);
    TEST_ASSERT_EQUAL_INT((int)MOTION_STATE::STAND, (int)robot.mode());
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_the_bundled_clips_stay_within_travel_and_apart);
    RUN_TEST(test_only_the_turns_of_the_body_roll_test_can_leave_the_travel);
    RUN_TEST(test_a_play_that_leaves_the_travel_is_refused_and_the_robot_stands_on);
    RUN_TEST(test_a_refused_play_leaves_the_one_that_waits_alone);
    RUN_TEST(test_the_same_play_runs_on_a_stance_that_fits_it);
    return UNITY_END();
}
