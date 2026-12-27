// Host tests of which servo calibrations the new robot takes: "centre all servos" sends every joint to its centre
// pulse, so a centre whose angle lies outside the joint's travel would drive it into its neighbour or its own leg.

#define HEXAPOD_BOARD MAIN_BOARD

#include <unity.h>

#include <cmath>
#include <cstdio>

#include <settings/servo_factory.h>
#include <settings/servo_settings.h>

void setUp() {}
void tearDown() {}

namespace {

void assertTaken(int servo, float centerAngle, bool taken) {
    ServoSettings asked = ServoSettings_defaults(), held = api_ServoSettings_init_zero;
    asked.servos[servo].center_angle = centerAngle;
    char msg[60];
    std::snprintf(msg, sizeof(msg), "servo %d, centre angle %.1f", servo, centerAngle);
    TEST_ASSERT_EQUAL_MESSAGE(taken ? StateUpdateResult::CHANGED : StateUpdateResult::ERROR,
                              ServoSettings_update(asked, held), msg);
    TEST_ASSERT_EQUAL_MESSAGE(taken ? FACTORY_SERVO_COUNT : 0, held.servos_count, msg);
}

} // namespace

void test_the_factory_calibration_is_taken() {
    ServoSettings held = api_ServoSettings_init_zero;
    TEST_ASSERT_EQUAL(StateUpdateResult::CHANGED, ServoSettings_update(ServoSettings_defaults(), held));
}

// The joint's angle at its centre pulse is the centre angle negated, a tibia's 90 deg less.
void test_a_centre_outside_the_joints_travel_is_refused() {
    struct Case {
        int servo;
        float least, most;
    };
    for (const Case c :
         {Case {0, -35, 30}, Case {3, -30, 30}, Case {6, -30, 35}, Case {9, -30, 35}, Case {12, -30, 30},
          Case {15, -35, 30}, Case {1, -90, 80}, Case {16, -90, 80}, Case {2, -110, 65}, Case {17, -110, 65}}) {
        assertTaken(c.servo, c.least, true);
        assertTaken(c.servo, c.most, true);
        assertTaken(c.servo, c.least - 0.5f, false);
        assertTaken(c.servo, c.most + 0.5f, false);
        assertTaken(c.servo, NAN, false);
    }
}

// Hip straight out, femur level and knee square, which one sees without measuring.
void test_every_joint_looks_straight_at_its_factory_centre() {
    for (int servo = 0; servo < FACTORY_SERVO_COUNT; ++servo)
        TEST_ASSERT_EQUAL_FLOAT(servo % 3 == 2 ? -90 : 0, angleAtCentre(servo, factoryCentreAngle(servo)));
}

// The pulse that drives a servo is held within them, so the angles counted from a centre outside would all be off.
void test_a_centre_outside_the_safe_pulses_is_refused() {
    for (int servo = 0; servo < FACTORY_SERVO_COUNT; ++servo) {
        for (const float pulse : {102.0f, 513.0f, NAN}) {
            ServoSettings asked = ServoSettings_defaults(), held = api_ServoSettings_init_zero;
            asked.servos[servo].center_pwm = pulse;
            TEST_ASSERT_EQUAL(StateUpdateResult::ERROR, ServoSettings_update(asked, held));
        }
    }
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_the_factory_calibration_is_taken);
    RUN_TEST(test_a_centre_outside_the_joints_travel_is_refused);
    RUN_TEST(test_every_joint_looks_straight_at_its_factory_centre);
    RUN_TEST(test_a_centre_outside_the_safe_pulses_is_refused);
    return UNITY_END();
}
