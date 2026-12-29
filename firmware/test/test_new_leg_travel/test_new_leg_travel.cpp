// Host tests of where the new robot's servo controller holds its legs (leg_design.h), read from the pulses it writes:
// no knee folds onto its own coxa or the tray, no coxa turns far enough towards its neighbour to meet it, and no two
// feet meet under or above the body, whichever way the angles come. The include path puts the host stand-in of the
// controller first, so the robot's own is included by its path.

#define HEXAPOD_BOARD MAIN_BOARD

#include <unity.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <utility>
#include "../../include/peripherals/servo_controller.h"

namespace {

constexpr uint8_t RIGHT_BOARD = 0x41, LEFT_BOARD = 0x40;
constexpr uint8_t RIGHT_CURRENTS = 0x42, LEFT_CURRENTS = 0x43;
constexpr uint8_t LED0_ON_L = 0x06;
constexpr float PULSE_DEG = 0.5f; // a count
constexpr float SPARE_DEG = 3;    // the least room the CAD's limit leaves

// Where a folding knee first touches with its femur at an angle, in deg: cad/check_travel.py of the main-board record,
// 2026-12-25, wide forks; at -80 on 2026-12-27.
constexpr struct {
    float femur, contact;
} CONTACTS[] = {{-80, 136.25f}, {-78, 138.4f}, {-70, 144}, {-60, 147}, {-50, 152}, {-40, 155},
                {-30, 158},     {-20, 160},    {-10, 162}, {0, 166},   {25, 171}};

I2CBus& bus() { return I2CBus::instance(); }
std::unique_ptr<ServoController> controller;
float centrePulse[3] = {}; // of a coxa, a femur and a tibia, as calibrated

// The joint angle a servo's channel holds, back through the factory calibration.
float heldAngle(int servo) {
    const auto& chip = bus().registers[servo < 9 ? RIGHT_BOARD : LEFT_BOARD];
    const int at = LED0_ON_L + 4 * board::BOARD.servoChannel[servo];
    const int on = chip[at] | (chip[at + 1] & 0x0F) << 8, off = chip[at + 2] | (chip[at + 3] & 0x0F) << 8;
    const float turned = (off - on - centrePulse[servo % 3]) / (FACTORY_CONVERSION * factoryDirection(servo));
    return turned - factoryCentreAngle(servo) - (servo % 3 == 2 ? 90 : 0);
}

void write(const float (&pose)[NUM_SERVO]) {
    float angles[NUM_SERVO];
    std::copy_n(pose, NUM_SERVO, angles);
    for (int board = 0; board < 2; ++board) {
        host_clock::advance(5000);
        controller->startTick();
        controller->setAngles(angles, CoxaTravel::SERVO);
        controller->updateServoState();
        controller->endTick();
    }
}

void writeLegs(float coxa, float femur, float tibia) {
    float pose[NUM_SERVO];
    for (int leg = 0; leg < 6; ++leg) {
        pose[leg * 3] = coxa;
        pose[leg * 3 + 1] = femur;
        pose[leg * 3 + 2] = tibia;
    }
    write(pose);
}

// A knee's horn put on some teeth away from the centre, with which it turns well past straight; at the factory centre
// the pulses end it at 13.
void calibrateForTheWholeTurn() {
    ServoSettings settings = {};
    settings.servos_count = NUM_SERVO;
    centrePulse[2] = 150;
    for (int servo = 0; servo < NUM_SERVO; ++servo) {
        settings.servos[servo].center_pwm = centrePulse[servo % 3];
        settings.servos[servo].direction = factoryDirection(servo);
        settings.servos[servo].center_angle = factoryCentreAngle(servo);
        settings.servos[servo].conversion = FACTORY_CONVERSION;
    }
    ServoSettingsBus::publish(settings);
    host_bus::drainAll();
}

void drag(int servo, float angle) {
    host_clock::advance(5000);
    controller->startTick();
    controller->setJointAngle(servo, angle);
    controller->endTick();
}

float contactAt(float femur) {
    const auto* above =
        std::find_if(std::begin(CONTACTS), std::end(CONTACTS), [&](auto& c) { return c.femur >= femur; });
    if (above == std::begin(CONTACTS)) return above->contact;
    if (above == std::end(CONTACTS)) return above[-1].contact;
    const auto& below = above[-1];
    return below.contact + (femur - below.femur) * (above->contact - below.contact) / (above->femur - below.femur);
}

void assertKneeClear(int leg, const char* how) {
    const float femur = heldAngle(leg * 3 + 1), fold = -heldAngle(leg * 3 + 2);
    char msg[96];
    std::snprintf(msg, sizeof(msg), "%s, leg %d, femur %.1f folded %.1f", how, leg, femur, fold);
    TEST_ASSERT_LESS_OR_EQUAL_FLOAT_MESSAGE(contactAt(femur) - SPARE_DEG + PULSE_DEG, fold, msg);
}

// Where a coxa asked for more stops: 35 deg outwards of a corner leg, `towards` to a leg beside it.
float furthestCoxa(int leg, float asked, float towards) {
    const bool outwards = asked < 0 ? leg == 2 || leg == 3 : leg == 0 || leg == 5;
    return std::copysign(outwards ? 35 : towards, asked);
}

void assertCoxas(float asked, float towards, const char* how) {
    for (int leg = 0; leg < 6; ++leg)
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(PULSE_DEG, furthestCoxa(leg, asked, towards), heldAngle(leg * 3), how);
}

} // namespace

void setUp() {
    std::fill(std::begin(centrePulse), std::end(centrePulse), FACTORY_CENTER_PWM);
    host_bus::resetAll();
    bus().reset();
    for (const uint8_t addr : {RIGHT_BOARD, LEFT_BOARD}) {
        bus().registers[addr][0x00] = 0x11;
        bus().registers[addr][0xFE] = 0x1E;
    }
    for (const uint8_t addr : {RIGHT_CURRENTS, LEFT_CURRENTS}) {
        auto& sensor = bus().words[addr];
        sensor[0x00] = 0x7127;
        for (const uint8_t limit : {0x07, 0x09, 0x0B}) sensor[limit] = 0x7FF8;
        sensor[0x0E] = 0x7FFE;
        sensor[0x0F] = 0x0002;
        for (const uint8_t leg : {0x02, 0x04, 0x06}) sensor[leg] = 6000;
    }
    servo_supply::cut();
    overload_alarm::release();
    overload_alarm::cutFor = ServoBlock::NONE;
    overload_alarm::beforeSwitching = nullptr;
    for (const SupplyUser user : {SupplyUser::ROBOT, SupplyUser::BENCH, SupplyUser::UPDATE}) supplyClaim.giveBack(user);
    servo_supply::block = servo_supply::lastOff = ServoBlock::NONE;
    controller = std::make_unique<ServoController>();
    controller->begin();
    TEST_ASSERT_TRUE(controller->activate());
    writeLegs(0, 25, -115);
}
void tearDown() { controller.reset(); }

void test_a_pose_folds_no_knee_onto_its_coxa_or_the_tray() {
    for (const auto& c : CONTACTS) {
        writeLegs(0, c.femur, -175);
        for (int leg = 0; leg < 6; ++leg) {
            assertKneeClear(leg, "pose");
            TEST_ASSERT_FLOAT_WITHIN(PULSE_DEG, c.femur, heldAngle(leg * 3 + 1));
            // And takes no more of the fold than that.
            TEST_ASSERT_GREATER_OR_EQUAL_FLOAT(std::min(155.0f, c.contact - 7) - PULSE_DEG, -heldAngle(leg * 3 + 2));
        }
    }
}

void test_a_knee_dragged_or_a_femur_lowered_over_it_stays_clear() {
    for (int leg = 0; leg < 6; ++leg) {
        writeLegs(0, -60, -100);
        drag(leg * 3 + 2, -155);
        assertKneeClear(leg, "knee dragged");
        writeLegs(0, 25, -155);
        drag(leg * 3 + 1, -65);
        assertKneeClear(leg, "femur dragged");
        TEST_ASSERT_FLOAT_WITHIN(PULSE_DEG, -155, heldAngle(leg * 3 + 2));
        writeLegs(0, 25, -136);
        drag(leg * 3 + 1, -78);
        assertKneeClear(leg, "femur dragged far down");
    }
}

void test_a_femur_that_moves_on_while_its_knees_angle_is_not_finite_unfolds_the_knee() {
    writeLegs(0, 25, -155);
    writeLegs(0, -65, NAN);
    for (int leg = 0; leg < 6; ++leg) assertKneeClear(leg, "knee not finite");
}

void test_a_joint_dragged_after_the_centring_starts_from_the_centre_pose() {
    writeLegs(0, -60, -100);
    controller->startTick();
    controller->setCenterPwm();
    controller->endTick();
    drag(2, -155);
    TEST_ASSERT_FLOAT_WITHIN(PULSE_DEG, 0, heldAngle(1));
    TEST_ASSERT_FLOAT_WITHIN(PULSE_DEG, -155, heldAngle(2));
}

// With its knee folded.
void test_no_coxa_turns_more_than_30_deg_towards_the_leg_beside_it() {
    for (const float asked : {-60.0f, 60.0f}) {
        float furthest[6];
        for (int leg = 0; leg < 6; ++leg) furthest[leg] = furthestCoxa(leg, asked, 30);
        writeLegs(asked, 25, -115);
        for (int leg = 0; leg < 6; ++leg) TEST_ASSERT_FLOAT_WITHIN(PULSE_DEG, furthest[leg], heldAngle(leg * 3));
        writeLegs(0, 25, -115);
        for (int leg = 0; leg < 6; ++leg) {
            drag(leg * 3, asked);
            TEST_ASSERT_FLOAT_WITHIN(PULSE_DEG, furthest[leg], heldAngle(leg * 3));
        }
    }
}

// Two legs side by side with straight knees, each turned 30 deg towards the other, leave 9.9 mm between their feet, and
// with their knees folded 75 or more 13.6 (cad/check_travel.py's solids, 2026-12-25).
void test_a_straight_leg_turns_25_deg_towards_the_leg_beside_it() {
    for (const float asked : {-60.0f, 60.0f}) {
        writeLegs(asked, 25, 0);
        assertCoxas(asked, 25, "posed");
        writeLegs(0, 25, 0);
        for (int leg = 0; leg < 6; ++leg) drag(leg * 3, asked);
        assertCoxas(asked, 25, "dragged");
    }
}

void test_the_turn_towards_the_leg_beside_it_grows_evenly_with_the_fold() {
    constexpr struct {
        float fold, towards;
    } POINTS[] = {{0, 25}, {60, 25}, {67.5f, 27.5f}, {75, 30}, {120, 30}};
    for (const float asked : {-60.0f, 60.0f}) {
        for (const auto& [fold, towards] : POINTS) {
            writeLegs(asked, 25, -fold);
            assertCoxas(asked, towards, "on the ramp");
        }
        writeLegs(asked, 25, 0);
        float before[6];
        for (int leg = 0; leg < 6; ++leg) before[leg] = heldAngle(leg * 3);
        for (float fold = 0; fold <= 120; fold += 0.5f) {
            writeLegs(asked, 25, -fold);
            for (int leg = 0; leg < 6; ++leg) {
                const float now = heldAngle(leg * 3);
                TEST_ASSERT_LESS_OR_EQUAL_FLOAT(PULSE_DEG, std::fabs(now - before[leg]));
                before[leg] = now;
            }
        }
    }
}

void test_a_knee_that_stretches_brings_its_coxa_back() {
    for (const float asked : {-60.0f, 60.0f}) {
        for (const float coxa : {asked, NAN}) {
            writeLegs(asked, 25, -100);
            assertCoxas(asked, 30, "folded");
            writeLegs(coxa, 25, 0);
            assertCoxas(asked, 25, "stretched");
            for (int leg = 0; leg < 6; ++leg) TEST_ASSERT_FLOAT_WITHIN(PULSE_DEG, 0, heldAngle(leg * 3 + 2));
        }
    }
}

// A dragged joint moves alone, so the knee stops where its coxa stands.
void test_a_knee_dragged_straight_stops_where_its_coxa_needs_it_folded() {
    for (const float side : {-1.0f, 1.0f}) {
        for (const auto& [coxa, straightest] : {std::pair {30.0f, -75.0f}, {27.5f, -67.5f}, {24.5f, 0.0f}}) {
            writeLegs(side * coxa, 25, -100);
            for (int leg = 0; leg < 6; ++leg) {
                drag(leg * 3 + 2, 0);
                const bool outwards = std::fabs(furthestCoxa(leg, side, 25)) == 35;
                TEST_ASSERT_FLOAT_WITHIN(PULSE_DEG, side * coxa, heldAngle(leg * 3));
                TEST_ASSERT_FLOAT_WITHIN(PULSE_DEG, outwards ? 0 : straightest, heldAngle(leg * 3 + 2));
            }
        }
    }
}

void test_a_coxa_turns_25_deg_beside_a_limp_knee() {
    for (const float asked : {-60.0f, 60.0f}) {
        controller->deactivate(); // the last pose folded the knees
        TEST_ASSERT_TRUE(controller->activate());
        for (int leg = 0; leg < 6; ++leg) drag(leg * 3, asked);
        assertCoxas(asked, 25, "knee limp");
        for (int leg = 0; leg < 6; ++leg) {
            drag(leg * 3 + 2, -115);
            drag(leg * 3, asked);
        }
        assertCoxas(asked, 30, "knee driven");
    }
}

// The centring writes a calibration's own pulse, so the angle it reports is that pulse's.
void test_a_coxa_centred_beyond_25_deg_is_reported_where_its_pulse_holds_it() {
    ServoSettings settings = {};
    settings.servos_count = NUM_SERVO;
    for (int servo = 0; servo < NUM_SERVO; ++servo) {
        settings.servos[servo].center_pwm = FACTORY_CENTER_PWM;
        settings.servos[servo].direction = factoryDirection(servo);
        settings.servos[servo].center_angle = servo % 3 ? factoryCentreAngle(servo) : -28;
        settings.servos[servo].conversion = FACTORY_CONVERSION;
    }
    ServoSettingsBus::publish(settings);
    host_bus::drainAll();
    writeLegs(0, 25, 0);
    for (int leg = 0; leg < 6; ++leg) TEST_ASSERT_FLOAT_WITHIN(0.01f, 28, controller->centreAngle(leg * 3));
}

// The front two legs' feet, and the rear two's, meet under the body with both femurs below about -82, and above it with
// both near 90 and the knees 68 or more past straight (cad/check_travel.py, 2026-12-25).
void test_no_two_feet_meet_under_or_above_the_body() {
    calibrateForTheWholeTurn();
    float under[NUM_SERVO], above[NUM_SERVO];
    for (int leg = 0; leg < 6; ++leg) {
        const bool right = leg < 3;
        const float ends[2][3] = {{right ? -21.0f : 15.0f, -90, right ? -74.0f : -75.0f}, {0, 90, 75}};
        std::copy_n(ends[0], 3, under + leg * 3);
        std::copy_n(ends[1], 3, above + leg * 3);
    }
    const auto check = [](const char* how) {
        for (int leg = 0; leg < 6; ++leg) {
            TEST_ASSERT_GREATER_OR_EQUAL_FLOAT_MESSAGE(-80 - PULSE_DEG, heldAngle(leg * 3 + 1), how);
            TEST_ASSERT_LESS_OR_EQUAL_FLOAT_MESSAGE(20 + PULSE_DEG, heldAngle(leg * 3 + 2), how);
        }
    };
    const float inside[NUM_SERVO] = {0, -79, -75, 0, 88, 19, 0, -79, -75, 0, 88, 19, 0, -79, -75, 0, 88, 19};
    write(inside);
    for (int servo = 0; servo < NUM_SERVO; ++servo)
        TEST_ASSERT_FLOAT_WITHIN(PULSE_DEG, inside[servo], heldAngle(servo));
    write(under);
    check("posed under the body");
    write(above);
    check("posed above the body");
    writeLegs(0, 0, -75);
    for (int leg = 0; leg < 6; ++leg) drag(leg * 3 + 1, -90);
    check("dragged under the body");
    writeLegs(0, 88, 0);
    for (int leg = 0; leg < 6; ++leg) drag(leg * 3 + 2, 75);
    check("dragged above the body");
}

// A pulse of the servo page, held over a few ticks of an idle robot.
void page(int servo, int pulse) {
    controller->servoEvent({servo, pulse});
    for (int tick = 0; tick < 4; ++tick) {
        host_clock::advance(5000);
        controller->startTick();
        controller->finishPose();
        controller->endTick();
    }
}

int heldPulse(int servo) {
    return std::lround((heldAngle(servo) + factoryCentreAngle(servo) + (servo % 3 == 2 ? 90 : 0)) * FACTORY_CONVERSION *
                       factoryDirection(servo)) +
           static_cast<int>(centrePulse[servo % 3]);
}

void calibrate(int servo, float centre) {
    ServoSettings asked = ServoSettings_defaults(), held = asked;
    asked.servos[servo].center_pwm = centre;
    TEST_ASSERT_EQUAL(StateUpdateResult::CHANGED, ServoSettings_update(asked, held));
    ServoSettingsBus::publish(held);
    host_bus::drainAll();
}

// The feet of two legs can meet under the body with their femurs below about -82.
void test_the_servo_page_turns_no_femur_or_knee_past_its_travel() {
    for (int leg = 0; leg < 6; ++leg) {
        const int femur = leg * 3 + 1, knee = leg * 3 + 2;
        for (const int pulse : {80, 103, 512, 600}) {
            page(femur, pulse);
            TEST_ASSERT_FLOAT_WITHIN(PULSE_DEG, pulse < 306 ? 90 : -80, heldAngle(femur));
            page(knee, pulse);
            TEST_ASSERT_FLOAT_WITHIN(PULSE_DEG, pulse < 306 ? -155 : 13, heldAngle(knee));
        }
    }
}

// A joint found to look straight away from the centre is calibrated there while its servo holds it.
void test_saving_the_pulse_a_servo_holds_as_its_centre_moves_nothing() {
    for (int servo = 0; servo < NUM_SERVO; ++servo) {
        for (const int straight : {270, 342}) {
            std::fill(std::begin(centrePulse), std::end(centrePulse), FACTORY_CENTER_PWM);
            page(servo, straight);
            TEST_ASSERT_EQUAL_INT(straight, heldPulse(servo));
            bus().writes.clear();
            calibrate(servo, straight);
            for (int tick = 0; tick < 100; ++tick) {
                host_clock::advance(5000);
                controller->startTick();
                controller->finishPose();
                controller->endTick();
            }
            for (const auto& w : bus().writes)
                TEST_ASSERT_FALSE((w.addr == RIGHT_BOARD || w.addr == LEFT_BOARD) && w.reg >= LED0_ON_L);
            TEST_ASSERT_EQUAL_INT(straight, heldPulse(servo));
            // And that pulse is now the centre: hip straight out, femur level, knee square.
            centrePulse[servo % 3] = straight;
            TEST_ASSERT_FLOAT_WITHIN(0.01f, servo % 3 == 2 ? -90 : 0, heldAngle(servo));
        }
    }
}

// A horn on the next tooth up stands 0 to 18 deg above level at the factory centre, so level is up to 36 counts away.
void test_a_femur_with_its_horn_up_to_a_tooth_up_turns_all_its_travel() {
    for (int up = 0; up <= 36; ++up) {
        centrePulse[1] = FACTORY_CENTER_PWM - factoryDirection(1) * up;
        ServoSettings asked = ServoSettings_defaults(), held = api_ServoSettings_init_zero;
        for (int leg = 0; leg < 6; ++leg) asked.servos[leg * 3 + 1].center_pwm = centrePulse[1];
        TEST_ASSERT_EQUAL(StateUpdateResult::CHANGED, ServoSettings_update(asked, held));
        ServoSettingsBus::publish(held);
        host_bus::drainAll();
        for (const float femur : {-80.0f, -56.5f, 0.0f, 88.0f, 90.0f}) {
            writeLegs(0, femur, -90);
            for (int leg = 0; leg < 6; ++leg) TEST_ASSERT_FLOAT_WITHIN(PULSE_DEG, femur, heldAngle(leg * 3 + 1));
        }
    }
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_a_pose_folds_no_knee_onto_its_coxa_or_the_tray);
    RUN_TEST(test_a_knee_dragged_or_a_femur_lowered_over_it_stays_clear);
    RUN_TEST(test_a_femur_that_moves_on_while_its_knees_angle_is_not_finite_unfolds_the_knee);
    RUN_TEST(test_a_joint_dragged_after_the_centring_starts_from_the_centre_pose);
    RUN_TEST(test_no_coxa_turns_more_than_30_deg_towards_the_leg_beside_it);
    RUN_TEST(test_a_straight_leg_turns_25_deg_towards_the_leg_beside_it);
    RUN_TEST(test_the_turn_towards_the_leg_beside_it_grows_evenly_with_the_fold);
    RUN_TEST(test_a_knee_that_stretches_brings_its_coxa_back);
    RUN_TEST(test_a_knee_dragged_straight_stops_where_its_coxa_needs_it_folded);
    RUN_TEST(test_a_coxa_turns_25_deg_beside_a_limp_knee);
    RUN_TEST(test_a_coxa_centred_beyond_25_deg_is_reported_where_its_pulse_holds_it);
    RUN_TEST(test_no_two_feet_meet_under_or_above_the_body);
    RUN_TEST(test_the_servo_page_turns_no_femur_or_knee_past_its_travel);
    RUN_TEST(test_saving_the_pulse_a_servo_holds_as_its_centre_moves_nothing);
    RUN_TEST(test_a_femur_with_its_horn_up_to_a_tooth_up_turns_all_its_travel);
    return UNITY_END();
}
