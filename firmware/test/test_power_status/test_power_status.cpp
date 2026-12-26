// Host tests of what the main board tells the app of its power, and when (power/power_status.h).

#define HEXAPOD_BOARD MAIN_BOARD

#include <unity.h>

#include <memory>
#include <power/power_status.h>

namespace {

constexpr LegSupplies::SixLegs LEGS {1000, 1000, 1000, 1000, 1000, 1000};

std::unique_ptr<PowerStatusPushes> pushes;

socket_message_PowerStatus status(ServoBlock blocked = ServoBlock::NONE, ServoBlock lastOff = ServoBlock::NONE,
                                  uint32_t offs = 0, bool servosOn = false) {
    return powerStatus(servosOn, blocked, lastOff, offs, 7.4f, {ChargeState::UNPLUGGED, 500, false}, LEGS);
}

} // namespace

void setUp() {
    pushes = std::make_unique<PowerStatusPushes>();
    pushes->due(status(), 0);
}
void tearDown() { pushes.reset(); }

void test_the_first_status_is_told() { TEST_ASSERT_TRUE(PowerStatusPushes {}.due(status(), 0)); }

void test_a_reason_is_told_at_once_and_once() {
    TEST_ASSERT_TRUE(pushes->due(status(ServoBlock::USB), 100));
    TEST_ASSERT_FALSE(pushes->due(status(ServoBlock::USB), 200));
    TEST_ASSERT_TRUE(pushes->due(status(ServoBlock::USB, ServoBlock::USB, 1), 200));
    TEST_ASSERT_TRUE(pushes->due(status(ServoBlock::USB, ServoBlock::USB, 2), 300));
    TEST_ASSERT_TRUE(pushes->due(status(ServoBlock::USB, ServoBlock::NONE, 2), 400));
}

void test_the_servos_power_is_told_as_it_is_switched() {
    const auto on = status(ServoBlock::NONE, ServoBlock::NONE, 0, true);
    TEST_ASSERT_TRUE(on.servos_on);
    TEST_ASSERT_TRUE(pushes->due(on, 100));
    TEST_ASSERT_FALSE(pushes->due(on, 200));
    TEST_ASSERT_TRUE(pushes->due(status(), 200));
}

void test_a_change_of_the_charge_is_told_at_once() {
    const auto plugged = [](ChargeState charge, int milliamps, bool switchOff = false) {
        return powerStatus(false, ServoBlock::USB, ServoBlock::NONE, 0, 7.4f, {charge, milliamps, switchOff}, LEGS);
    };
    TEST_ASSERT_TRUE(pushes->due(plugged(ChargeState::CHARGING, 500), 100));
    TEST_ASSERT_FALSE(pushes->due(plugged(ChargeState::CHARGING, 500), 200));
    TEST_ASSERT_TRUE(pushes->due(plugged(ChargeState::CHARGING, 2500), 200));
    TEST_ASSERT_TRUE(pushes->due(plugged(ChargeState::CHARGING, 2500, true), 300));
    TEST_ASSERT_TRUE(pushes->due(plugged(ChargeState::SETTINGS, 2500), 400));
}

void test_a_figure_waits_for_its_second_and_a_steady_one_is_never_told() {
    socket_message_PowerStatus moved = status();
    moved.leg_milliamps[5] += 50;
    TEST_ASSERT_FALSE(pushes->due(moved, 900));
    TEST_ASSERT_TRUE(pushes->due(moved, 1000));
    moved.battery_volts -= 0.06f;
    TEST_ASSERT_FALSE(pushes->due(moved, 1900));
    TEST_ASSERT_TRUE(pushes->due(moved, 2000));

    moved.battery_volts += 0.03f;
    moved.leg_milliamps[0] -= 40;
    TEST_ASSERT_FALSE(pushes->due(moved, 60000));
}

// Each step too small to be told, and their sum not.
void test_a_slow_drift_is_told_once_it_adds_up() {
    socket_message_PowerStatus drifting = status();
    int told = 0;
    for (int second = 1; second <= 10; second++) {
        drifting.battery_volts -= 0.02f;
        told += pushes->due(drifting, second * 1000);
    }
    TEST_ASSERT_EQUAL(3, told);
}

void test_the_currents_are_absent_while_not_measured() {
    const auto off = powerStatus(false, ServoBlock::NONE, ServoBlock::NONE, 0, 7.4f,
                                 {ChargeState::UNPLUGGED, 500, false}, std::nullopt);
    TEST_ASSERT_EQUAL(0, off.leg_milliamps_count);
    TEST_ASSERT_TRUE(off.switched);
    TEST_ASSERT_TRUE(pushes->due(off, 100));
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_the_first_status_is_told);
    RUN_TEST(test_a_reason_is_told_at_once_and_once);
    RUN_TEST(test_the_servos_power_is_told_as_it_is_switched);
    RUN_TEST(test_a_change_of_the_charge_is_told_at_once);
    RUN_TEST(test_a_figure_waits_for_its_second_and_a_steady_one_is_never_told);
    RUN_TEST(test_a_slow_drift_is_told_once_it_adds_up);
    RUN_TEST(test_the_currents_are_absent_while_not_measured);
    return UNITY_END();
}
