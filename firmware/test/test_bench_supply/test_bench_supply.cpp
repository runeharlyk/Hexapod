// Host tests of the 6 V on command at the main board's first power-on (power/bench_supply.h): it asks for no voltage,
// has the overload alarm watching before it rises, and ends by itself.

#define HEXAPOD_BOARD MAIN_BOARD
#define BENCH_COMMANDS 1

#include <unity.h>

#include <memory>
#include <power/bench_supply.h>
#include "../../include/peripherals/servo_controller.h"

namespace {

constexpr uint8_t SENSORS[] = {0x42, 0x43};
constexpr int SUPPLY = 14;
constexpr int OUTPUTS_OFF = 42;
constexpr int ALARM = 3;
constexpr ServoBlock CLEAR = ServoBlock::NONE;

I2CBus& bus() { return I2CBus::instance(); }
std::unique_ptr<BenchSupply> supply;

bool supplied() { return fake_gpio::levels[SUPPLY] == 1; }

void assertOff(const char* why) {
    TEST_ASSERT_FALSE(supplied());
    TEST_ASSERT_FALSE(supply->report().on);
    TEST_ASSERT_FALSE(overload_alarm::watching);
    TEST_ASSERT_FALSE(supplyClaim.heldBy(SupplyUser::BENCH));
    TEST_ASSERT_EQUAL_STRING(why, supply->report().ended);
}

void assertAlarmSet() {
    for (const uint8_t addr : SENSORS) {
        TEST_ASSERT_EQUAL_HEX16(0x7005, bus().words[addr][0x00]);
        TEST_ASSERT_EQUAL_HEX16(0x251C, bus().words[addr][0x0E]);
        TEST_ASSERT_EQUAL_HEX16(0x7000, bus().words[addr][0x0F]);
    }
}

} // namespace

void setUp() {
    bus().reset();
    // Only the front supply reaches its legs, 0 and 3.
    for (const uint8_t addr : SENSORS) {
        bus().words[addr] = {};
        bus().words[addr][0x02] = 6040;
    }
    servo_supply::cut();
    servo_supply::block = CLEAR;
    for (const SupplyUser user : {SupplyUser::ROBOT, SupplyUser::BENCH, SupplyUser::UPDATE}) supplyClaim.giveBack(user);
    fake_gpio::levels[ALARM] = 1;
    overload_alarm::release();
    overload_alarm::cutFor = CLEAR;
    supply = std::make_unique<BenchSupply>(bus());
}
void tearDown() { supply.reset(); }

void test_it_comes_on_with_two_supplies_held_off_and_ends_by_itself() {
    TEST_ASSERT_NULL(supply->raise(1000, 10));
    TEST_ASSERT_TRUE(supplied());
    TEST_ASSERT_TRUE(supplyClaim.heldBy(SupplyUser::BENCH));
    TEST_ASSERT_EQUAL(1, fake_gpio::levels[OUTPUTS_OFF]);
    overload_alarm::measured = {1190, 0, 0, 1190, 0, 0};
    for (int64_t now = 1100; now < 11000; now += 100) supply->step(now);
    TEST_ASSERT_TRUE(supplied());
    supply->step(11000);
    assertOff("its time was up");
    const LegSupplies::SixLegs milliamps {1190, 0, 0, 1190, 0, 0}, millivolts {6040, 0, 0, 6040, 0, 0};
    TEST_ASSERT_TRUE(supply->report().milliamps == milliamps);
    TEST_ASSERT_TRUE(supply->report().millivolts == millivolts);
}

void test_the_alarm_is_set_and_watches_before_the_supply_rises() {
    bool settingWhileOn = false;
    bus().writeOverride = [&](uint8_t, uint8_t, const uint8_t*, size_t) -> std::optional<esp_err_t> {
        settingWhileOn |= supplied();
        return std::nullopt;
    };
    supply->raise(0, 1);
    TEST_ASSERT_FALSE(settingWhileOn);
    TEST_ASSERT_TRUE(overload_alarm::watching);
    assertAlarmSet();
}

void test_a_cut_by_the_alarm_stays_a_cut_and_names_itself() {
    supply->raise(0, 10);
    fake_gpio::levels[ALARM] = 0;
    supply->step(100);
    TEST_ASSERT_TRUE(supplied());
    overload_alarm::trip(ServoBlock::OVERLOAD);
    supply->step(200);
    assertOff("the servos drew too much current");
    TEST_ASSERT_TRUE(supply->report().alarmed);
    supply->step(300);
    TEST_ASSERT_FALSE(supplied());
}

void test_a_block_that_arrives_ends_it() {
    supply->raise(0, 10);
    servo_supply::block = ServoBlock::USB;
    supply->step(100);
    assertOff("USB is plugged in");
}

void test_it_is_refused_while_blocked_or_in_use_or_without_a_time() {
    servo_supply::block = ServoBlock::USB;
    TEST_ASSERT_EQUAL_STRING("USB is plugged in", supply->raise(0, 1));
    servo_supply::block = CLEAR;
    supplyClaim.take(SupplyUser::ROBOT);
    TEST_ASSERT_EQUAL_STRING("the robot's servos have power", supply->raise(0, 1));
    supplyClaim.giveBack(SupplyUser::ROBOT);
    supplyClaim.takeForUpdate();
    TEST_ASSERT_EQUAL_STRING("new firmware is written", supply->raise(0, 1));
    TEST_ASSERT_TRUE(supplyClaim.heldBy(SupplyUser::UPDATE));
    supplyClaim.giveBack(SupplyUser::UPDATE);
    for (const int seconds : {-1, 0, 61}) TEST_ASSERT_NOT_NULL(supply->raise(0, seconds));
    TEST_ASSERT_FALSE(supplied());
    supply->raise(0, 1);
    TEST_ASSERT_EQUAL_STRING("the 6 V is on already", supply->raise(0, 60));
    TEST_ASSERT_NOT_NULL(supplyClaim.takeForUpdate());
}

// Either would switch the other's supply off, or write to servo boards nobody watches.
void test_the_robot_does_not_switch_its_servos_on_meanwhile() {
    ServoController robot;
    supply->raise(0, 1);
    TEST_ASSERT_FALSE(robot.activate());
    TEST_ASSERT_TRUE(servo_supply::lastOff == ServoBlock::BENCH);
    TEST_ASSERT_TRUE(supplied());
    TEST_ASSERT_TRUE(overload_alarm::watching);
}

// The app's switch and DEACTIVATED cut whatever is on, and the status must not go on saying "still on".
void test_switching_the_servos_off_ends_it() {
    ServoController robot;
    supply->raise(0, 10);
    robot.deactivate();
    TEST_ASSERT_FALSE(supplied());
    supply->step(5);
    assertOff("the robot's servos were switched off");
}

void test_a_silent_sensor_refuses_it() {
    bus().absent = {SENSORS[0], SENSORS[1]};
    TEST_ASSERT_NOT_NULL(supply->raise(0, 1));
    TEST_ASSERT_FALSE(supplied());
    TEST_ASSERT_TRUE(supplyClaim.heldBy(SupplyUser::NOBODY));
}

// The settings written for the voltages would interrupt the proofs that keep the supply on.
void test_the_sensors_are_left_alone_at_the_end_while_the_alarm_is_up() {
    supply->raise(0, 3);
    fake_gpio::levels[ALARM] = 0;
    supply->step(3000);
    assertOff("its time was up");
    assertAlarmSet();
    TEST_ASSERT_FALSE(supply->report().millivolts.has_value());
}

void test_a_command_ends_it() {
    supply->raise(0, 10);
    supply->stop();
    assertOff("switched off by command");
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_it_comes_on_with_two_supplies_held_off_and_ends_by_itself);
    RUN_TEST(test_the_alarm_is_set_and_watches_before_the_supply_rises);
    RUN_TEST(test_a_cut_by_the_alarm_stays_a_cut_and_names_itself);
    RUN_TEST(test_a_block_that_arrives_ends_it);
    RUN_TEST(test_it_is_refused_while_blocked_or_in_use_or_without_a_time);
    RUN_TEST(test_the_robot_does_not_switch_its_servos_on_meanwhile);
    RUN_TEST(test_switching_the_servos_off_ends_it);
    RUN_TEST(test_a_silent_sensor_refuses_it);
    RUN_TEST(test_the_sensors_are_left_alone_at_the_end_while_the_alarm_is_up);
    RUN_TEST(test_a_command_ends_it);
    return UNITY_END();
}
