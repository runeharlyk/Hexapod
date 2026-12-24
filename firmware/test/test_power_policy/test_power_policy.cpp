// Host tests of what allows the main board's servos their power: the policy (power_policy.h), the pack check
// (pack_check.h) and the charger's registers it drives (bq25887.h), on the I2C register fake.

#define HEXAPOD_BOARD MAIN_BOARD

#include <unity.h>

#include <peripherals/drivers/bq25887.h>
#include <power/pack_check.h>
#include <power/power_policy.h>

namespace {

using Pack = PowerPolicy::PackCheck;
constexpr uint8_t CHARGER = 0x6B;

I2CBus& bus() { return I2CBus::instance(); }

// A robot started on a good battery with USB out.
PowerPolicy ready(float volts = 7.8f) {
    PowerPolicy policy;
    policy.chargerPolled(false);
    policy.packChecked(Pack::PRESENT);
    policy.batteryRead(volts, 0);
    return policy;
}

bool charging() { return bus().registers[CHARGER][0x06] & 0x08; }
bool loaded() { return bus().registers[CHARGER][0x02] & 0x40; }

} // namespace

void setUp() {
    bus().reset();
    auto& chip = bus().registers[CHARGER];
    chip = {};
    chip[0x02] = 0x84; // the resets of the datasheet's register table
    chip[0x06] = 0x7D;
}
void tearDown() {}

void test_the_servos_wait_for_the_charger_a_pack_and_a_voltage() {
    PowerPolicy policy;
    TEST_ASSERT_TRUE(policy.block() == ServoBlock::CHECKING);
    policy.packChecked(Pack::PRESENT);
    policy.batteryRead(7.8f, 0);
    TEST_ASSERT_TRUE(policy.block() == ServoBlock::CHECKING);
    policy.chargerPolled(false);
    TEST_ASSERT_TRUE(policy.block() == ServoBlock::CHECKING);
    policy.packChecked(Pack::PRESENT);
    TEST_ASSERT_TRUE(policy.block() == ServoBlock::CHECKING);
    policy.batteryRead(7.8f, 0);
    TEST_ASSERT_TRUE(policy.block() == ServoBlock::NONE);
}

void test_usb_blocks_and_its_removal_asks_for_the_pack_again() {
    PowerPolicy policy = ready();
    TEST_ASSERT_TRUE(policy.chargerPolled(true));
    TEST_ASSERT_TRUE(policy.block() == ServoBlock::USB);
    policy.packChecked(Pack::PRESENT);
    TEST_ASSERT_TRUE(policy.block() == ServoBlock::USB);
    TEST_ASSERT_TRUE(policy.chargerPolled(false));
    TEST_ASSERT_TRUE(policy.packUnproven());
    TEST_ASSERT_TRUE(policy.block() == ServoBlock::CHECKING);
}

void test_no_pack_blocks() {
    PowerPolicy policy = ready();
    policy.packChecked(Pack::ABSENT);
    TEST_ASSERT_TRUE(policy.block() == ServoBlock::NO_PACK);
}

void test_a_charger_silent_for_five_polls_blocks_until_it_answers() {
    PowerPolicy policy = ready();
    for (int i = 0; i < 4; i++) policy.chargerPolled(std::nullopt);
    TEST_ASSERT_TRUE(policy.block() == ServoBlock::NONE);
    policy.chargerPolled(std::nullopt);
    TEST_ASSERT_TRUE(policy.block() == ServoBlock::CHARGER);
    policy.chargerPolled(false);
    TEST_ASSERT_TRUE(policy.block() == ServoBlock::NONE);
}

void test_a_sag_shorter_than_the_limit_is_forgiven_and_a_longer_one_is_latched() {
    PowerPolicy policy = ready();
    policy.batteryRead(6.3f, 1000);
    policy.batteryRead(6.3f, 3900);
    policy.batteryRead(6.6f, 3950);
    policy.batteryRead(6.3f, 4100);
    policy.batteryRead(6.3f, 7000);
    TEST_ASSERT_TRUE(policy.block() == ServoBlock::NONE);
    policy.batteryRead(6.3f, 7100);
    TEST_ASSERT_TRUE(policy.block() == ServoBlock::BATTERY_LOW);
    TEST_ASSERT_TRUE(policy.sleeps());
    policy.batteryRead(8.0f, 8000);
    TEST_ASSERT_TRUE(policy.sleeps());
}

void test_a_start_between_the_two_limits_goes_back_to_sleep_unless_usb_is_in() {
    TEST_ASSERT_TRUE(ready(6.8f).sleeps());
    TEST_ASSERT_FALSE(ready(6.95f).sleeps());

    PowerPolicy onUsb;
    onUsb.chargerPolled(true);
    onUsb.packChecked(Pack::PRESENT);
    onUsb.batteryRead(6.8f, 0);
    TEST_ASSERT_FALSE(onUsb.sleeps());
    onUsb.chargerPolled(false);
    onUsb.packChecked(Pack::PRESENT);
    onUsb.batteryRead(6.8f, 1000);
    TEST_ASSERT_TRUE(onUsb.sleeps());
}

void test_usb_keeps_a_robot_with_a_low_battery_awake_but_without_servos() {
    PowerPolicy policy = ready(6.8f);
    policy.chargerPolled(true);
    TEST_ASSERT_FALSE(policy.sleeps());
    TEST_ASSERT_TRUE(policy.block() == ServoBlock::BATTERY_LOW);
}

void test_the_charger_reads_usb_from_either_status() {
    Bq25887 charger(bus(), CHARGER);
    TEST_ASSERT_TRUE(charger.usbPresent() == false);
    bus().registers[CHARGER][0x0C] = 0x80;
    TEST_ASSERT_TRUE(charger.usbPresent() == true);
    bus().registers[CHARGER][0x0C] = 0x40; // a poor source: no power good
    TEST_ASSERT_TRUE(charger.usbPresent() == true);
    bus().registers[CHARGER][0x0C] = 0x02; // the input current optimizer alone
    TEST_ASSERT_TRUE(charger.usbPresent() == false);
    bus().absent.insert(CHARGER);
    TEST_ASSERT_FALSE(charger.usbPresent().has_value());
}

void test_a_pack_is_what_holds_the_voltage_for_a_second_under_load() {
    Bq25887 charger(bus(), CHARGER);
    PackCheck check(charger);
    for (const float volts : {7.4f, 0.4f}) {
        check.start(0);
        TEST_ASSERT_FALSE(charging());
        TEST_ASSERT_TRUE(loaded());
        TEST_ASSERT_FALSE(check.step(volts, 900).has_value());
        const auto result = check.step(volts, 1000);
        TEST_ASSERT_TRUE(result == (volts > 1.0f ? Pack::PRESENT : Pack::ABSENT));
        TEST_ASSERT_EQUAL_HEX8(0x7D, bus().registers[CHARGER][0x06]);
        TEST_ASSERT_EQUAL_HEX8(0x84, bus().registers[CHARGER][0x02]);
        TEST_ASSERT_FALSE(check.running());
    }
}

void test_a_load_that_does_not_switch_on_proves_nothing_and_charging_comes_back() {
    Bq25887 charger(bus(), CHARGER);
    PackCheck check(charger);
    bus().writeOverride = [](uint8_t, uint8_t reg, const uint8_t*, size_t) -> std::optional<esp_err_t> {
        return reg == 0x02 ? std::optional<esp_err_t>(ESP_FAIL) : std::nullopt;
    };
    check.start(0);
    TEST_ASSERT_FALSE(charging());
    TEST_ASSERT_FALSE(check.step(7.4f, 1000).has_value());
    TEST_ASSERT_TRUE(charging());
    TEST_ASSERT_TRUE(check.running());
    bus().writeOverride = nullptr;
    TEST_ASSERT_TRUE(check.step(7.4f, 1100) == Pack::UNKNOWN);
    TEST_ASSERT_TRUE(charging());
}

void test_a_check_started_over_waits_its_whole_second() {
    Bq25887 charger(bus(), CHARGER);
    PackCheck check(charger);
    check.start(0);
    check.start(800);
    TEST_ASSERT_FALSE(check.step(7.4f, 1000).has_value());
    TEST_ASSERT_TRUE(check.step(0.2f, 1800) == Pack::ABSENT);

    check.start(2000);
    bus().absent.insert(CHARGER);
    check.start(2500);
    bus().absent.clear();
    TEST_ASSERT_TRUE(check.step(7.4f, 3000) == Pack::UNKNOWN);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_the_servos_wait_for_the_charger_a_pack_and_a_voltage);
    RUN_TEST(test_usb_blocks_and_its_removal_asks_for_the_pack_again);
    RUN_TEST(test_no_pack_blocks);
    RUN_TEST(test_a_charger_silent_for_five_polls_blocks_until_it_answers);
    RUN_TEST(test_a_sag_shorter_than_the_limit_is_forgiven_and_a_longer_one_is_latched);
    RUN_TEST(test_a_start_between_the_two_limits_goes_back_to_sleep_unless_usb_is_in);
    RUN_TEST(test_usb_keeps_a_robot_with_a_low_battery_awake_but_without_servos);
    RUN_TEST(test_the_charger_reads_usb_from_either_status);
    RUN_TEST(test_a_pack_is_what_holds_the_voltage_for_a_second_under_load);
    RUN_TEST(test_a_load_that_does_not_switch_on_proves_nothing_and_charging_comes_back);
    RUN_TEST(test_a_check_started_over_waits_its_whole_second);
    return UNITY_END();
}
