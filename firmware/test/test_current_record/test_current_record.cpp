// Host tests of the measuring build's record of the servos' currents and of its sensors' limits. That every reading
// gets into the record is test_overload_guard's.

#define HEXAPOD_BOARD MAIN_BOARD
#define CURRENT_LOG 1

#include <unity.h>

#include <power/current_record.h>
#include <power/leg_supplies.h>
#include <robot_gaits.h>

void setUp() {}
void tearDown() {}

// Only the sensors call sooner: what cuts is the guard's.
void test_the_sensors_call_from_8500_ma_a_side() {
    TEST_ASSERT_EQUAL(8500, LegSupplies::LIMITS.sum);
    TEST_ASSERT_EQUAL(7500, LegSupplies::LIMITS.channel);
    TEST_ASSERT_EQUAL(19000, OverloadGuard::LIMIT_MA);
}

void test_the_measuring_build_refuses_the_sprint_too() {
    TEST_ASSERT_FALSE(robotWalks(GaitType::SPRINT));
    for (const GaitType gait : {GaitType::WALK, GaitType::RUN, GaitType::STEADY_RUN})
        TEST_ASSERT_TRUE(robotWalks(gait));
}

// What simulation/tests/test_main_board_currents.py reads.
void test_the_records_bytes_and_its_end() {
    CurrentRecord::Entry entries[3];
    CurrentRecord record;
    record.ended(1, ServoBlock::NONE); // it was not on
    record.on(1);
    TEST_ASSERT_EQUAL(1, record.lost()); // no memory
    record.clear();
    record.keepIn(entries, 3);
    record.on(0x100000005);
    record.reading({OverloadGuard::Reading::SUM, 1}, 0x01020304, 9500);
    record.ended(7, ServoBlock::OVERLOAD);
    record.ended(8, ServoBlock::OVERLOAD);
    TEST_ASSERT_EQUAL(3, record.size());
    TEST_ASSERT_EQUAL(0, record.lost());
    const uint8_t bytes[] = {5, 0, 0, 0, 0, 0, 3, 0, 4, 3, 2, 1, 0x1C, 0x25, 0, 1, 7, 0, 0, 0, 10, 0, 4, 0};
    TEST_ASSERT_EQUAL_UINT8_ARRAY(bytes, entries, sizeof(bytes));
    record.on(9);
    TEST_ASSERT_EQUAL(3, record.size());
    TEST_ASSERT_EQUAL(1, record.lost());
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_the_sensors_call_from_8500_ma_a_side);
    RUN_TEST(test_the_measuring_build_refuses_the_sprint_too);
    RUN_TEST(test_the_records_bytes_and_its_end);
    return UNITY_END();
}
