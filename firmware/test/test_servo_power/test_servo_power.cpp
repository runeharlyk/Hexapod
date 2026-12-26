// Host tests of the order in which the main board's servos get and lose their power (ServoController on a board that
// switches the supply): the supply only onto two boards seen to run limp and with the overload alarm watching, the
// outputs only onto six empty legs with their 6 V and onto pulses that arrived, and all of it off after a fault in any
// step.

#define HEXAPOD_BOARD MAIN_BOARD

#include <unity.h>

#include <algorithm>
#include <array>
#include <memory>
#include <string>
#include <servos_in_turn.h>
#include "../../include/peripherals/servo_controller.h"

namespace {

constexpr uint8_t RIGHT_BOARD = 0x41;
constexpr uint8_t LEFT_BOARD = 0x40;
constexpr uint8_t MODE1 = 0x00;
constexpr uint8_t LED0_ON_L = 0x06;
constexpr uint8_t ALL_LED_OFF_H = 0xFD;
constexpr uint8_t PRE_SCALE = 0xFE;
constexpr uint8_t SLEEP = 0x10;
constexpr uint8_t RIGHT_CURRENTS = 0x42;
constexpr uint8_t LEFT_CURRENTS = 0x43;
constexpr uint8_t LEG_VOLTAGE[] = {0x02, 0x04, 0x06};
constexpr int SUPPLY = 14;
constexpr int OUTPUTS_OFF = 42;
constexpr int64_t TICK_US = 5000;

// Of a channel's four registers: the count the pulse ends at less the one it begins at.
int pulseWidth(const uint8_t* led) { return (led[2] | led[3] << 8) - (led[0] | led[1] << 8); }

I2CBus& bus() { return I2CBus::instance(); }

bool supplied() { return fake_gpio::levels[SUPPLY] == 1; }
bool outputsOn() { return fake_gpio::levels[OUTPUTS_OFF] == 0; }

void powerOnChip(uint8_t addr) {
    auto& chip = bus().registers[addr];
    chip = {};
    chip[MODE1] = 0x11;
    chip[PRE_SCALE] = 0x1E;
}

void powerOnSensor(uint8_t addr) {
    auto& sensor = bus().words[addr];
    sensor = {};
    sensor[0x00] = 0x7127;
    for (const uint8_t limit : {0x07, 0x09, 0x0B}) sensor[limit] = 0x7FF8;
    sensor[0x0E] = 0x7FFE;
    sensor[0x0F] = 0x0002;
    for (const uint8_t leg : LEG_VOLTAGE) sensor[leg] = 6000;
}

// Shunts alone at 140 us, all three summed, 9.5 A over 20 mOhm, 7.5 A a leg.
void assertAlarmSet(uint8_t addr, const char* step) {
    TEST_ASSERT_EQUAL_HEX16_MESSAGE(0x7005, bus().words[addr][0x00], step);
    TEST_ASSERT_EQUAL_HEX16_MESSAGE(0x251C, bus().words[addr][0x0E], step);
    for (const uint8_t limit : {0x07, 0x09, 0x0B})
        TEST_ASSERT_EQUAL_HEX16_MESSAGE(0x7530, bus().words[addr][limit], step);
    TEST_ASSERT_EQUAL_HEX16_MESSAGE(0x7000, bus().words[addr][0x0F], step);
}

std::unique_ptr<ServoController> controller;

// One control tick that writes a pose, unless `angles` is false, as in IDLE.
void tick(bool angles = true) {
    host_clock::advance(TICK_US);
    controller->startTick();
    if (angles) {
        float pose[NUM_SERVO] = {};
        controller->setAngles(pose, CoxaTravel::SERVO);
        controller->updateServoState();
    }
    controller->endTick();
}

void walk() {
    TEST_ASSERT_TRUE(controller->activate());
    tick();
    TEST_ASSERT_TRUE(supplied());
    TEST_ASSERT_TRUE(outputsOn());
}

void assertUnpowered(const char* step) {
    TEST_ASSERT_FALSE_MESSAGE(supplied(), step);
    TEST_ASSERT_FALSE_MESSAGE(outputsOn(), step);
    TEST_ASSERT_FALSE_MESSAGE(controller->powered(), step);
    TEST_ASSERT_EQUAL_MESSAGE(0, controller->driven(), step);
    TEST_ASSERT_FALSE_MESSAGE(overload_alarm::watching, step);
    TEST_ASSERT_TRUE_MESSAGE(supplyClaim.heldBy(SupplyUser::NOBODY), step);
}

} // namespace

void setUp() {
    host_bus::resetAll();
    bus().reset();
    powerOnChip(RIGHT_BOARD);
    powerOnChip(LEFT_BOARD);
    powerOnSensor(RIGHT_CURRENTS);
    powerOnSensor(LEFT_CURRENTS);
    servo_supply::cut();
    overload_alarm::release();
    overload_alarm::cutFor = ServoBlock::NONE;
    overload_alarm::beforeSwitching = nullptr;
    for (const SupplyUser user : {SupplyUser::ROBOT, SupplyUser::BENCH, SupplyUser::UPDATE}) supplyClaim.giveBack(user);
    servo_supply::block = ServoBlock::NONE;
    servo_supply::lastOff = ServoBlock::NONE;
    controller = std::make_unique<ServoController>();
    controller->begin();
}
void tearDown() { controller.reset(); }

void test_the_supply_comes_up_only_onto_two_boards_running_with_every_channel_off() {
    bool raisedEarly = false;
    bus().writeOverride = [&](uint8_t addr, uint8_t, const uint8_t*, size_t) -> std::optional<esp_err_t> {
        if (addr == RIGHT_BOARD || addr == LEFT_BOARD) raisedEarly |= supplied() || outputsOn();
        return std::nullopt;
    };
    TEST_ASSERT_TRUE(controller->activate());
    TEST_ASSERT_FALSE(raisedEarly);
    TEST_ASSERT_TRUE(supplied());
    TEST_ASSERT_FALSE(outputsOn());
    for (const uint8_t addr : {RIGHT_BOARD, LEFT_BOARD}) {
        TEST_ASSERT_EQUAL(0, bus().registers[addr][MODE1] & SLEEP);
        TEST_ASSERT_EQUAL_HEX8(0x10, bus().registers[addr][ALL_LED_OFF_H]);
        TEST_ASSERT_EQUAL_HEX8(121, bus().registers[addr][PRE_SCALE]);
    }
}

void test_the_outputs_come_on_only_after_the_first_pose_reached_both_boards() {
    controller->activate();
    int legs = 0;
    bus().writeOverride = [&](uint8_t, uint8_t reg, const uint8_t*, size_t) -> std::optional<esp_err_t> {
        if (reg >= LED0_ON_L && reg < LED0_ON_L + 4 * 9) {
            TEST_ASSERT_FALSE(outputsOn());
            legs++;
        }
        return std::nullopt;
    };
    tick();
    TEST_ASSERT_EQUAL(2 * 5, legs);
    TEST_ASSERT_TRUE(outputsOn());
}

void test_the_outputs_stay_off_while_nothing_is_written() {
    controller->activate();
    for (int i = 0; i < 20; i++) tick(false);
    TEST_ASSERT_TRUE(supplied());
    TEST_ASSERT_FALSE(outputsOn());
}

void test_one_joint_or_a_pulse_of_the_servo_page_turns_the_outputs_on() {
    controller->activate();
    controller->startTick();
    controller->setJointAngle(4, 10.0f);
    controller->endTick();
    TEST_ASSERT_TRUE(outputsOn());

    controller->deactivate();
    controller->activate();
    controller->servoEvent({4, 306});
    tick(false);
    TEST_ASSERT_TRUE(outputsOn());
}

// The page's pulses come on another task, so nothing but the tick may touch the bus or the outputs for them.
void test_a_pulse_of_the_servo_page_waits_for_the_tick_and_the_newest_counts() {
    controller->activate();
    bus().writes.clear();
    fake_gpio::writes.clear();
    controller->servoEvent({4, 250});
    controller->servoEvent({4, 306});
    TEST_ASSERT_EQUAL(0, bus().writes.size());
    TEST_ASSERT_EQUAL(0, fake_gpio::writes.size());
    tick(false);
    TEST_ASSERT_EQUAL(1, bus().writes.size());
    TEST_ASSERT_EQUAL(306, pulseWidth(bus().writes[0].bytes.data()));
    tick(false);
    TEST_ASSERT_EQUAL(1, bus().writes.size());
}

void test_a_pulse_of_the_servo_page_that_fails_leaves_the_outputs_off() {
    controller->activate();
    int written = 0;
    bus().writeOverride = [&](uint8_t, uint8_t reg, const uint8_t*, size_t) -> std::optional<esp_err_t> {
        if (reg < LED0_ON_L || reg >= LED0_ON_L + 4 * 16) return std::nullopt;
        TEST_ASSERT_FALSE(outputsOn());
        // The first of two to the same board.
        return written++ == 0 ? std::optional(ESP_FAIL) : std::nullopt;
    };
    fake_gpio::writes.clear();
    controller->servoEvent({4, 306});
    controller->servoEvent({5, 306});
    tick(false);
    TEST_ASSERT_EQUAL(2, written);
    assertUnpowered("the page's pulse");
    TEST_ASSERT_TRUE(servo_supply::lastOff == ServoBlock::SERVO_BOARD);
    for (const auto& write : fake_gpio::writes) TEST_ASSERT_FALSE(write == std::make_pair(OUTPUTS_OFF, 0));
}

void test_a_pulse_of_the_servo_page_is_dropped_while_the_servos_are_off() {
    bus().writes.clear();
    controller->servoEvent({4, 306});
    tick(false);
    TEST_ASSERT_EQUAL(0, bus().writes.size());

    controller->servoEvent({4, 306});
    controller->activate();
    tick(false);
    TEST_ASSERT_FALSE(outputsOn());
}

void test_every_block_keeps_the_servos_off_and_is_kept_as_the_reason() {
    const uint32_t before = servo_supply::offs;
    for (const ServoBlock block :
         {ServoBlock::CHECKING, ServoBlock::NO_PACK, ServoBlock::USB, ServoBlock::CHARGER, ServoBlock::BATTERY_LOW}) {
        servo_supply::block = block;
        TEST_ASSERT_FALSE(controller->activate());
        assertUnpowered(name(block));
        TEST_ASSERT_TRUE(servo_supply::lastOff == block);
    }
    TEST_ASSERT_EQUAL(before + 5, servo_supply::offs);
    TEST_ASSERT_FALSE(controller->activate());
    TEST_ASSERT_EQUAL(before + 6, servo_supply::offs);
}

// Refuses each write and each read of the switching-on in turn, on either board, until one attempt meets no refusal.
void test_a_transfer_that_fails_in_any_step_of_switching_on_leaves_the_servos_unpowered() {
    // begin() clears the outputs a second time and MODE1's writes read it first, so these alone may fail unseen: the
    // chip is then found in the state asked for.
    int refused = 0;
    for (int failing = 0;; failing++) {
        setUp();
        int transfer = 0;
        std::string step;
        const auto refuse = [&](uint8_t addr, uint8_t reg, const char* kind) -> std::optional<esp_err_t> {
            if (transfer++ != failing) return std::nullopt;
            step = std::string(kind) + " " + std::to_string(reg) + " of " + std::to_string(addr);
            return ESP_FAIL;
        };
        bus().writeOverride = [&](uint8_t addr, uint8_t reg, const uint8_t*, size_t) {
            return refuse(addr, reg, "write");
        };
        bus().readOverride = [&](uint8_t addr, uint8_t reg, uint8_t*, size_t) { return refuse(addr, reg, "read"); };
        const bool on = controller->activate();
        if (on) tick();
        bus().writeOverride = nullptr;
        bus().readOverride = nullptr;
        if (step.empty()) {
            TEST_ASSERT_TRUE(outputsOn());
            break;
        }
        if (controller->powered()) {
            for (const uint8_t addr : {RIGHT_BOARD, LEFT_BOARD}) {
                TEST_ASSERT_EQUAL_MESSAGE(0x20, bus().registers[addr][MODE1] & 0x30, step.c_str());
                TEST_ASSERT_EQUAL_MESSAGE(121, bus().registers[addr][PRE_SCALE], step.c_str());
            }
            assertAlarmSet(RIGHT_CURRENTS, step.c_str());
            assertAlarmSet(LEFT_CURRENTS, step.c_str());
            TEST_ASSERT_TRUE_MESSAGE(overload_alarm::watching, step.c_str());
            continue;
        }
        refused++;
        assertUnpowered(step.c_str());
        TEST_ASSERT_TRUE(servo_supply::lastOff == ServoBlock::SERVO_BOARD ||
                         servo_supply::lastOff == ServoBlock::CURRENT_SENSOR);
    }
    TEST_ASSERT_GREATER_THAN(20, refused);
}

// Set and read back before the supply rises, and with it up never without: while the voltages are measured too the
// sum's and the legs' limits go on, on shunts and voltages in turn.
void test_the_alarm_watches_from_before_the_supply_rises_until_the_end() {
    bool raised = false;
    overload_alarm::beforeSwitching = [&] {
        raised = true;
        TEST_ASSERT_TRUE(overload_alarm::watching);
        TEST_ASSERT_TRUE(overload_alarm::starting);
        assertAlarmSet(RIGHT_CURRENTS, "right");
        assertAlarmSet(LEFT_CURRENTS, "left");
    };
    bus().readOverride = [](uint8_t addr, uint8_t, uint8_t*, size_t) -> std::optional<esp_err_t> {
        if (!supplied()) return std::nullopt;
        TEST_ASSERT_TRUE(overload_alarm::watching);
        TEST_ASSERT_EQUAL_HEX16(0x5, bus().words[RIGHT_CURRENTS][0x00] & 0x5);
        TEST_ASSERT_EQUAL_HEX16(0x5, bus().words[LEFT_CURRENTS][0x00] & 0x5);
        return std::nullopt;
    };
    TEST_ASSERT_TRUE(controller->activate());
    TEST_ASSERT_TRUE(raised);
    TEST_ASSERT_TRUE(overload_alarm::watching);
    TEST_ASSERT_FALSE(overload_alarm::starting);
    TEST_ASSERT_FALSE(outputsOn());
    assertAlarmSet(RIGHT_CURRENTS, "right");
    assertAlarmSet(LEFT_CURRENTS, "left");
}

// Between the check for a cut and the switching, where the alarm's interrupt may come.
void test_a_cut_just_before_the_supply_or_the_outputs_is_not_undone() {
    overload_alarm::beforeSwitching = [] { overload_alarm::trip(ServoBlock::OVERLOAD); };
    fake_gpio::writes.clear();
    TEST_ASSERT_FALSE(controller->activate());
    TEST_ASSERT_TRUE(servo_supply::lastOff == ServoBlock::OVERLOAD);
    for (const auto& write : fake_gpio::writes) TEST_ASSERT_FALSE(write == std::make_pair(SUPPLY, 1));

    overload_alarm::beforeSwitching = nullptr;
    controller->activate();
    overload_alarm::beforeSwitching = [] { overload_alarm::trip(ServoBlock::OVERLOAD); };
    fake_gpio::writes.clear();
    tick();
    for (const auto& write : fake_gpio::writes) TEST_ASSERT_FALSE(write == std::make_pair(OUTPUTS_OFF, 0));
    tick();
    assertUnpowered("cut before the outputs");
    TEST_ASSERT_TRUE(servo_supply::lastOff == ServoBlock::OVERLOAD);
}

void test_a_cut_during_the_start_names_itself() {
    bus().readOverride = [](uint8_t, uint8_t reg, uint8_t*, size_t) -> std::optional<esp_err_t> {
        if (supplied() && reg == LEG_VOLTAGE[0]) overload_alarm::trip(ServoBlock::OVERLOAD);
        return std::nullopt;
    };
    TEST_ASSERT_FALSE(controller->activate());
    assertUnpowered("cut during the start");
    TEST_ASSERT_TRUE(servo_supply::lastOff == ServoBlock::OVERLOAD);
}

void test_a_slow_supply_is_no_fault() {
    int polls = 0;
    bus().readOverride = [&](uint8_t addr, uint8_t reg, uint8_t* data, size_t) -> std::optional<esp_err_t> {
        if (addr != LEFT_CURRENTS || reg != LEG_VOLTAGE[2]) return std::nullopt;
        TEST_ASSERT_TRUE(supplied());
        const int mv = 1000 * ++polls;
        data[0] = mv >> 8;
        data[1] = mv & 0xFF;
        return ESP_OK;
    };
    TEST_ASSERT_TRUE(controller->activate());
    TEST_ASSERT_EQUAL(6, polls);
}

// An update takes the supply in one step (supply_claim.h), long before the power task tells of it.
void test_the_robot_and_an_update_keep_each_other_out() {
    TEST_ASSERT_NULL(supplyClaim.takeForUpdate());
    TEST_ASSERT_TRUE(servo_supply::block == ServoBlock::NONE);
    TEST_ASSERT_FALSE(controller->activate());
    TEST_ASSERT_FALSE(supplied());
    TEST_ASSERT_TRUE(servo_supply::lastOff == ServoBlock::UPDATING);
    // The update stops the motion, which must not end its claim.
    controller->deactivate();
    TEST_ASSERT_TRUE(supplyClaim.heldBy(SupplyUser::UPDATE));
    TEST_ASSERT_EQUAL_STRING("An update is already running", supplyClaim.takeForUpdate());
    supplyClaim.giveBack(SupplyUser::UPDATE);

    controller->activate(); // before any pulse
    TEST_ASSERT_EQUAL_STRING("An update needs the servos switched off first", supplyClaim.takeForUpdate());
    tick();
    TEST_ASSERT_TRUE(outputsOn());
    bool early = false;
    bus().writeOverride = [&](uint8_t, uint8_t, const uint8_t*, size_t) -> std::optional<esp_err_t> {
        early |= supplied();
        return std::nullopt;
    };
    controller->deactivate();
    TEST_ASSERT_FALSE(early);
    TEST_ASSERT_NULL(supplyClaim.takeForUpdate());
}

void test_a_leg_without_its_voltage_or_with_too_much_leaves_the_servos_unpowered() {
    for (const uint8_t addr : {RIGHT_CURRENTS, LEFT_CURRENTS}) {
        for (const uint8_t leg : LEG_VOLTAGE) {
            for (const uint16_t mv : {0, 5000, 7400}) {
                setUp();
                bus().words[addr][leg] = mv;
                TEST_ASSERT_FALSE(controller->activate());
                assertUnpowered("leg voltage");
                TEST_ASSERT_TRUE(servo_supply::lastOff == ServoBlock::SUPPLY);
            }
        }
    }
}

constexpr uint8_t LEG_CURRENT[] = {0x01, 0x03, 0x05};
constexpr int QUARTERS = 4; // of a milliamp, a channel's register

// A fault too small for the overload alarm and for the supply's voltage to show.
void test_a_leg_that_draws_current_before_its_pulses_leaves_the_servos_unpowered() {
    for (const uint8_t addr : {RIGHT_CURRENTS, LEFT_CURRENTS}) {
        for (const uint8_t leg : LEG_CURRENT) {
            setUp();
            bus().words[addr][leg] = 30 * QUARTERS;
            walk();
            controller->deactivate();
            for (const int milliamps : {104, 5000}) {
                bus().words[addr][leg] = milliamps * QUARTERS;
                TEST_ASSERT_FALSE(controller->activate());
                assertUnpowered("leg load");
                TEST_ASSERT_TRUE(servo_supply::lastOff == ServoBlock::LEG_LOAD);
            }
        }
    }
}

// As the servos' own capacitors do.
void test_a_current_that_dies_away_is_no_fault() {
    int polls = 0;
    bus().readOverride = [&](uint8_t addr, uint8_t reg, uint8_t* data, size_t) -> std::optional<esp_err_t> {
        if (addr != RIGHT_CURRENTS || reg != LEG_CURRENT[0]) return std::nullopt;
        TEST_ASSERT_TRUE(overload_alarm::watching);
        TEST_ASSERT_FALSE(outputsOn());
        const int raw = polls++ < 5 ? 2000 * QUARTERS : 0;
        data[0] = raw >> 8;
        data[1] = raw & 0xFF;
        return ESP_OK;
    };
    TEST_ASSERT_TRUE(controller->activate());
    TEST_ASSERT_EQUAL(7, polls); // and once more behind the voltages
}

// Nothing draws current before its voltage is there.
void test_a_leg_whose_load_shows_only_with_its_voltage_leaves_the_servos_unpowered() {
    bool voltagesSeen = false;
    bus().readOverride = [&](uint8_t addr, uint8_t reg, uint8_t* data, size_t) -> std::optional<esp_err_t> {
        voltagesSeen |= addr == LEFT_CURRENTS && reg == LEG_VOLTAGE[2];
        if (addr != RIGHT_CURRENTS || reg != LEG_CURRENT[1]) return std::nullopt;
        const int raw = voltagesSeen ? 1000 * QUARTERS : 0;
        data[0] = raw >> 8;
        data[1] = raw & 0xFF;
        return ESP_OK;
    };
    TEST_ASSERT_FALSE(controller->activate());
    TEST_ASSERT_TRUE(servo_supply::lastOff == ServoBlock::LEG_LOAD);
}

// The registers read zero until a round of currents has followed the round of voltages.
void test_a_reading_from_before_the_first_round_proves_nothing() {
    int64_t setAt = 0;
    bus().writeOverride = [&](uint8_t addr, uint8_t reg, const uint8_t* data, size_t) -> std::optional<esp_err_t> {
        if (addr == LEFT_CURRENTS && reg == 0x00 && data[1] == 0x05) setAt = host_clock::nowUs();
        return std::nullopt;
    };
    bus().readOverride = [&](uint8_t addr, uint8_t reg, uint8_t* data, size_t) -> std::optional<esp_err_t> {
        if (addr != LEFT_CURRENTS || reg != LEG_CURRENT[2]) return std::nullopt;
        const int raw = host_clock::nowUs() - setAt < 920 ? 0 : 6000 * QUARTERS;
        data[0] = raw >> 8;
        data[1] = raw & 0xFF;
        return ESP_OK;
    };
    TEST_ASSERT_FALSE(controller->activate());
    TEST_ASSERT_TRUE(servo_supply::lastOff == ServoBlock::LEG_LOAD);
}

void test_a_bus_that_hangs_while_the_supply_rises_does_not_stretch_the_wait() {
    bus().readOverride = [](uint8_t, uint8_t, uint8_t*, size_t) -> std::optional<esp_err_t> {
        if (!supplied()) return std::nullopt;
        host_clock::advance(20000);
        return ESP_FAIL;
    };
    const int64_t start = host_clock::nowUs();
    TEST_ASSERT_FALSE(controller->activate());
    TEST_ASSERT_LESS_OR_EQUAL(100000, host_clock::nowUs() - start);
    assertUnpowered("hung bus");
}

void test_a_missing_current_sensor_leaves_the_servos_unpowered() {
    for (const uint8_t addr : {RIGHT_CURRENTS, LEFT_CURRENTS}) {
        setUp();
        bus().absent.insert(addr);
        fake_gpio::writes.clear();
        TEST_ASSERT_FALSE(controller->activate());
        assertUnpowered("missing sensor");
        TEST_ASSERT_TRUE(servo_supply::lastOff == ServoBlock::CURRENT_SENSOR);
        for (const auto& write : fake_gpio::writes) TEST_ASSERT_FALSE(write == std::make_pair(SUPPLY, 1));
    }
}

void test_a_sensor_that_drops_its_alarm_limit_leaves_the_servos_unpowered() {
    bus().writeOverride = [](uint8_t addr, uint8_t reg, const uint8_t*, size_t) -> std::optional<esp_err_t> {
        if (addr == LEFT_CURRENTS && reg == 0x0E) return ESP_OK;
        return std::nullopt;
    };
    TEST_ASSERT_FALSE(controller->activate());
    assertUnpowered("limit");
}

void test_a_cut_by_the_alarm_switches_the_servos_off_until_they_are_asked_for_again() {
    for (const ServoBlock why : {ServoBlock::OVERLOAD, ServoBlock::CURRENT_SENSOR}) {
        setUp();
        walk();
        overload_alarm::trip(why);
        tick();
        assertUnpowered(name(why));
        TEST_ASSERT_TRUE(controller->takeLoss());
        TEST_ASSERT_TRUE(servo_supply::lastOff == why);
        for (int i = 0; i < 200; i++) tick();
        assertUnpowered("nobody asked");
        walk();
        TEST_ASSERT_TRUE(servo_supply::lastOff == ServoBlock::NONE);
    }
}

// A cut that comes before the first pulses must not be followed by the outputs.
void test_a_cut_before_the_first_pose_keeps_the_outputs_off() {
    controller->activate();
    overload_alarm::trip(ServoBlock::OVERLOAD);
    fake_gpio::writes.clear();
    tick();
    assertUnpowered("before the first pose");
    for (const auto& write : fake_gpio::writes) TEST_ASSERT_FALSE(write == std::make_pair(OUTPUTS_OFF, 0));
}

// 400 kHz, nine bits a byte, the address and the register before the data: the overload alarm's proof waits behind at
// most one of these.
void test_no_write_to_a_servo_board_holds_the_bus_longer_than_300_us() {
    walk();
    bus().writes.clear();
    for (int i = 0; i < 4; i++) tick();
    TEST_ASSERT_EQUAL(4 * 5, bus().writes.size());
    for (const FakeWrite& write : bus().writes) TEST_ASSERT_LESS_THAN(300, (write.bytes.size() + 2) * 9 * 1000 / 400);
}

void test_a_missing_board_leaves_the_servos_unpowered() {
    for (const uint8_t addr : {RIGHT_BOARD, LEFT_BOARD}) {
        setUp();
        bus().absent.insert(addr);
        TEST_ASSERT_FALSE(controller->activate());
        assertUnpowered("missing");
        bus().absent.clear();
        walk();
    }
}

void test_a_board_that_does_not_wake_leaves_the_servos_unpowered() {
    // It acknowledges every write and stays asleep.
    bus().readOverride = [](uint8_t addr, uint8_t reg, uint8_t* data, size_t) -> std::optional<esp_err_t> {
        if (addr != LEFT_BOARD || reg != MODE1) return std::nullopt;
        *data = 0x30;
        return ESP_OK;
    };
    TEST_ASSERT_FALSE(controller->activate());
    assertUnpowered("asleep");
}

void test_a_first_pose_that_misses_one_board_takes_the_power_away() {
    for (const uint8_t addr : {RIGHT_BOARD, LEFT_BOARD}) {
        setUp();
        controller->activate();
        bus().absent.insert(addr);
        tick();
        assertUnpowered("first pose");
        TEST_ASSERT_TRUE(controller->takeLoss());
        TEST_ASSERT_FALSE(controller->takeLoss());
    }
}

void test_a_glitch_on_the_way_keeps_the_power_and_a_dead_board_takes_it() {
    walk();
    bus().absent.insert(LEFT_BOARD);
    for (int i = 0; i < 4; i++) tick(); // two of them write the left board
    TEST_ASSERT_TRUE(outputsOn());
    TEST_ASSERT_FALSE(controller->takeLoss());
    for (int i = 0; i < 2; i++) tick();
    assertUnpowered("dead board");
    TEST_ASSERT_TRUE(controller->takeLoss());
}

void test_switching_off_cuts_the_outputs_then_the_supply_before_it_needs_the_bus() {
    walk();
    fake_gpio::writes.clear();
    size_t cutBefore = 0;
    bus().attempts.clear();
    bus().writeOverride = [&](uint8_t, uint8_t, const uint8_t*, size_t) -> std::optional<esp_err_t> {
        if (!cutBefore) cutBefore = fake_gpio::writes.size();
        return ESP_FAIL;
    };
    bus().readOverride = [](uint8_t, uint8_t, uint8_t*, size_t) -> std::optional<esp_err_t> { return ESP_FAIL; };
    controller->deactivate();
    assertUnpowered("dead bus");
    TEST_ASSERT_EQUAL(2, cutBefore);
    TEST_ASSERT_TRUE(fake_gpio::writes[0] == std::make_pair(OUTPUTS_OFF, 1));
    TEST_ASSERT_TRUE(fake_gpio::writes[1] == std::make_pair(SUPPLY, 0));
}

void test_a_fault_needs_the_whole_sequence_again() {
    walk();
    bus().absent.insert(LEFT_BOARD);
    for (int i = 0; i < 6; i++) tick();
    bus().absent.clear();
    for (int i = 0; i < 200; i++) tick();
    assertUnpowered("the board answers again");
    walk();
    TEST_ASSERT_TRUE(servo_supply::lastOff == ServoBlock::NONE);
}

void test_the_robot_is_still_when_no_pulse_has_moved_for_a_second() {
    TEST_ASSERT_TRUE(controller->still());
    walk();
    TEST_ASSERT_FALSE(controller->still());
    const auto hold = [](float femur) {
        host_clock::advance(TICK_US);
        controller->startTick();
        float pose[NUM_SERVO] = {};
        pose[1] = femur;
        controller->setAngles(pose, CoxaTravel::SERVO);
        controller->updateServoState();
        controller->endTick();
    };
    // Levelling itself: two counts at a time.
    for (int i = 0; i < 1000000 / TICK_US + 1; i++) hold(i % 2 ? 1.0f : 0.0f);
    TEST_ASSERT_TRUE(controller->still());
    hold(5.0f);
    TEST_ASSERT_FALSE(controller->still());
    // A slow lift, a tenth of a degree a tick.
    for (int i = 0; i < 400; i++) hold(5.0f + 0.1f * i);
    TEST_ASSERT_FALSE(controller->still());
    controller->deactivate();
    TEST_ASSERT_TRUE(controller->still());
    host_clock::advance(2000000);
    controller->activate();
    TEST_ASSERT_FALSE(controller->still());
}

// The new legs' horns go on at the centre pulse with the femur 25 deg up and the knee square, so that is what the
// centre pulse means; the signs are the CAD's (+, -, +), alike on both sides, which the robot has yet to confirm. A
// femur's and a tibia's travel is wider than a servo's, so their pulses end at the safe span as a coxa's do.
void test_the_new_legs_pulses_count_from_their_horns_and_stay_within_the_safe_span() {
    const struct {
        float coxa, femur, tibia;
        int pulses[3];
    } poses[] = {
        {0, 25, -90, {306, 306, 306}},  {0, 25, -115, {306, 306, 256}},   {10, 35, -80, {326, 286, 326}},
        {30, -90, 90, {366, 512, 512}}, {-30, 90, -180, {246, 176, 176}},
    };
    controller->activate();
    for (const auto& pose : poses) {
        host_clock::advance(TICK_US);
        controller->startTick();
        float angles[NUM_SERVO];
        for (int leg = 0; leg < 6; leg++) {
            angles[leg * 3] = pose.coxa;
            angles[leg * 3 + 1] = pose.femur;
            angles[leg * 3 + 2] = pose.tibia;
        }
        controller->setAngles(angles, CoxaTravel::SERVO);
        controller->updateServoState();
        controller->finishPose();
        controller->endTick();
        for (int servo = 0; servo < NUM_SERVO; servo++) {
            const auto& chip = bus().registers[servo < 9 ? RIGHT_BOARD : LEFT_BOARD];
            TEST_ASSERT_EQUAL_INT(pose.pulses[servo % 3], pulseWidth(&chip[LED0_ON_L + 4 * (servo % 9)]));
        }
    }
}

// A side's tibias, thighs and hips, a leg after the other (board/review.md of the main-board record).
void test_a_boards_pulses_start_one_after_the_other_and_never_move() {
    constexpr uint16_t START[9] = {2640, 1320, 0, 3080, 1760, 440, 3520, 2200, 880};
    int written = 0, wrong = 0, late = 0;
    const auto look = [&] {
        for (const FakeWrite& w : bus().writes) {
            if ((w.addr != RIGHT_BOARD && w.addr != LEFT_BOARD) || w.reg < LED0_ON_L || w.reg >= LED0_ON_L + 36)
                continue;
            TEST_ASSERT_EQUAL_MESSAGE(0, (w.reg - LED0_ON_L) % 4, "a channel's bytes were split over two transfers");
            for (size_t i = 0; i < w.bytes.size(); i += 4) {
                const int servo = (w.reg - LED0_ON_L + i) / 4; // channel n carries the side's servo n
                const int on = w.bytes[i] | w.bytes[i + 1] << 8, off = w.bytes[i + 2] | w.bytes[i + 3] << 8;
                written++;
                wrong += on != START[servo];
                late += off != 0x1000 && (off <= on || off > 4095);
            }
        }
        bus().writes.clear();
    };
    walk();
    for (const float angle : {-120.0f, 0.0f, 120.0f}) {
        for (int i = 0; i < 2; i++) {
            host_clock::advance(TICK_US);
            controller->startTick();
            float pose[NUM_SERVO];
            std::fill(std::begin(pose), std::end(pose), angle);
            controller->setAngles(pose, CoxaTravel::SERVO);
            controller->updateServoState();
            controller->endTick();
        }
    }
    look();
    controller->servoEvent({6, 400});
    tick(false);
    controller->deactivate();
    walk();
    look();
    TEST_ASSERT_GREATER_THAN(4 * NUM_SERVO, written);
    TEST_ASSERT_EQUAL(0, wrong);
    TEST_ASSERT_EQUAL(0, late);
}

void test_the_servo_page_cannot_send_a_pulse_past_the_chips_last_count() {
    walk();
    const auto off = [](int servo) {
        const uint8_t* led = &bus().registers[RIGHT_BOARD][LED0_ON_L + 4 * servo];
        return led[2] | led[3] << 8;
    };
    // Within the last count, so taken, and held to the servo's own 512.
    controller->servoEvent({6, 575});
    tick(false);
    TEST_ASSERT_EQUAL(3520 + 512, off(6));
    controller->servoEvent({6, 300});
    tick(false);
    controller->servoEvent({6, 576});
    tick(false);
    TEST_ASSERT_EQUAL(3520 + 300, off(6));
}

// What the chips hold of the 18 servos: the counts a pulse lasts, 0 for a channel that is off.
std::array<int, NUM_SERVO> pulses() {
    std::array<int, NUM_SERVO> held;
    for (int servo = 0; servo < NUM_SERVO; servo++) {
        const auto& chip = bus().registers[servo < 9 ? RIGHT_BOARD : LEFT_BOARD];
        const uint8_t* led = &chip[LED0_ON_L + 4 * (servo % 9)];
        held[servo] = led[3] & 0x10 ? 0 : (led[2] | led[3] << 8) - (led[0] | led[1] << 8);
    }
    return held;
}

// `write` gives the servos of a mask their pulse. Each gets its first with no other in the tick; before, its channel is
// off, or holds what a dragged joint left on it.
template <typename Write>
void assertPulsesComeInTurn(Write&& write) {
    constexpr int DRAGGED = 7;
    controller->activate();
    for (int servo = 0; servo < 9; servo++) bus().registers[RIGHT_BOARD][LED0_ON_L + 4 * servo + 3] = 0x10;
    for (int servo = 0; servo < 9; servo++) bus().registers[LEFT_BOARD][LED0_ON_L + 4 * servo + 3] = 0x10;
    host_clock::advance(TICK_US);
    controller->startTick();
    controller->setJointAngle(DRAGGED, 60);
    controller->endTick();
    const int dragged = pulses()[DRAGGED];
    int turns = 0;
    for (int t = 0; t < 600; t++) {
        const auto before = pulses();
        const uint32_t servos = ServosInTurn::startedBy(t * 0.005f);
        host_clock::advance(TICK_US);
        controller->startTick();
        write(servos);
        controller->endTick();
        const auto now = pulses();
        int changed = 0;
        for (int servo = 0; servo < NUM_SERVO; servo++) {
            changed += now[servo] != before[servo];
            if (!(servos & (1u << servo))) TEST_ASSERT_EQUAL_INT(servo == DRAGGED ? dragged : 0, now[servo]);
        }
        TEST_ASSERT_LESS_OR_EQUAL_INT(1, changed);
        TEST_ASSERT_EQUAL_HEX32(servos | 1u << DRAGGED, controller->driven());
        turns += changed;
    }
    TEST_ASSERT_EQUAL_INT(NUM_SERVO, turns);
    TEST_ASSERT_TRUE(supplied());
}

void test_a_pose_for_some_servos_leaves_the_others_without_a_pulse() {
    assertPulsesComeInTurn([](uint32_t servos) {
        float pose[NUM_SERVO];
        for (int j = 0; j < NUM_SERVO; j++) pose[j] = j % 3 == 1 ? 75.0f : j % 3 == 2 ? -97.0f : 0.0f;
        controller->setAngles(pose, CoxaTravel::SERVO, servos);
        controller->updateServoState();
    });
}

void test_centring_some_servos_leaves_the_others_without_a_pulse() {
    assertPulsesComeInTurn([](uint32_t servos) { controller->setCenterPwm(servos); });
    for (const int pulse : pulses()) TEST_ASSERT_EQUAL_INT(306, pulse);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_the_supply_comes_up_only_onto_two_boards_running_with_every_channel_off);
    RUN_TEST(test_the_outputs_come_on_only_after_the_first_pose_reached_both_boards);
    RUN_TEST(test_the_outputs_stay_off_while_nothing_is_written);
    RUN_TEST(test_one_joint_or_a_pulse_of_the_servo_page_turns_the_outputs_on);
    RUN_TEST(test_a_pulse_of_the_servo_page_waits_for_the_tick_and_the_newest_counts);
    RUN_TEST(test_a_pulse_of_the_servo_page_that_fails_leaves_the_outputs_off);
    RUN_TEST(test_a_pulse_of_the_servo_page_is_dropped_while_the_servos_are_off);
    RUN_TEST(test_every_block_keeps_the_servos_off_and_is_kept_as_the_reason);
    RUN_TEST(test_a_transfer_that_fails_in_any_step_of_switching_on_leaves_the_servos_unpowered);
    RUN_TEST(test_a_missing_board_leaves_the_servos_unpowered);
    RUN_TEST(test_a_board_that_does_not_wake_leaves_the_servos_unpowered);
    RUN_TEST(test_a_first_pose_that_misses_one_board_takes_the_power_away);
    RUN_TEST(test_a_glitch_on_the_way_keeps_the_power_and_a_dead_board_takes_it);
    RUN_TEST(test_switching_off_cuts_the_outputs_then_the_supply_before_it_needs_the_bus);
    RUN_TEST(test_a_fault_needs_the_whole_sequence_again);
    RUN_TEST(test_the_alarm_watches_from_before_the_supply_rises_until_the_end);
    RUN_TEST(test_a_cut_just_before_the_supply_or_the_outputs_is_not_undone);
    RUN_TEST(test_a_cut_during_the_start_names_itself);
    RUN_TEST(test_a_slow_supply_is_no_fault);
    RUN_TEST(test_the_robot_and_an_update_keep_each_other_out);
    RUN_TEST(test_a_leg_without_its_voltage_or_with_too_much_leaves_the_servos_unpowered);
    RUN_TEST(test_a_leg_that_draws_current_before_its_pulses_leaves_the_servos_unpowered);
    RUN_TEST(test_a_current_that_dies_away_is_no_fault);
    RUN_TEST(test_a_leg_whose_load_shows_only_with_its_voltage_leaves_the_servos_unpowered);
    RUN_TEST(test_a_reading_from_before_the_first_round_proves_nothing);
    RUN_TEST(test_a_bus_that_hangs_while_the_supply_rises_does_not_stretch_the_wait);
    RUN_TEST(test_a_missing_current_sensor_leaves_the_servos_unpowered);
    RUN_TEST(test_a_sensor_that_drops_its_alarm_limit_leaves_the_servos_unpowered);
    RUN_TEST(test_a_cut_by_the_alarm_switches_the_servos_off_until_they_are_asked_for_again);
    RUN_TEST(test_a_cut_before_the_first_pose_keeps_the_outputs_off);
    RUN_TEST(test_no_write_to_a_servo_board_holds_the_bus_longer_than_300_us);
    RUN_TEST(test_the_new_legs_pulses_count_from_their_horns_and_stay_within_the_safe_span);
    RUN_TEST(test_the_robot_is_still_when_no_pulse_has_moved_for_a_second);
    RUN_TEST(test_a_boards_pulses_start_one_after_the_other_and_never_move);
    RUN_TEST(test_the_servo_page_cannot_send_a_pulse_past_the_chips_last_count);
    RUN_TEST(test_a_pose_for_some_servos_leaves_the_others_without_a_pulse);
    RUN_TEST(test_centring_some_servos_leaves_the_others_without_a_pulse);
    return UNITY_END();
}
