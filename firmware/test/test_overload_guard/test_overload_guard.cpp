// Host tests of the overload alarm: the decisions (overload_guard.h) and the task that reads the sensors
// (sensor_reader.h) against six legs' loads, two simulated INA3221s, a bus as slow as the test makes it and a clock.
// What only the board can show, how late the interrupts and the transfers really come, is not here.

#define HEXAPOD_BOARD MAIN_BOARD

#include <unity.h>

#include <algorithm>
#include <array>
#include <functional>
#include <memory>
#include <optional>
#include <power/current_record.h>
#include <power/sensor_reader.h>
#include <utility>

namespace {

constexpr int64_t NEVER = INT64_MAX;
constexpr int64_t STEP_US = 10;
constexpr uint8_t SENSORS[] = {0x42, 0x43};
constexpr uint8_t MASK = 0x0F;
using Legs = std::array<int, 6>;

I2CBus& bus() { return I2CBus::instance(); }

// The pin and the timer interrupt it between any two steps, transfers included, as they do the robot's task. The
// sensors convert a channel every 154 us, and all they show, pin included, is of the last conversions.
constexpr int64_t CONVERSION_US = 154;
// A round of them, and a step of the simulation. The protector waits 2.4 ms, so 1.2 more is in time.
constexpr int64_t SEEN_WITHIN_US = 3 * CONVERSION_US + STEP_US;
struct Sim {
    OverloadWatch watch;
    LegSupplies legs {bus()};
    SensorReader<Sim> reader {*this, legs};

    // The legs' currents in mA at a time counted from the simulation's start.
    std::function<Legs(int64_t)> load = [](int64_t) { return Legs {}; };
    int64_t transferUs = 120;
    int64_t behindUs = 0; // a transfer of another task just begun whenever the reader wants the bus
    bool hung = false;
    bool pinRisesOnRead = false; // until the next conversions, 0.46 ms

    std::optional<int64_t> alarmAt, cutAt;
    int rounds = 0;
    CurrentRecord record; // the measuring build's

    Sim() {
        begun = host_clock::nowUs();
        bus().reset();
        for (const uint8_t addr : SENSORS) bus().words[addr] = {};
        TEST_ASSERT_TRUE(legs.startAlarms());
        bus().readOverride = [this](uint8_t addr, uint8_t reg, uint8_t* data, size_t) {
            return answer(addr, reg, data);
        };
        watch.sensors.restart(now());
        watch.guard.watch(-20000);
        watch.guard.started();
    }

    int64_t now() { return host_clock::nowUs() - begun; }
    template <typename Do>
    void locked(Do&& act) {
        act(watch);
    }
    void cut() { cutAt = now(); }
    void note(const OverloadGuard::Reading& reading, int64_t startedAt, std::optional<int> value) {
        record.reading(reading, startedAt, value);
    }

    void run(int64_t until) {
        while (now() < until) {
            if (woken || now() >= wakeAt) {
                woken = false;
                pass(now() + behindUs);
                rounds++;
                wakeAt = reader.run();
            }
            pass(now() + STEP_US);
        }
    }

    ServoBlock cause() const { return watch.guard.cause(); }

  private:
    int64_t begun = 0;
    int64_t wakeAt = 0;
    bool woken = false;
    bool pinLow = false;
    bool over[6] = {};
    Legs shown {};
    int64_t convertedAt = 0;
    int channel = 0;
    int64_t readAt[2] = {-1000, -1000};

    static int sideOf(uint8_t addr) { return addr == SENSORS[0] ? 0 : 1; }
    int sum(int side) { return shown[side * 3] + shown[side * 3 + 1] + shown[side * 3 + 2]; }

    void convert() {
        if (now() < convertedAt + CONVERSION_US) return;
        convertedAt += CONVERSION_US;
        channel = (channel + 1) % 3;
        const Legs mA = load(now());
        for (const int leg : {channel, 3 + channel}) {
            shown[leg] = std::min(mA[leg], 8190);
            over[leg] |= shown[leg] > 7500;
        }
    }

    void pass(int64_t until) {
        while (now() < until) {
            convert();
            bool low = false;
            for (int side = 0; side < 2; side++) {
                const bool legOver = *std::max_element(&shown[side * 3], &shown[side * 3] + 3) > 7500;
                const bool released = pinRisesOnRead && now() - readAt[side] < 460;
                low |= !released && (legOver || sum(side) > 9500);
            }
            if (low) {
                watch.guard.alarm(now());
                woken |= !pinLow && watch.guard.alarming();
                if (!alarmAt) alarmAt = now();
            } else if (pinLow) {
                watch.guard.alarmEnded(now());
            }
            pinLow = low;
            while (now() >= watch.guard.nextTimer()) {
                const OverloadGuard::Timer due = watch.guard.timer(now());
                if (due == OverloadGuard::Timer::CUT) cut();
                woken |= due == OverloadGuard::Timer::READ;
            }
            host_clock::advance(STEP_US);
        }
    }

    std::optional<esp_err_t> answer(uint8_t addr, uint8_t reg, uint8_t* data) {
        if (hung) {
            pass(now() + 20000);
            return ESP_FAIL;
        }
        const Legs before = shown; // what the register held as the transfer began
        const int sumBefore = sum(sideOf(addr));
        pass(now() + transferUs);
        const int side = sideOf(addr);
        int value;
        if (bus().absent.count(addr)) return ESP_FAIL;
        if (reg == 0x0D) {
            value = sumBefore;
        } else if (reg == MASK) {
            value = bus().words[addr][reg] | 0x0042;
            for (int i = 0; i < 3; i++)
                if (std::exchange(over[side * 3 + i], false)) value |= 0x0200 >> i;
            readAt[side] = now();
        } else if (reg <= 0x05 && reg % 2) {
            value = before[side * 3 + reg / 2] * 4;
        } else {
            return std::nullopt;
        }
        data[0] = value >> 8;
        data[1] = value & 0xFF;
        return ESP_OK;
    }
};

// Each side's current spread over its legs, so none is over its own limit.
Legs sides(int right, int left) {
    return {right / 3, right / 3, right - right / 3 * 2, left / 3, left / 3, left - left / 3 * 2};
}

} // namespace

void setUp() { bus().reset(); }
void tearDown() { bus().reset(); }

void test_a_harmless_alarm_keeps_the_supply_for_as_long_as_it_lasts() {
    for (const int64_t behind : {0, 270}) {
        for (const int64_t transfer : {110, 120, 170}) {
            Sim sim;
            sim.load = [](int64_t) { return sides(10000, 5000); };
            sim.transferUs = transfer;
            sim.behindUs = behind;
            sim.run(300000);
            TEST_ASSERT_FALSE(sim.cutAt.has_value());
            TEST_ASSERT_GREATER_THAN(200, sim.rounds);
        }
    }
}

void test_without_an_answer_the_supply_is_cut_after_1200_us() {
    Sim sim;
    sim.load = [](int64_t at) { return at < 500 ? Legs {} : sides(10000, 0); };
    bus().absent = {SENSORS[0], SENSORS[1]};
    sim.run(5000);
    TEST_ASSERT_EQUAL(*sim.alarmAt + 1200, sim.cutAt.value_or(0));
    TEST_ASSERT_TRUE(sim.cause() == ServoBlock::OVERLOAD);
}

void test_a_bus_that_hangs_cuts_after_1200_us() {
    Sim sim;
    sim.load = [](int64_t) { return sides(10000, 0); };
    sim.hung = true;
    sim.run(5000);
    TEST_ASSERT_EQUAL(*sim.alarmAt + 1200, sim.cutAt.value_or(0));
}

void test_nineteen_amps_are_no_proof() {
    const struct {
        int right, left;
        bool cut;
    } cases[] = {{9600, 9390, false}, {9600, 9400, true}, {9390, 9600, false}, {15000, 10000, true}, {22000, 0, true}};
    for (const auto& c : cases) {
        Sim sim;
        sim.load = [&](int64_t) { return sides(c.right, c.left); };
        sim.run(10000);
        TEST_ASSERT_EQUAL(c.cut, sim.cutAt.has_value());
        if (c.cut) TEST_ASSERT_EQUAL(*sim.alarmAt + 1200, *sim.cutAt);
    }
}

// The total passes 19 A at every moment of a proof's round and stays there.
void test_an_overload_during_a_harmless_alarm_is_cut_in_time() {
    for (int64_t begins = 3000; begins < 4200; begins += 10) {
        Sim sim;
        sim.load = [&](int64_t at) { return at < begins ? sides(10000, 2000) : sides(10000, 11000); };
        sim.run(10000);
        TEST_ASSERT_TRUE(sim.cutAt.has_value());
        TEST_ASSERT_GREATER_OR_EQUAL(begins, *sim.cutAt);
        TEST_ASSERT_LESS_OR_EQUAL(begins + SEEN_WITHIN_US + 1200, *sim.cutAt);
    }
}

// A leg's register ends at 8.19 A, so a shorted leg's 20 A look like a harmless total.
void test_a_leg_over_its_own_limit_is_cut_however_low_the_total() {
    for (int leg = 0; leg < 6; leg++) {
        for (const int milliamps : {7600, 20000}) {
            Sim sim;
            sim.load = [&](int64_t) {
                Legs mA {};
                mA[leg] = milliamps;
                return mA;
            };
            sim.run(5000);
            TEST_ASSERT_EQUAL(*sim.alarmAt + 1200, sim.cutAt.value_or(0));
            TEST_ASSERT_TRUE(sim.cause() == ServoBlock::OVERLOAD);
        }
    }
    Sim sim;
    sim.load = [](int64_t) { return Legs {7400, 2500, 0, 0, 0, 0}; };
    sim.run(5000);
    TEST_ASSERT_FALSE(sim.cutAt.has_value());
}

void test_a_leg_that_passes_its_limit_during_a_harmless_alarm_is_cut_in_time() {
    for (const bool pinRises : {false, true}) {
        for (int64_t begins = 3000; begins < 4200; begins += 10) {
            Sim sim;
            sim.pinRisesOnRead = pinRises;
            sim.load = [&](int64_t at) { return at < begins ? sides(10000, 0) : Legs {3300, 3300, 3400, 0, 12000, 0}; };
            sim.run(10000);
            TEST_ASSERT_TRUE(sim.cutAt.has_value());
            TEST_ASSERT_GREATER_OR_EQUAL(begins, *sim.cutAt);
            TEST_ASSERT_LESS_OR_EQUAL(begins + SEEN_WITHIN_US + 1200, *sim.cutAt);
        }
    }
}

// Reading the flags may let the pin rise, which must neither end the alarm nor give it a new time.
void test_a_pin_that_rises_as_its_flags_are_read_saves_nothing() {
    Sim sim;
    sim.pinRisesOnRead = true;
    sim.load = [](int64_t) { return Legs {0, 9000, 0, 0, 0, 0}; };
    sim.run(5000);
    TEST_ASSERT_EQUAL(*sim.alarmAt + 1200, sim.cutAt.value_or(0));
}

// A peak's own flag stands at the first reading after it. During a lasting alarm the last proof is older already, which
// leaves a peak less time.
void test_a_peak_that_ends_in_time_passes_even_behind_another_transfer() {
    const Legs oneLeg {8000, 1000, 1000, 1000, 1000, 1000}, threeLegs {8000, 8000, 0, 8000, 0, 0};
    const struct {
        Legs before, peak;
        int64_t behind, longest;
    } cases[] = {
        {Legs {}, oneLeg, 0, 400},
        {Legs {}, oneLeg, 270, 400},
        {Legs {}, threeLegs, 0, 300},
        {Legs {}, threeLegs, 270, 300},
        {sides(10000, 3000), oneLeg, 0, 400},
        {sides(10000, 3000), sides(10000, 10000), 270, 400},
    };
    for (const auto& c : cases) {
        for (int64_t begins = 20000; begins < 23000; begins += 70) {
            Sim sim;
            sim.behindUs = c.behind;
            sim.load = [&](int64_t at) { return at >= begins && at < begins + c.longest ? c.peak : c.before; };
            sim.run(begins + 4000);
            TEST_ASSERT_FALSE(sim.cutAt.has_value());
        }
    }
}

void test_an_alarm_that_ends_cuts_nothing_even_without_a_proof() {
    Sim sim;
    sim.load = [](int64_t at) { return at < 700 ? sides(10000, 0) : Legs {}; };
    sim.hung = true;
    sim.run(3000);
    TEST_ASSERT_FALSE(sim.cutAt.has_value());
}

void test_an_alarm_back_after_a_round_of_conversions_gets_its_own_time() {
    for (const int64_t pause : {100, 460, 480, 600}) {
        OverloadGuard guard;
        guard.watch(0);
        guard.started();
        guard.alarm(0);
        guard.alarmEnded(200);
        if (guard.nextTimer() <= 200 + pause)
            TEST_ASSERT_TRUE(guard.timer(200 + pause) == OverloadGuard::Timer::NOTHING);
        guard.alarm(200 + pause);
        TEST_ASSERT_EQUAL(pause < 462 ? 1200 : 200 + pause + 1200, guard.nextTimer());
    }
}

// The interrupt was held off beyond the cut, and the readings end before it runs.
void test_a_late_proof_is_none_even_before_the_timer_has_run() {
    OverloadGuard guard;
    guard.watch(-5000);
    guard.started();
    guard.alarm(0);
    for (const int side : {0, 1}) {
        guard.flagsRead(side, 1100, 0, 1250);
        guard.sumRead(side, 1100, 1000, 1250);
    }
    TEST_ASSERT_EQUAL(1200, guard.nextTimer());
    TEST_ASSERT_TRUE(guard.timer(1260) == OverloadGuard::Timer::CUT);
}

void test_a_cut_holds_until_the_servos_are_switched_on_again() {
    OverloadGuard guard;
    guard.watch(0);
    TEST_ASSERT_TRUE(guard.cut(ServoBlock::LEG_OVERLOAD));
    TEST_ASSERT_FALSE(guard.watching());
    TEST_ASSERT_FALSE(guard.cut(ServoBlock::CURRENT_SENSOR));
    guard.alarm(100);
    TEST_ASSERT_FALSE(guard.alarming());
    TEST_ASSERT_TRUE(guard.timer(NEVER - 1) == OverloadGuard::Timer::NOTHING);
    TEST_ASSERT_TRUE(guard.cause() == ServoBlock::LEG_OVERLOAD);
    guard.watch(1000);
    TEST_ASSERT_TRUE(guard.cause() == ServoBlock::NONE);
    TEST_ASSERT_TRUE(guard.watching());
}

void test_nothing_is_cut_while_the_servos_are_off() {
    Sim sim;
    sim.watch.guard.release();
    sim.load = [](int64_t) { return Legs {9000, 9000, 9000, 9000, 9000, 9000}; };
    bus().absent = {SENSORS[0]};
    sim.run(400000);
    TEST_ASSERT_FALSE(sim.cutAt.has_value());
}

// The servos have no pulses then, so no load of theirs explains it.
void test_an_alarm_during_the_start_cuts_at_once() {
    Sim sim;
    sim.watch.guard.watch(0);
    sim.load = [](int64_t at) { return at < 5000 ? Legs {} : sides(10000, 0); };
    sim.run(10000);
    TEST_ASSERT_EQUAL(*sim.alarmAt, sim.cutAt.value_or(0));
    TEST_ASSERT_TRUE(sim.cause() == ServoBlock::OVERLOAD);
}

void test_a_start_that_does_not_end_is_cut_without_the_bus() {
    for (const bool hung : {false, true}) {
        Sim sim;
        sim.watch.guard.watch(0);
        sim.hung = hung;
        sim.run(250000);
        TEST_ASSERT_TRUE(sim.cutAt.has_value());
        TEST_ASSERT_LESS_OR_EQUAL(200000, *sim.cutAt);
        TEST_ASSERT_TRUE(sim.cause() == ServoBlock::CURRENT_SENSOR);
        if (!hung) TEST_ASSERT_EQUAL(200000, *sim.cutAt);
    }
    Sim sim;
    sim.run(250000);
    TEST_ASSERT_FALSE(sim.cutAt.has_value());
}

// 10 A on one side for as long as it lasts: a proof a millisecond, and the slower checks go on.
void test_a_lasting_alarm_hides_neither_a_leg_over_5_a_nor_a_lost_setting() {
    for (int leg = 0; leg < 3; leg++) {
        Sim sim;
        sim.load = [&](int64_t) {
            Legs mA {2000, 2000, 2000, 0, 0, 0};
            mA[leg] = 5900;
            return mA;
        };
        sim.behindUs = 270;
        sim.run(3000000);
        TEST_ASSERT_TRUE(sim.cause() == ServoBlock::LEG_OVERLOAD);
        TEST_ASSERT_GREATER_THAN(1000000, *sim.cutAt);
        TEST_ASSERT_LESS_THAN(1500000, *sim.cutAt);
    }
    Sim sim;
    sim.load = [](int64_t) { return sides(10000, 5000); };
    sim.run(500000);
    TEST_ASSERT_TRUE(sim.watch.sensors.milliamps(sim.now()) == sides(10000, 5000));
    bus().words[SENSORS[1]][0x09] = 0x7FF8;
    sim.run(2500000);
    TEST_ASSERT_TRUE(sim.cause() == ServoBlock::CURRENT_SENSOR);
}

void test_any_setting_that_a_sensor_lost_cuts() {
    for (const uint8_t addr : SENSORS) {
        for (const uint8_t reg : {0x00, 0x07, 0x09, 0x0B, 0x0E, 0x0F}) {
            Sim sim;
            sim.run(2000000);
            TEST_ASSERT_FALSE(sim.cutAt.has_value());
            bus().words[addr][reg] = 0x0002;
            sim.run(4000000);
            TEST_ASSERT_TRUE(sim.cutAt.has_value());
            TEST_ASSERT_TRUE(sim.cause() == ServoBlock::CURRENT_SENSOR);
        }
    }
}

// They are then written to measure voltages.
void test_the_settings_are_not_judged_during_the_start() {
    Sim sim;
    sim.watch.guard.watch(0);
    for (const uint8_t addr : SENSORS)
        for (const uint8_t reg : {0x00, 0x07, 0x09, 0x0B, 0x0E}) bus().words[addr][reg] = 0x0002;
    sim.run(190000);
    TEST_ASSERT_FALSE(sim.cutAt.has_value());
}

void test_a_sensor_that_falls_silent_cuts_soon_and_one_missed_reading_does_not() {
    for (const uint8_t addr : SENSORS) {
        Sim sim;
        sim.run(500000);
        bus().absent = {addr};
        sim.run(518000);
        bus().absent.clear();
        sim.run(1000000);
        TEST_ASSERT_FALSE(sim.cutAt.has_value());
        bus().absent = {addr};
        sim.run(1200000);
        TEST_ASSERT_TRUE(sim.cutAt.has_value());
        TEST_ASSERT_TRUE(sim.cause() == ServoBlock::CURRENT_SENSOR);
        bus().absent.clear();
    }
}

void test_the_sensors_are_set_to_19_a_in_all_and_7500_ma_a_leg() {
    LegSupplies legs(bus());
    for (const uint8_t addr : SENSORS) bus().words[addr] = {};
    TEST_ASSERT_TRUE(legs.startAlarms());
    for (const uint8_t addr : SENSORS) {
        TEST_ASSERT_EQUAL_HEX16(0x7005, bus().words[addr][0x00]);
        // 40 uV a count from bit 3, across 20 mOhm: 7.5 A.
        for (const uint8_t reg : {0x07, 0x09, 0x0B}) TEST_ASSERT_EQUAL_HEX16(0x7530, bus().words[addr][reg]);
        TEST_ASSERT_EQUAL_HEX16(0x251C, bus().words[addr][0x0E]);
        TEST_ASSERT_EQUAL_HEX16(0x7000, bus().words[addr][MASK]);
    }
}

void test_the_legs_currents_are_read_in_leg_order_and_in_milliamps() {
    LegSupplies legs(bus());
    // The datasheet's own example, -80 mV, is C180h.
    const uint16_t words[] = {0xC180, 0x0000, 0x0008, 0x1388, 0x4E20, 0x7FF8};
    const Legs expected {-4000, 0, 2, 1250, 5000, 8190};
    for (int leg = 0; leg < 6; leg++) bus().words[SENSORS[leg / 3]][1 + 2 * (leg % 3)] = words[leg];
    for (int leg = 0; leg < 6; leg++) TEST_ASSERT_EQUAL(expected[leg], *legs.milliamps(leg));
}

// One round of the legs, 0.12 s.
struct Rounds {
    SensorWatch watch;
    int64_t now = 0;

    ServoBlock round(const std::array<std::optional<int>, 6>& milliamps) {
        ServoBlock why = ServoBlock::NONE;
        now += 119000;
        for (int leg = 0; leg < 6; leg++)
            if (const ServoBlock found = watch.legRead(leg, milliamps[leg], now); found != ServoBlock::NONE)
                why = found;
        return why;
    }
};

void test_a_leg_over_5_a_for_a_second_is_cut_and_no_other_load_is() {
    for (int faulty = 0; faulty < 6; faulty++) {
        Rounds rounds;
        // Three stalled servos in every leg, for as long as they like.
        std::array<std::optional<int>, 6> legs {3750, 3750, 3750, 3750, 3750, 3750};
        for (int i = 0; i < 100; i++) TEST_ASSERT_TRUE(rounds.round(legs) == ServoBlock::NONE);
        legs[faulty] = 5010;
        for (int i = 0; i < 9; i++) TEST_ASSERT_TRUE(rounds.round(legs) == ServoBlock::NONE);
        TEST_ASSERT_TRUE(rounds.round(legs) == ServoBlock::LEG_OVERLOAD);
    }
}

void test_peaks_and_readings_far_apart_do_not_add_up() {
    Rounds rounds;
    for (int i = 0; i < 100; i++)
        TEST_ASSERT_TRUE(rounds.round({i % 10 ? 7400 : 1000, 0, 0, 0, 0, 0}) == ServoBlock::NONE);
    for (int i = 0; i < 30; i++) {
        rounds.now += 300000;
        TEST_ASSERT_TRUE(rounds.round({6000, 0, 0, 0, 0, 0}) == ServoBlock::NONE);
    }
}

void test_old_currents_are_none() {
    Rounds rounds;
    TEST_ASSERT_FALSE(rounds.watch.milliamps(0).has_value());
    rounds.round({1, 2, 3, 4, 5, 6});
    TEST_ASSERT_TRUE(rounds.watch.milliamps(rounds.now + 300000) == Legs({1, 2, 3, 4, 5, 6}));
    TEST_ASSERT_FALSE(rounds.watch.milliamps(rounds.now + 300001).has_value());
    // One leg's alone.
    rounds.round({1, 2, 3, 4, 5, 6});
    rounds.round({1, 2, std::nullopt, 4, 5, 6});
    rounds.round({1, 2, std::nullopt, 4, 5, 6});
    TEST_ASSERT_FALSE(rounds.watch.milliamps(rounds.now + 70000).has_value());
    rounds.watch.restart(rounds.now);
    TEST_ASSERT_FALSE(rounds.watch.milliamps(rounds.now).has_value());
}

// A total of 18 A for 2 ms, a leg of 7.6 A for 0.4 ms, and nothing in between.
void test_the_record_holds_every_reading_with_its_time() {
    using What = CurrentRecord::What;
    Sim sim;
    CurrentRecord::Entry entries[2000];
    sim.record.keepIn(entries, 2000);
    sim.load = [](int64_t at) {
        if (at >= 20000 && at < 22000) return sides(9900, 8100);
        if (at >= 40000 && at < 40400) return Legs {0, 0, 0, 0, 7600, 0};
        return sides(600, 300);
    };
    sim.run(60000);
    TEST_ASSERT_FALSE(sim.cutAt.has_value());

    int rights = 0, lefts = 0;
    int64_t lastAt = 0, longestGap = 0;
    bool legSeen = false, flagSeen = false, quietLegSeen = false;
    for (size_t i = 0; i < sim.record.size(); i++) {
        const CurrentRecord::Entry& entry = entries[i];
        const int64_t at = entry.atUs;
        if (entry.what == What::SUM && at < 30000) {
            TEST_ASSERT_GREATER_OR_EQUAL(20000, at);
            if (entry.value == (entry.index == 0 ? 9900 : 8100)) {
                (entry.index == 0 ? rights : lefts)++;
                if (lastAt) longestGap = std::max(longestGap, at - lastAt);
                lastAt = at;
            }
        }
        legSeen |= entry.what == What::LEG && entry.index == 4 && entry.value == 7600 && at > 40000 && at < 41000;
        flagSeen |= entry.what == What::OVER && entry.index == 1 && entry.value == 0b010 && at > 40000 && at < 41000;
        quietLegSeen |= entry.what == What::LEG && entry.value == 200;
    }
    TEST_ASSERT_GREATER_OR_EQUAL(2, rights);
    TEST_ASSERT_GREATER_OR_EQUAL(2, lefts);
    TEST_ASSERT_LESS_OR_EQUAL(700, longestGap);
    TEST_ASSERT_TRUE(flagSeen);
    TEST_ASSERT_TRUE(quietLegSeen);
    TEST_ASSERT_TRUE(legSeen);
}

void test_a_sensor_without_an_answer_is_recorded_as_such() {
    Sim sim;
    CurrentRecord::Entry entries[100];
    sim.record.keepIn(entries, 100);
    bus().absent = {SENSORS[0], SENSORS[1]};
    sim.load = [](int64_t) { return sides(10000, 0); };
    sim.run(2000);
    TEST_ASSERT_GREATER_THAN(0, sim.record.size());
    for (size_t i = 0; i < sim.record.size(); i++) TEST_ASSERT_EQUAL(CurrentRecord::NO_ANSWER, entries[i].value);
}

void test_the_load_is_the_highest_total_read_since_the_last_look() {
    Sim sim;
    sim.load = [](int64_t at) {
        return at < 1000000 ? sides(5000, 4000) : at < 1100000 ? sides(8000, 7000) : sides(2000, 1000);
    };
    TEST_ASSERT_FALSE(sim.watch.sensors.takeLoad().has_value());
    sim.run(900000);
    TEST_ASSERT_EQUAL(9000, sim.watch.sensors.takeLoad()->highestMa);
    sim.run(1500000);
    TEST_ASSERT_EQUAL(15000, sim.watch.sensors.takeLoad()->highestMa);
    TEST_ASSERT_FALSE(sim.watch.sensors.takeLoad().has_value());
    sim.run(1520000);
    TEST_ASSERT_EQUAL(3000, sim.watch.sensors.takeLoad()->highestMa);
}

void test_the_load_is_known_during_an_alarm_and_unknown_without_a_sensor() {
    Sim sim;
    sim.load = [](int64_t) { return sides(10500, 6000); };
    sim.run(200000);
    TEST_ASSERT_TRUE(sim.watch.guard.alarming());
    TEST_ASSERT_EQUAL(16500, sim.watch.sensors.takeLoad()->highestMa);
    Sim other;
    other.load = [](int64_t) { return sides(5000, 6000); };
    bus().absent = {SENSORS[1]};
    other.run(40000);
    TEST_ASSERT_FALSE(other.watch.sensors.takeLoad().has_value());
}

void test_a_leg_nears_its_lasting_limit_half_way_to_the_cut() {
    Sim sim;
    sim.load = [](int64_t) { return Legs {5500, 1000, 1000, 1000, 1000, 1000}; };
    sim.run(3 * 119000);
    TEST_ASSERT_FALSE(sim.watch.sensors.takeLoad()->legLasts);
    sim.run(8 * 119000);
    TEST_ASSERT_TRUE(sim.watch.sensors.takeLoad()->legLasts);
    TEST_ASSERT_FALSE(sim.cutAt.has_value());
}

// The sums read by the clock hold neither the proofs of an alarm that comes meanwhile nor another task's transfer long.
void test_an_alarm_that_comes_while_the_sums_are_read_gets_its_proofs_in_time() {
    for (int64_t at = 17 * 6000; at < 17 * 7000 + 3000; at += 50) {
        Sim sim;
        sim.transferUs = 125;
        sim.load = [at](int64_t now) { return now < at ? sides(4000, 4000) : sides(10000, 5000); };
        sim.run(at + 20000);
        TEST_ASSERT_TRUE(sim.alarmAt.has_value());
        TEST_ASSERT_FALSE(sim.cutAt.has_value());
    }
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_a_harmless_alarm_keeps_the_supply_for_as_long_as_it_lasts);
    RUN_TEST(test_without_an_answer_the_supply_is_cut_after_1200_us);
    RUN_TEST(test_a_bus_that_hangs_cuts_after_1200_us);
    RUN_TEST(test_nineteen_amps_are_no_proof);
    RUN_TEST(test_an_overload_during_a_harmless_alarm_is_cut_in_time);
    RUN_TEST(test_a_leg_over_its_own_limit_is_cut_however_low_the_total);
    RUN_TEST(test_a_leg_that_passes_its_limit_during_a_harmless_alarm_is_cut_in_time);
    RUN_TEST(test_a_pin_that_rises_as_its_flags_are_read_saves_nothing);
    RUN_TEST(test_a_peak_that_ends_in_time_passes_even_behind_another_transfer);
    RUN_TEST(test_an_alarm_that_ends_cuts_nothing_even_without_a_proof);
    RUN_TEST(test_an_alarm_back_after_a_round_of_conversions_gets_its_own_time);
    RUN_TEST(test_a_late_proof_is_none_even_before_the_timer_has_run);
    RUN_TEST(test_a_cut_holds_until_the_servos_are_switched_on_again);
    RUN_TEST(test_nothing_is_cut_while_the_servos_are_off);
    RUN_TEST(test_an_alarm_during_the_start_cuts_at_once);
    RUN_TEST(test_a_start_that_does_not_end_is_cut_without_the_bus);
    RUN_TEST(test_a_lasting_alarm_hides_neither_a_leg_over_5_a_nor_a_lost_setting);
    RUN_TEST(test_any_setting_that_a_sensor_lost_cuts);
    RUN_TEST(test_the_settings_are_not_judged_during_the_start);
    RUN_TEST(test_a_sensor_that_falls_silent_cuts_soon_and_one_missed_reading_does_not);
    RUN_TEST(test_the_sensors_are_set_to_19_a_in_all_and_7500_ma_a_leg);
    RUN_TEST(test_the_legs_currents_are_read_in_leg_order_and_in_milliamps);
    RUN_TEST(test_a_leg_over_5_a_for_a_second_is_cut_and_no_other_load_is);
    RUN_TEST(test_peaks_and_readings_far_apart_do_not_add_up);
    RUN_TEST(test_old_currents_are_none);
    RUN_TEST(test_the_record_holds_every_reading_with_its_time);
    RUN_TEST(test_a_sensor_without_an_answer_is_recorded_as_such);
    RUN_TEST(test_the_load_is_the_highest_total_read_since_the_last_look);
    RUN_TEST(test_the_load_is_known_during_an_alarm_and_unknown_without_a_sensor);
    RUN_TEST(test_a_leg_nears_its_lasting_limit_half_way_to_the_cut);
    RUN_TEST(test_an_alarm_that_comes_while_the_sums_are_read_gets_its_proofs_in_time);
    return UNITY_END();
}
