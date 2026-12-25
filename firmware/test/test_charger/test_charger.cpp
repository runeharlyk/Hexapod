// Host tests of what the BQ25887 is told and when it may charge, against a chip that behaves as SLUSD89B says: its
// watchdog puts settings back, its supply detection writes the input limit, and it can fail to keep what it is told.

#include <unity.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <map>
#include <memory>
#include <vector>
#include <peripherals/drivers/bq25887.h>
#include <power/charge_control.h>
#include <power/charge_progress.h>
#include <power/pack_check.h>
#include <power/usb_port.h>

namespace {

constexpr uint8_t ADDR = 0x6B;
constexpr float VOLTS = 7.4f;

// The registers' values after a reset, from the headings of the datasheet's tables 8 to 16 and figure 66.
const std::map<uint8_t, uint8_t> AFTER_RESET {{0x00, 0xA0}, {0x01, 0x5E}, {0x02, 0x84}, {0x03, 0x39}, {0x04, 0x22},
                                              {0x05, 0x9D}, {0x06, 0x7D}, {0x07, 0x02}, {0x08, 0x0D}, {0x2A, 0xC0}};

struct Chip {
    I2CBus& bus = I2CBus::instance();
    Chip() {
        bus.reset();
        for (const auto& [reg, value] : AFTER_RESET) at(reg) = value;
        at(0x0B) = 0x08; // the watchdog counts as expired
    }
    uint8_t& at(uint8_t reg) { return bus.registers[ADDR][reg]; }

    void plugIn() {
        at(0x0C) = 0x90;
        at(0x03) = 0x00;
        at(0x0B) = (at(0x0B) & ~0x07) | 0x03;
    }
    // What the watchdog resets, by the tables' column "Reset by WATCHDOG": not the input limit nor the balancing.
    void watchdogExpires() {
        for (const uint8_t reg : {0x00, 0x01, 0x04, 0x05, 0x06, 0x08}) at(reg) = AFTER_RESET.at(reg);
        at(0x02) &= ~0x40;
        at(0x0B) |= 0x08;
    }
    bool charges() { return at(0x06) & 0x08; }
    // By the bits' weights in table 8 and table 11.
    int cellMillivolts() {
        constexpr int WEIGHT[] = {5, 10, 20, 40, 80, 160, 320, 640};
        return 3400 + sum(at(0x00), WEIGHT, 8);
    }
    int chargeMilliamps() {
        constexpr int WEIGHT[] = {50, 100, 200, 400, 800, 1600};
        return sum(at(0x01), WEIGHT, 6);
    }
    int inputMilliamps() {
        constexpr int WEIGHT[] = {100, 200, 400, 800, 1600};
        return 500 + sum(at(0x03), WEIGHT, 5);
    }

  private:
    static int sum(uint8_t bits, const int* weight, int count) {
        int total = 0;
        for (int i = 0; i < count; i++) total += bits >> i & 1 ? weight[i] : 0;
        return total;
    }
};

struct Rig {
    Chip chip;
    Bq25887 charger {chip.bus, ADDR};
    ChargeControl<Bq25887> control {charger};

    int64_t nowMs = 0;

    ChargeState poll(int inputMilliamps = 1500, bool allowed = true, float volts = VOLTS, Pack pack = Pack::PROVEN) {
        nowMs += 1000;
        return control.poll(inputMilliamps, allowed, pack, volts, nowMs);
    }
    void settled() {
        chip.plugIn();
        poll();
        chip.bus.writes.clear();
    }
};

std::unique_ptr<Rig> rig;

} // namespace

void setUp() { rig = std::make_unique<Rig>(); }
void tearDown() { rig.reset(); }

void test_the_limits_mean_what_the_datasheets_tables_say() {
    Chip& chip = rig->chip;
    TEST_ASSERT_EQUAL(4200, chip.cellMillivolts());
    TEST_ASSERT_EQUAL(1500, chip.chargeMilliamps());
    TEST_ASSERT_EQUAL(3000, chip.inputMilliamps());
    chip.plugIn();
    for (const int input : {500, 1500, 2500}) {
        TEST_ASSERT_EQUAL(ChargeState::CHARGING, rig->poll(input));
        TEST_ASSERT_EQUAL(4100, chip.cellMillivolts());
        TEST_ASSERT_EQUAL(1500, chip.chargeMilliamps());
        TEST_ASSERT_EQUAL(input, chip.inputMilliamps());
        TEST_ASSERT_BITS(0x20, 0x00, chip.at(0x03)); // the chip's own search for a limit is off
        TEST_ASSERT_BITS(0x40, 0x40, chip.at(0x01)); // the ILIM pin's cap is on
    }
}

void test_only_the_charge_voltage_leaves_its_default() {
    rig->settled();
    for (const uint8_t reg : {0x01, 0x02, 0x04, 0x05, 0x06, 0x08, 0x2A})
        TEST_ASSERT_EQUAL_HEX8(AFTER_RESET.at(reg), rig->chip.at(reg));
}

void test_every_setting_is_put_right_whatever_was_in_the_chip() {
    for (const auto& [reg, value] : AFTER_RESET) {
        if (reg == 0x07) continue;
        rig = std::make_unique<Rig>();
        rig->settled();
        const uint8_t right = rig->chip.at(reg);
        rig->chip.at(reg) = ~right & (reg == 0x2A ? 0xFF : reg == 0x06 ? 0x7F : reg == 0x08 ? 0x1F : 0xFF);
        TEST_ASSERT_EQUAL(ChargeState::CHARGING, rig->poll());
        const uint8_t settings = reg == 0x2A ? 0xC0 : 0xFF;
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(right & settings, rig->chip.at(reg) & settings, "register");
    }
}

// The voltage is written before charging is allowed again, never the other way round.
void test_a_wrong_setting_is_written_with_charging_stopped() {
    rig->settled();
    rig->chip.watchdogExpires();
    bool stopped = false, written = false;
    rig->chip.bus.writeOverride = [&](uint8_t, uint8_t reg, const uint8_t* data, size_t) -> std::optional<esp_err_t> {
        if (reg == 0x06) {
            stopped = !(data[0] & 0x08);
            if (!stopped) TEST_ASSERT_TRUE(written);
        } else if (reg == 0x00) {
            TEST_ASSERT_TRUE(stopped);
            written = true;
        }
        return std::nullopt;
    };
    TEST_ASSERT_EQUAL(ChargeState::CHARGING, rig->poll());
    TEST_ASSERT_TRUE(written);
    TEST_ASSERT_TRUE(rig->chip.charges());
}

void test_a_chip_that_does_not_keep_a_setting_does_not_charge() {
    for (const uint8_t stuck : {0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x08, 0x2A}) {
        rig = std::make_unique<Rig>();
        rig->settled();
        rig->chip.at(stuck) ^= stuck == 0x2A ? 0x80 : 0x01;
        rig->chip.bus.writeOverride = [stuck](uint8_t, uint8_t reg, const uint8_t*, size_t) {
            return reg == stuck ? std::optional<esp_err_t>(ESP_OK) : std::nullopt; // answered, and not kept
        };
        for (int i = 0; i < 5; i++) {
            TEST_ASSERT_EQUAL(ChargeState::SETTINGS, rig->poll());
            TEST_ASSERT_FALSE(rig->chip.charges());
        }
        rig->chip.bus.writeOverride = nullptr;
        TEST_ASSERT_EQUAL(ChargeState::CHARGING, rig->poll());
        TEST_ASSERT_TRUE(rig->chip.charges());
    }
}

void test_a_charge_that_cannot_be_stopped_is_told() {
    rig->settled();
    rig->chip.bus.writeOverride = [](uint8_t, uint8_t reg, const uint8_t*, size_t) {
        return reg == 0x06 ? std::optional<esp_err_t>(ESP_OK) : std::nullopt;
    };
    TEST_ASSERT_EQUAL(ChargeState::SETTINGS, rig->poll(500, false));
}

void test_a_chip_that_keeps_neither_its_settings_nor_the_stop_is_left_to_its_watchdog() {
    rig->settled();
    rig->chip.at(0x00) = 0xB4; // 4.30 V
    rig->chip.bus.writeOverride = [](uint8_t, uint8_t reg, const uint8_t*, size_t) {
        return reg == 0x00 || reg == 0x06 ? std::optional<esp_err_t>(ESP_OK) : std::nullopt;
    };
    TEST_ASSERT_EQUAL(ChargeState::SETTINGS, rig->poll());
    for (const FakeWrite& w : rig->chip.bus.writes) TEST_ASSERT_NOT_EQUAL(0x07, w.reg);

    rig->chip.watchdogExpires();
    rig->chip.bus.writeOverride = nullptr;
    TEST_ASSERT_EQUAL(ChargeState::CHARGING, rig->poll());
    TEST_ASSERT_EQUAL(4100, rig->chip.cellMillivolts());
}

void test_a_silent_chip_is_told() {
    rig->settled();
    rig->chip.bus.absent.insert(ADDR);
    TEST_ASSERT_EQUAL(ChargeState::SETTINGS, rig->poll());
}

void test_a_setting_that_cannot_be_read_back_stops_the_charge() {
    rig->settled();
    rig->chip.bus.readOverride = [](uint8_t, uint8_t reg, uint8_t*, size_t) {
        return reg == 0x00 ? std::optional<esp_err_t>(ESP_FAIL) : std::nullopt;
    };
    TEST_ASSERT_EQUAL(ChargeState::SETTINGS, rig->poll());
    TEST_ASSERT_FALSE(rig->chip.charges());
}

// By the datasheet's flow chart no other write serves it. A stopped charge has to be served too, or the chip starts it.
void test_every_poll_serves_the_watchdog() {
    rig->chip.plugIn();
    const auto served = [] {
        int count = 0;
        for (const FakeWrite& w : rig->chip.bus.writes) count += w.reg == 0x07 && (w.bytes[0] & 0x40);
        rig->chip.bus.writes.clear();
        return count;
    };
    rig->poll();
    TEST_ASSERT_EQUAL(1, served());
    rig->poll();
    TEST_ASSERT_EQUAL(1, served());
    rig->poll(500, false);
    TEST_ASSERT_EQUAL(1, served());
    rig->chip.at(0x04) = 0;
    rig->chip.bus.writeOverride = [](uint8_t, uint8_t reg, const uint8_t*, size_t) {
        return reg == 0x04 ? std::optional<esp_err_t>(ESP_OK) : std::nullopt;
    };
    TEST_ASSERT_EQUAL(ChargeState::SETTINGS, rig->poll());
    TEST_ASSERT_EQUAL(1, served());
}

void test_a_steady_charge_writes_nothing_but_the_watchdog() {
    rig->settled();
    rig->poll();
    TEST_ASSERT_EQUAL(1, rig->chip.bus.writes.size());
}

void test_the_input_limit_is_written_once_the_supply_is_detected_and_at_each_plug_in() {
    rig->poll(2500);
    TEST_ASSERT_EQUAL_HEX8(0x39, rig->chip.at(0x03));
    for (int plug = 0; plug < 2; plug++) {
        rig->chip.plugIn(); // back to 500 mA
        rig->poll(2500);
        TEST_ASSERT_EQUAL(2500, rig->chip.inputMilliamps());
    }
}

void test_without_a_pack_a_weak_port_does_not_charge() {
    rig->settled();
    TEST_ASSERT_EQUAL(ChargeState::NO_PACK, rig->poll(500, false));
    TEST_ASSERT_FALSE(rig->chip.charges());
    TEST_ASSERT_EQUAL(ChargeState::CHARGING, rig->poll(500, true));
    TEST_ASSERT_TRUE(rig->chip.charges());
}

void test_a_pack_check_leaves_the_charge_to_be_allowed_again() {
    rig->settled();
    PackCheck<Bq25887> check(rig->charger);
    check.start(0);
    TEST_ASSERT_FALSE(rig->chip.charges());
    TEST_ASSERT_BITS(0x40, 0x40, rig->chip.at(0x02));
    TEST_ASSERT_TRUE(check.step(VOLTS, 1000).has_value());
    TEST_ASSERT_BITS(0x40, 0x00, rig->chip.at(0x02));
    TEST_ASSERT_FALSE(rig->chip.charges());
    TEST_ASSERT_EQUAL(ChargeState::CHARGING, rig->poll());
}

// SLUSD89B, 8.3.4.6: stopping the charge clears the chip's expired timer.
void clearsItsTimerWhenStopped(Chip& chip) {
    chip.bus.writeOverride = [&chip](uint8_t, uint8_t reg, const uint8_t* data,
                                     size_t len) -> std::optional<esp_err_t> {
        if (reg == 0x06 && !(data[0] & 0x08)) chip.at(0x0E) &= ~0x10;
        std::copy_n(data, len, &chip.at(reg));
        return ESP_OK;
    };
}

void test_a_pack_that_never_filled_is_not_charged_again_after_the_timer() {
    clearsItsTimerWhenStopped(rig->chip);
    rig->settled();
    rig->chip.at(0x0E) = 0x10;
    for (int i = 0; i < 20; i++) {
        TEST_ASSERT_EQUAL(ChargeState::TIMER, rig->poll(1500, true, 7.4f));
        TEST_ASSERT_FALSE(rig->chip.charges());
    }
    PackCheck<Bq25887> check(rig->charger);
    check.start(0);
    check.step(VOLTS, 1000);
    TEST_ASSERT_EQUAL(ChargeState::TIMER, rig->poll(1500, false, 7.4f));
    TEST_ASSERT_EQUAL(ChargeState::TIMER, rig->poll(1500, true, 7.4f));
    TEST_ASSERT_FALSE(rig->chip.charges());

    rig->chip.at(0x0C) = 0x00;
    TEST_ASSERT_EQUAL(ChargeState::UNPLUGGED, rig->poll());
    rig->chip.plugIn();
    rig->poll();
    TEST_ASSERT_EQUAL(ChargeState::CHARGING, rig->poll());
    TEST_ASSERT_TRUE(rig->chip.charges());
}

void test_a_pack_that_was_full_after_the_timer_is_charged_again_once_it_is_lower() {
    clearsItsTimerWhenStopped(rig->chip);
    rig->settled();
    rig->chip.at(0x0E) = 0x10;
    TEST_ASSERT_EQUAL(ChargeState::TIMER, rig->poll(1500, true, 7.9f));
    TEST_ASSERT_EQUAL(ChargeState::TIMER, rig->poll(1500, true, 8.0f));
    TEST_ASSERT_EQUAL(ChargeState::TIMER, rig->poll(1500, true, 0.0f)); // the battery cannot be read
    TEST_ASSERT_FALSE(rig->chip.charges());
    TEST_ASSERT_EQUAL(ChargeState::CHARGING, rig->poll(1500, true, 7.9f));
    TEST_ASSERT_TRUE(rig->chip.charges());

    rig->chip.at(0x0E) = 0x10; // the next charge has to fill it again
    TEST_ASSERT_EQUAL(ChargeState::TIMER, rig->poll(1500, true, 7.9f));
    TEST_ASSERT_EQUAL(ChargeState::TIMER, rig->poll(1500, true, 7.9f));
}

// The chip's own timer besides, as SLUSD89B, 8.3.4.6, has it: 12 h, counted at half the rate while the input is limited
// and from nothing after each stop.
struct TimedChip {
    int halfSeconds = 0;
    bool inputLimited = false;

    TimedChip() {
        rig->chip.bus.writeOverride = [this](uint8_t, uint8_t reg, const uint8_t* data,
                                             size_t len) -> std::optional<esp_err_t> {
            Chip& chip = rig->chip;
            std::copy_n(data, len, &chip.at(reg));
            if (!chip.charges()) {
                halfSeconds = 0;
                chip.at(0x0E) &= ~0x10;
            }
            return ESP_OK;
        };
    }

    // The first state other than `state`, or `state` when the time is over; `seconds` counts those before it.
    ChargeState hold(ChargeState state, int most, int& seconds, float volts = VOLTS) {
        for (seconds = 0; seconds < most; seconds++) {
            if (rig->chip.charges()) halfSeconds += inputLimited ? 1 : 2;
            if (halfSeconds >= 24 * 3600) rig->chip.at(0x0E) |= 0x10;
            const ChargeState now = rig->poll(1500, true, volts);
            rig->chip.bus.writes.clear();
            if (now != state) return now;
        }
        return state;
    }
};

// A setting that has to be written again and a pack check stop the charge, which starts the chip's timer from nothing.
void test_a_charge_ends_after_twelve_hours_however_often_it_was_stopped() {
    for (const int everyS : {1800, 3600, 11 * 3600}) {
        for (const bool byCheck : {false, true}) {
            rig = std::make_unique<Rig>();
            TimedChip timed;
            rig->settled();
            PackCheck<Bq25887> check(rig->charger);
            int charged = 0, seconds = 0;
            ChargeState state = ChargeState::CHARGING;
            while (state == ChargeState::CHARGING && charged < 30 * 3600) {
                state = timed.hold(ChargeState::CHARGING, everyS, seconds);
                charged += seconds;
                if (byCheck) {
                    check.start(rig->nowMs);
                    rig->nowMs += 1000;
                    check.step(VOLTS, rig->nowMs);
                } else {
                    rig->chip.at(0x04) ^= 0x01;
                }
            }
            TEST_ASSERT_EQUAL(ChargeState::TIMER, state);
            TEST_ASSERT_INT_WITHIN(60, 12 * 3600, charged);
            TEST_ASSERT_FALSE(rig->chip.charges());
        }
    }
}

void test_a_charge_from_a_limited_input_ends_after_twelve_hours_too() {
    TimedChip timed;
    timed.inputLimited = true;
    rig->settled();
    int charged = 0;
    TEST_ASSERT_EQUAL(ChargeState::TIMER, timed.hold(ChargeState::CHARGING, 30 * 3600, charged));
    TEST_ASSERT_INT_WITHIN(60, 12 * 3600, charged);
}

// The time ends with the plug or with a charge the chip has ended, and stands still while nothing charges.
void test_only_the_time_a_pack_charges_is_counted_and_a_full_one_starts_anew() {
    TimedChip timed;
    rig->settled();
    int seconds = 0;
    TEST_ASSERT_EQUAL(ChargeState::CHARGING, timed.hold(ChargeState::CHARGING, 11 * 3600, seconds));
    for (int i = 0; i < 24 * 3600; i++) TEST_ASSERT_EQUAL(ChargeState::NO_PACK, rig->poll(500, false));
    TEST_ASSERT_EQUAL(ChargeState::CHARGING, timed.hold(ChargeState::CHARGING, 1500, seconds));
    rig->chip.at(0x0B) = 0x00; // it waits, for a stronger supply or a warmer pack
    timed.halfSeconds = INT32_MIN / 2;
    TEST_ASSERT_EQUAL(ChargeState::NOT_NOW, timed.hold(ChargeState::NOT_NOW, 24 * 3600, seconds));
    timed.halfSeconds = 0;
    rig->chip.at(0x0B) = 0x03;
    TEST_ASSERT_EQUAL(ChargeState::CHARGING, timed.hold(ChargeState::CHARGING, 1500, seconds));

    rig->chip.at(0x0B) = 0x06; // done
    timed.halfSeconds = INT32_MIN / 2;
    TEST_ASSERT_EQUAL(ChargeState::TOPPING_UP, timed.hold(ChargeState::TOPPING_UP, 24 * 3600, seconds, 8.2f));
    timed.halfSeconds = 0;
    rig->chip.at(0x0B) = 0x03;
    TEST_ASSERT_EQUAL(ChargeState::CHARGING, timed.hold(ChargeState::CHARGING, 11 * 3600, seconds));

    rig->chip.at(0x0C) = 0x00;
    TEST_ASSERT_EQUAL(ChargeState::UNPLUGGED, rig->poll());
    rig->chip.plugIn();
    timed.halfSeconds = 0;
    TEST_ASSERT_EQUAL(ChargeState::CHARGING, timed.hold(ChargeState::CHARGING, 11 * 3600, seconds));
}

// The logic's current hides the end of the charge from the chip, so a full pack uses up its time too.
void test_a_pack_that_was_full_when_its_time_was_over_gets_another_twelve_hours() {
    TimedChip timed;
    rig->settled();
    int seconds = 0;
    for (int charge = 0; charge < 2; charge++) {
        TEST_ASSERT_EQUAL(ChargeState::TIMER, timed.hold(ChargeState::CHARGING, 13 * 3600, seconds, 8.2f));
        TEST_ASSERT_INT_WITHIN(60, 12 * 3600, seconds);
        TEST_ASSERT_EQUAL(ChargeState::TIMER, timed.hold(ChargeState::TIMER, 3600, seconds, 8.1f));
        TEST_ASSERT_EQUAL(ChargeState::CHARGING, rig->poll(1500, true, 7.9f));
    }
}

// A silent chip may charge on.
void test_the_time_a_chip_does_not_answer_is_counted() {
    TimedChip timed;
    rig->settled();
    int seconds = 0;
    TEST_ASSERT_EQUAL(ChargeState::CHARGING, timed.hold(ChargeState::CHARGING, 7 * 3600, seconds));
    rig->chip.bus.absent.insert(ADDR);
    TEST_ASSERT_EQUAL(ChargeState::SETTINGS, timed.hold(ChargeState::SETTINGS, 6 * 3600, seconds));
    rig->chip.bus.absent.clear();
    rig->chip.at(0x0E) &= ~0x10;
    TEST_ASSERT_EQUAL(ChargeState::TIMER, rig->poll());
}

// Under charge a pack reads higher than it is.
void test_only_a_pack_at_rest_proves_that_it_is_full() {
    clearsItsTimerWhenStopped(rig->chip);
    rig->settled();
    rig->chip.at(0x0E) = 0x10;
    TEST_ASSERT_EQUAL(ChargeState::TIMER, rig->poll(1500, true, 8.1f));
    for (int i = 0; i < 20; i++) TEST_ASSERT_EQUAL(ChargeState::TIMER, rig->poll(1500, true, 7.9f));
}

// The power task's seconds on a strong port, with a pack that holds its net up only once its protector has woken: a
// check at the plug and every 10 s until the pack is proven, each of which stops the charge.
struct CutOffPack {
    PackCheck<Bq25887> check {rig->charger};
    Pack found = Pack::UNPROVEN;
    int second = 0;
    int wakesAt = INT32_MAX;

    ChargeState pass(int seconds) {
        ChargeState state = ChargeState::UNPLUGGED;
        for (const int until = second + seconds; second < until; second++) {
            const int64_t now = second * 1000LL;
            const float volts = second >= wakesAt ? 5.2f : 0.4f;
            if (check.running()) {
                const auto result = check.step(volts, now);
                if (result == PowerPolicy::PackCheck::PRESENT) found = Pack::PROVEN;
            } else if (found == Pack::UNPROVEN && second % 10 == 0) {
                check.start(now);
            }
            rig->nowMs = now - 1000;
            if (!check.loading()) state = rig->poll(2500, true, volts, found);
        }
        return state;
    }
};

void test_a_pack_that_never_shows_itself_is_charged_two_hours_in_all() {
    clearsItsTimerWhenStopped(rig->chip);
    rig->settled();
    CutOffPack pack;
    TEST_ASSERT_EQUAL(ChargeState::CHARGING, pack.pass(7100));
    TEST_ASSERT_TRUE(rig->chip.charges());
    TEST_ASSERT_EQUAL(ChargeState::PACK_TIMER, pack.pass(200));
    pack.wakesAt = 0; // too late: only the plug starts it again
    TEST_ASSERT_EQUAL(ChargeState::PACK_TIMER, pack.pass(3600));
    TEST_ASSERT_EQUAL(Pack::PROVEN, pack.found);
    TEST_ASSERT_FALSE(rig->chip.charges());

    rig->chip.at(0x0C) = 0x00;
    TEST_ASSERT_EQUAL(ChargeState::UNPLUGGED, rig->poll());
    rig->chip.plugIn();
    rig->poll();
    CutOffPack again;
    again.second = pack.second;
    TEST_ASSERT_EQUAL(ChargeState::CHARGING, again.pass(7100));
    TEST_ASSERT_EQUAL(ChargeState::PACK_TIMER, again.pass(200));
}

void test_a_pack_its_protector_cut_off_wakes_within_the_two_hours_and_charges_on() {
    clearsItsTimerWhenStopped(rig->chip);
    rig->settled();
    CutOffPack pack;
    pack.wakesAt = 7100;
    TEST_ASSERT_EQUAL(ChargeState::CHARGING, pack.pass(7150));
    TEST_ASSERT_EQUAL(Pack::PROVEN, pack.found);
    TEST_ASSERT_EQUAL(ChargeState::CHARGING, pack.pass(4 * 3600));
    TEST_ASSERT_TRUE(rig->chip.charges());
}

// A weak port, on which an unproven pack is not charged, does not spend the time; a robot that runs no pack checks,
// since it cannot watch its battery or its overload alarm, does.
void test_the_charge_of_every_pack_that_is_not_proven_is_counted() {
    rig->settled();
    for (int i = 0; i < 8000; i++) TEST_ASSERT_EQUAL(ChargeState::NO_PACK, rig->poll(500, false, 0.4f, Pack::UNPROVEN));
    for (int i = 0; i < 7100; i++) TEST_ASSERT_EQUAL(ChargeState::CHARGING, rig->poll(2500, true, 0, Pack::UNCHECKED));
    for (int i = 0; i < 200; i++) rig->poll(2500, true, 0, Pack::UNCHECKED);
    TEST_ASSERT_EQUAL(ChargeState::PACK_TIMER, rig->poll(2500, true, 0, Pack::UNCHECKED));
    TEST_ASSERT_FALSE(rig->chip.charges());
    TEST_ASSERT_EQUAL(ChargeState::PACK_TIMER, rig->poll(2500, true, 0.4f, Pack::UNPROVEN));
}

void test_the_state_says_why_it_does_not_charge() {
    const struct {
        uint8_t reg, value;
        ChargeState state;
    } CASES[] = {
        {0x0B, 0x00, ChargeState::NOT_NOW},     {0x0B, 0x01, ChargeState::CHARGING},
        {0x0B, 0x02, ChargeState::CHARGING},    {0x0B, 0x04, ChargeState::TOPPING_UP},
        {0x0B, 0x06, ChargeState::TOPPING_UP},  {0x0C, 0x00, ChargeState::UNPLUGGED},
        {0x0C, 0x40, ChargeState::NOT_NOW},  // a supply found too weak
        {0x0D, 0x02, ChargeState::CHARGING}, // warm: it charges to 8.0 V
        {0x0D, 0x05, ChargeState::TEMPERATURE}, {0x0D, 0x06, ChargeState::TEMPERATURE},
        {0x0E, 0x40, ChargeState::FAULT},       {0x0E, 0x80, ChargeState::FAULT},
    };
    for (const auto& c : CASES) {
        rig = std::make_unique<Rig>();
        rig->settled();
        rig->chip.at(c.reg) = c.value;
        TEST_ASSERT_EQUAL_MESSAGE(int(c.state), int(rig->poll()), name(c.state));
    }
}

void test_what_the_port_offers() {
    const struct {
        int millivolts, milliamps;
    } CASES[] = {{0, 500},    {99, 500},   {125, 500},  {305, 500},   {349, 500},  {350, 1500},
                 {580, 1500}, {654, 1500}, {655, 2500}, {1020, 2500}, {1021, 500}, {1250, 500}};
    for (const auto& c : CASES) TEST_ASSERT_EQUAL(c.milliamps, UsbPort::milliampsAt(c.millivolts));
}

void test_the_ports_limit_falls_at_once_and_rises_after_equal_readings() {
    UsbPort port;
    TEST_ASSERT_EQUAL(500, port.milliamps());
    port.read(840);
    port.read(840);
    TEST_ASSERT_EQUAL(500, port.milliamps());
    port.read(460); // another offer starts the count anew
    port.read(460);
    TEST_ASSERT_EQUAL(500, port.milliamps());
    port.read(460);
    TEST_ASSERT_EQUAL(1500, port.milliamps());
    for (int i = 0; i < 3; i++) port.read(840);
    TEST_ASSERT_EQUAL(2500, port.milliamps());
    port.read(460);
    TEST_ASSERT_EQUAL(1500, port.milliamps());
    port.read(std::nullopt);
    TEST_ASSERT_EQUAL(500, port.milliamps());
}

// A pack that moves by `voltsAMinute`, seen through a converter that wavers by 6 mV.
bool stalledAfter(ChargeProgress& progress, int minutes, float voltsAMinute,
                  ChargeState state = ChargeState::CHARGING) {
    for (int second = 0; second < minutes * 60; second++)
        progress.poll(state, VOLTS + voltsAMinute * second / 60 + (second % 2 ? 0.006f : -0.006f));
    return progress.stalled();
}

void test_a_pack_that_does_not_rise_for_five_minutes_asks_for_the_switch() {
    for (const float voltsAMinute : {0.0f, -0.01f, 0.001f}) {
        ChargeProgress progress;
        TEST_ASSERT_FALSE(stalledAfter(progress, 5, voltsAMinute));
        TEST_ASSERT_TRUE(stalledAfter(progress, 1, voltsAMinute));
    }
    ChargeProgress unread; // 0 V, from a converter that fails
    for (int second = 0; second < 900; second++) unread.poll(ChargeState::CHARGING, 0);
    TEST_ASSERT_FALSE(unread.stalled());

    ChargeProgress rising;
    for (int minute = 0; minute < 60; minute++) {
        for (int second = 0; second < 60; second++) rising.poll(ChargeState::CHARGING, 7.0f + 0.004f * minute);
        TEST_ASSERT_FALSE(rising.stalled());
    }
}

void test_a_pack_that_rises_again_takes_the_advice_back() {
    ChargeProgress progress;
    TEST_ASSERT_TRUE(stalledAfter(progress, 6, 0));
    TEST_ASSERT_FALSE(stalledAfter(progress, 6, 0.01f));
}

void test_only_a_charge_under_way_or_refused_is_judged() {
    for (const ChargeState state : {ChargeState::NOT_NOW, ChargeState::NO_PACK}) {
        ChargeProgress progress;
        TEST_ASSERT_TRUE(stalledAfter(progress, 6, 0, state));
    }
    for (const ChargeState state : {ChargeState::UNPLUGGED, ChargeState::TOPPING_UP, ChargeState::TEMPERATURE,
                                    ChargeState::TIMER, ChargeState::FAULT, ChargeState::SETTINGS}) {
        ChargeProgress progress;
        TEST_ASSERT_TRUE(stalledAfter(progress, 6, 0));
        progress.poll(state, VOLTS);
        TEST_ASSERT_FALSE(progress.stalled());
        TEST_ASSERT_FALSE(stalledAfter(progress, 12, 0, state));
    }
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_the_limits_mean_what_the_datasheets_tables_say);
    RUN_TEST(test_only_the_charge_voltage_leaves_its_default);
    RUN_TEST(test_every_setting_is_put_right_whatever_was_in_the_chip);
    RUN_TEST(test_a_wrong_setting_is_written_with_charging_stopped);
    RUN_TEST(test_a_chip_that_does_not_keep_a_setting_does_not_charge);
    RUN_TEST(test_a_charge_that_cannot_be_stopped_is_told);
    RUN_TEST(test_a_chip_that_keeps_neither_its_settings_nor_the_stop_is_left_to_its_watchdog);
    RUN_TEST(test_a_silent_chip_is_told);
    RUN_TEST(test_a_setting_that_cannot_be_read_back_stops_the_charge);
    RUN_TEST(test_every_poll_serves_the_watchdog);
    RUN_TEST(test_a_steady_charge_writes_nothing_but_the_watchdog);
    RUN_TEST(test_the_input_limit_is_written_once_the_supply_is_detected_and_at_each_plug_in);
    RUN_TEST(test_without_a_pack_a_weak_port_does_not_charge);
    RUN_TEST(test_a_pack_check_leaves_the_charge_to_be_allowed_again);
    RUN_TEST(test_a_pack_that_never_filled_is_not_charged_again_after_the_timer);
    RUN_TEST(test_a_pack_that_was_full_after_the_timer_is_charged_again_once_it_is_lower);
    RUN_TEST(test_a_charge_ends_after_twelve_hours_however_often_it_was_stopped);
    RUN_TEST(test_a_charge_from_a_limited_input_ends_after_twelve_hours_too);
    RUN_TEST(test_only_the_time_a_pack_charges_is_counted_and_a_full_one_starts_anew);
    RUN_TEST(test_a_pack_that_was_full_when_its_time_was_over_gets_another_twelve_hours);
    RUN_TEST(test_the_time_a_chip_does_not_answer_is_counted);
    RUN_TEST(test_only_a_pack_at_rest_proves_that_it_is_full);
    RUN_TEST(test_a_pack_that_never_shows_itself_is_charged_two_hours_in_all);
    RUN_TEST(test_a_pack_its_protector_cut_off_wakes_within_the_two_hours_and_charges_on);
    RUN_TEST(test_the_charge_of_every_pack_that_is_not_proven_is_counted);
    RUN_TEST(test_the_state_says_why_it_does_not_charge);
    RUN_TEST(test_what_the_port_offers);
    RUN_TEST(test_the_ports_limit_falls_at_once_and_rises_after_equal_readings);
    RUN_TEST(test_a_pack_that_does_not_rise_for_five_minutes_asks_for_the_switch);
    RUN_TEST(test_a_pack_that_rises_again_takes_the_advice_back);
    RUN_TEST(test_only_a_charge_under_way_or_refused_is_judged);
    return UNITY_END();
}
