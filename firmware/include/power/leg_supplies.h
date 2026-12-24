#pragma once

#include <board.h>
#include <esp_timer.h>
#include <peripherals/drivers/ina3221.h>
#include <peripherals/i2c_bus.h>
#include <power/overload_guard.h>
#include <power/servo_supply.h>
#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdlib>
#include <optional>

/**
 * The six legs' 6 V, measured by an INA3221 a side: their currents, and their voltages while they come up. Each sensor
 * pulls the shared alarm pin low while its side draws more than LIMITS.sum or a leg more than LIMITS.channel. While
 * both are quiet nothing has to be read (overload_guard.h).
 */
class LegSupplies {
  public:
#if CURRENT_LOG
    // Sooner than the guard needs, so no total from 17 A on goes unrecorded (current_record.h).
    static constexpr int SIDE_ALARM_MA = 8500;
#else
    static constexpr int SIDE_ALARM_MA = OverloadGuard::SIDE_LIMIT_MA;
#endif
    static constexpr Ina3221::Limits LIMITS {.sum = SIDE_ALARM_MA, .channel = OverloadGuard::LEG_LIMIT_MA};
    // What the servos may get, around the supplies' 6.0 V.
    static constexpr int MIN_MV = 5500;
    static constexpr int MAX_MV = 6600;
    // Three servos without pulses take some 30 mA. The sensor's offset is 80 uV at the most, 4 mA, and grows by 0.5 uV
    // a degree at the most.
    static constexpr int IDLE_MA = 100;
    // The supplies rise in some 5 ms.
    static constexpr int WAIT_MS = 50;
    static constexpr int POLL_MS = 5;

    explicit LegSupplies(I2CBus& bus) : _bus(bus), _sides {{bus, PINS.rightCurrents}, {bus, PINS.leftCurrents}} {}

    // In leg order.
    using SixLegs = std::array<int, 6>;

    Ina3221& side(int i) { return _sides[i]; } // right, left

    std::optional<int> milliamps(int leg) { return _sides[leg / 3].milliamps(leg % 3); }
    std::optional<SixLegs> millivolts() { return ofEveryLeg(&Ina3221::millivolts); }
    bool measureVoltagesToo() { return _sides[0].measureVoltagesToo() && _sides[1].measureVoltagesToo(); }
    bool startAlarms() { return _sides[0].alarmAbove(LIMITS) && _sides[1].alarmAbove(LIMITS); }

    // With the supply raised and the alarms watching, whether every leg is empty and has its voltage: NONE, or what is
    // wrong. The alarms go on beside the voltages. The currents are read again after them, since a leg that has no
    // voltage yet draws none.
    ServoBlock check() {
        if (const ServoBlock load = waitForIdle(); load != ServoBlock::NONE) return load;
        if (!measureVoltagesToo()) return ServoBlock::CURRENT_SENSOR;
        if (!waitForVoltages()) return ServoBlock::SUPPLY;
        if (!startAlarms()) return ServoBlock::CURRENT_SENSOR;
        return waitForIdle();
    }

    // Runs `transfers` with no other between them; false when the bus could not be had.
    template <typename Transfers>
    bool together(Transfers&& transfers) {
        return _bus.together(transfers);
    }

  private:
    static constexpr const board::PowerPins& PINS = board::BOARD.power;

    std::optional<SixLegs> ofEveryLeg(std::optional<int> (Ina3221::*value)(int)) {
        SixLegs all;
        for (int leg = 0; leg < 6; leg++) {
            const std::optional<int> one = (_sides[leg / 3].*value)(leg % 3);
            if (!one) return std::nullopt;
            all[leg] = *one;
        }
        return all;
    }

    // Whether `reached` came true within WAIT_MS. The first look comes after two rounds of the sensors, since their
    // registers still hold what they measured before.
    template <typename Reached>
    static bool waitFor(Reached&& reached) {
        const int64_t start = esp_timer_get_time();
        do {
            vTaskDelay(pdMS_TO_TICKS(POLL_MS));
            if (reached()) return true;
        } while (esp_timer_get_time() - start < WAIT_MS * 1000);
        return false;
    }

    bool waitForVoltages() {
        return waitFor([&] {
            const std::optional<SixLegs> mv = millivolts();
            return mv && std::all_of(mv->begin(), mv->end(), [](int leg) { return leg >= MIN_MV && leg <= MAX_MV; });
        });
    }

    ServoBlock waitForIdle() {
        ServoBlock fault = ServoBlock::NONE;
        waitFor([&] {
            const std::optional<SixLegs> legs = ofEveryLeg(&Ina3221::milliamps);
            if (!legs) {
                fault = ServoBlock::CURRENT_SENSOR;
                return true;
            }
            const bool idle = std::all_of(legs->begin(), legs->end(), [](int leg) { return std::abs(leg) <= IDLE_MA; });
            fault = idle ? ServoBlock::NONE : ServoBlock::LEG_LOAD;
            return idle;
        });
        return fault;
    }

    I2CBus& _bus;
    Ina3221 _sides[2];
};
