#pragma once

#include <power/leg_supplies.h>
#include <power/overload_alarm.h>
#include <power/servo_supply.h>
#include <power/supply_claim.h>
#include <cstdint>
#include <optional>

/**
 * The servos' 6 V for a set time at the first power-on, the servo boards' outputs held off: without asking for six
 * voltages, since jumpers hold some supplies off then, but with the overload alarm watching before the supply rises.
 * The control task's alone, as the robot's own switching-on is, which its claim keeps out meanwhile (supply_claim.h).
 */
class BenchSupply {
  public:
    static constexpr int MAX_SECONDS = 60;
    static constexpr int SETTLE_MS = 5; // two rounds of all twelve conversions, 0.92 ms each

    explicit BenchSupply(I2CBus& bus) : _legs(bus) {}

    // What a run left to read: the last currents while it was on, the voltages as its time was up, and why it ended.
    struct Report {
        bool on = false;
        int64_t endsAtMs = 0;
        const char* ended = "not switched on yet";
        bool alarmed = false; // a side or a leg drew more than its limit at some tick
        std::optional<LegSupplies::SixLegs> milliamps;
        std::optional<LegSupplies::SixLegs> millivolts;
    };
    const Report& report() const { return _report; }

    // Why it stays off, or nullptr once it is on.
    const char* raise(int64_t nowMs, int seconds) {
        const ServoBlock block = servo_supply::block;
        if (block != ServoBlock::NONE) return name(block);
        if (seconds < 1 || seconds > MAX_SECONDS) return "the time must be 1 to 60 s";
        switch (supplyClaim.take(SupplyUser::BENCH)) {
            case SupplyUser::NOBODY: break;
            case SupplyUser::BENCH: return "the 6 V is on already";
            case SupplyUser::ROBOT: return "the robot's servos have power";
            case SupplyUser::UPDATE: return name(ServoBlock::UPDATING);
        }
        if (!_legs.startAlarms()) {
            supplyClaim.giveBack(SupplyUser::BENCH);
            return name(ServoBlock::CURRENT_SENSOR);
        }
        _report = {.on = true, .endsAtMs = nowMs + seconds * 1000, .ended = "still on"};
        overload_alarm::watch();
        // At once: what hangs on the 6 V now is the test's to choose.
        overload_alarm::started();
        overload_alarm::raise();
        return nullptr;
    }

    void step(int64_t nowMs) {
        if (!_report.on) return;
        // ServoController::deactivate
        if (!supplyClaim.heldBy(SupplyUser::BENCH)) return end("the robot's servos were switched off");
        const bool alarming = gpio_ll_get_level(&GPIO, board::BOARD.power.overloadAlarm) == 0;
        _report.alarmed |= alarming;
        if (const auto measured = overload_alarm::milliamps()) _report.milliamps = measured;
        if (const ServoBlock cut = overload_alarm::cause(); cut != ServoBlock::NONE) return end(name(cut));
        if (const ServoBlock block = servo_supply::block; block != ServoBlock::NONE) return end(name(block));
        if (nowMs < _report.endsAtMs) return;
        // At the very end, since the sensors raise the alarm later while they measure voltages too, and not during an
        // alarm, whose proofs need the bus.
        if (!alarming && _legs.measureVoltagesToo()) {
            vTaskDelay(pdMS_TO_TICKS(SETTLE_MS));
            _report.millivolts = _legs.millivolts();
        }
        // The check of the sensors' settings may have met that change and cut for it; any other cut still counts.
        const ServoBlock cut = overload_alarm::cause();
        end(cut == ServoBlock::NONE || cut == ServoBlock::CURRENT_SENSOR ? "its time was up" : name(cut));
    }

    void stop() {
        if (_report.on) end("switched off by command");
    }

  private:
    void end(const char* why) {
        servo_supply::cut();
        overload_alarm::release();
        supplyClaim.giveBack(SupplyUser::BENCH);
        _report.on = false;
        _report.ended = why;
    }

    LegSupplies _legs;
    Report _report;
};
