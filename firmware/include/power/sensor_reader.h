#pragma once

#include <power/leg_supplies.h>
#include <power/overload_guard.h>
#include <power/sensor_watch.h>
#include <algorithm>
#include <cstdint>
#include <optional>

// What the interrupts, the reading task and the control task share, each only while it holds the machine's lock.
struct OverloadWatch {
    OverloadGuard guard;
    SensorWatch sensors;
};

/**
 * The task that reads the current sensors, whenever the guard asks for a proof and by the clock (sensor_watch.h), so a
 * lasting alarm does not keep the slower checks from running. The machine is its clock, its lock, its timer and its way
 * to cut, and is told every reading: overload_alarm.cpp's on the robot, a simulated one in the host tests.
 */
template <typename Machine>
class SensorReader {
  public:
    SensorReader(Machine& machine, LegSupplies& legs) : _machine(machine), _legs(legs) {}

    // Once the task is woken or its time has come. Returns when that is, unless it is woken before.
    int64_t run() {
        bool alarming = false, due = false;
        _machine.locked([&](OverloadWatch& watch) {
            alarming = watch.guard.alarming();
            due = watch.guard.watching() && _machine.now() >= watch.sensors.dueAt();
        });
        if (alarming || due) {
            // A second round behind the other reading, before another task gets the bus, or its proofs come too late.
            _legs.together([&] {
                if (alarming) prove();
                if (due) readInTurn();
                if (alarming && due) prove();
            });
        }
        if (due) _legs.together([&] { readSums(); });
        int64_t next = OverloadGuard::NEVER;
        _machine.locked([&](OverloadWatch& watch) {
            if (alarming) watch.guard.roundEnded(_machine.now());
            if (watch.guard.watching()) next = std::max(watch.sensors.dueAt(), _machine.now());
        });
        return next;
    }

  private:
    // Until every proof is newer than now, or the supply is cut.
    void prove() {
        const int64_t since = _machine.now();
        for (;;) {
            std::optional<OverloadGuard::Reading> reading;
            _machine.locked([&](OverloadWatch& watch) { reading = watch.guard.nextReading(since); });
            if (!reading) return;
            const int64_t startedAt = _machine.now();
            if (reading->what == OverloadGuard::Reading::FLAGS) {
                readFlags(reading->index);
            } else if (reading->what == OverloadGuard::Reading::SUM) {
                const std::optional<int> milliamps = _legs.side(reading->index).totalMilliamps();
                _machine.locked([&](OverloadWatch& watch) {
                    watch.guard.sumRead(reading->index, startedAt, milliamps, _machine.now());
                    watch.sensors.sumRead(reading->index, milliamps, _machine.now());
                });
                _machine.note(*reading, startedAt, milliamps);
            } else {
                const std::optional<int> milliamps = _legs.milliamps(reading->index);
                _machine.locked([&](OverloadWatch& watch) {
                    watch.guard.legRead(reading->index, startedAt, milliamps, _machine.now());
                });
                _machine.note(*reading, startedAt, milliamps);
            }
        }
    }

    Ina3221::Check readFlags(int side) {
        const int64_t startedAt = _machine.now();
        const Ina3221::Flags flags = _legs.side(side).flags();
        const auto over = flags.settings == Ina3221::Check::RIGHT ? std::optional(flags.over) : std::nullopt;
        _machine.locked([&](OverloadWatch& watch) { watch.guard.flagsRead(side, startedAt, over, _machine.now()); });
        _machine.note({OverloadGuard::Reading::FLAGS, side}, startedAt, over);
        return flags.settings;
    }

    void readInTurn() {
        SensorWatch::Turn turn {};
        bool starting = false;
        _machine.locked([&](OverloadWatch& watch) {
            turn = watch.sensors.take(_machine.now());
            starting = watch.guard.starting();
        });
        if (turn.what == SensorWatch::Turn::LEG) {
            const int64_t startedAt = _machine.now();
            const std::optional<int> milliamps = _legs.milliamps(turn.leg);
            judge([&](SensorWatch& sensors) { return sensors.legRead(turn.leg, milliamps, _machine.now()); });
            _machine.note({OverloadGuard::Reading::LEG, turn.leg}, startedAt, milliamps);
        } else if (!starting) { // the settings change meanwhile (LegSupplies::check)
            // The mask's comes with its flags, which the guard must not miss.
            const Ina3221::Check found = Ina3221::isMask(turn.setting)
                                             ? readFlags(turn.side)
                                             : _legs.side(turn.side).check(turn.setting, LegSupplies::LIMITS);
            judge([&](SensorWatch& sensors) { return sensors.settingRead(turn.side, found); });
        }
    }

    // Apart from the reading in turn, so that the servos' bus is held for two transfers at the most, and never while an
    // alarm waits for its proofs, which read the sums themselves.
    void readSums() {
        for (int side = 0; side < 2; side++) {
            bool alarming = false;
            _machine.locked([&](OverloadWatch& watch) { alarming = watch.guard.alarming(); });
            if (alarming) return;
            const std::optional<int> milliamps = _legs.side(side).totalMilliamps();
            _machine.locked([&](OverloadWatch& watch) { watch.sensors.sumRead(side, milliamps, _machine.now()); });
        }
    }

    template <typename Judge>
    void judge(Judge&& verdict) {
        _machine.locked([&](OverloadWatch& watch) {
            const ServoBlock why = verdict(watch.sensors);
            if (why != ServoBlock::NONE && watch.guard.cut(why)) _machine.cut();
        });
    }

    Machine& _machine;
    LegSupplies& _legs;
};
