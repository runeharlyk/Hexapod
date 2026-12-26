#pragma once

// Host stand-in for the overload alarm's interrupts and task: a test cuts the supply as they would.

#include <power/leg_supplies.h>
#include <power/servo_supply.h>
#include <power/step_rate_limit.h>
#include <functional>
#include <optional>

namespace overload_alarm {

inline bool watching = false;
inline bool starting = false;
inline ServoBlock cutFor = ServoBlock::NONE;
inline std::optional<LegSupplies::SixLegs> measured;
// Runs before each decision to switch something on, as an interrupt that comes just then.
inline std::function<void()> beforeSwitching;

inline void watch() {
    watching = starting = true;
    cutFor = ServoBlock::NONE;
}
inline void started() { starting = false; }
inline void release() {
    watching = starting = false;
    measured.reset();
}
inline ServoBlock cause() { return cutFor; }
inline std::optional<LegSupplies::SixLegs> milliamps() { return measured; }
inline std::optional<ServoLoad> takeLoad() { return std::nullopt; }

inline void trip(ServoBlock why) {
    servo_supply::cut();
    cutFor = why;
}

inline bool uncut() {
    if (beforeSwitching) beforeSwitching();
    return watching && cutFor == ServoBlock::NONE;
}
inline bool raise() {
    if (!uncut()) return false;
    servo_supply::raise();
    return true;
}
inline bool enableOutputs() {
    if (!uncut()) return false;
    servo_supply::enableOutputs();
    return true;
}

} // namespace overload_alarm
