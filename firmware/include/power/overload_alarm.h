#pragma once

#include <power/leg_supplies.h>
#include <power/servo_supply.h>
#include <power/step_rate_limit.h>
#include <optional>

// The current sensors' alarm pin, a hardware timer and the task that reads the sensors in answer: together they cut the
// servos' supply before the battery's protector cuts everything (overload_guard.h).
namespace overload_alarm {

// Once, before the servos are first switched on: false when any part is missing, and the servos must then stay off.
bool begin();

// Control task, as all down to cause(): from the sensors' alarms being set until the servos are switched off. Until
// started() any alarm cuts at once, and so does the time (OverloadGuard::START_US).
void watch();
void started();
void release();

// The supply, and later the outputs, on: only while nothing has cut since watch(), decided in one step with the cuts,
// so none is undone. False when one had.
bool raise();
bool enableOutputs();

// Why the supply was cut since watch(), NONE while it was not.
ServoBlock cause();

// Any task: the legs' currents, each read every 0.12 s; none before all six were read since watch(), when a reading is
// old, or while the servos are off.
std::optional<LegSupplies::SixLegs> milliamps();

// Control task: what the sensors showed since the last call, none when nothing was read.
std::optional<ServoLoad> takeLoad();

} // namespace overload_alarm
