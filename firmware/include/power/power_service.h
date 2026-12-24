#pragma once

// The power side of a board that switches its supplies (board.h, power): the battery, the charger and what they allow
// the servos. Nothing here runs on any other board.
namespace power_service {

// First thing in app_main: the servos' two pins, the cuts before a restart and a sleep, the 5 V and the charger's bus.
void begin();

// Once the settings are read: the task that decides whether the servos may have power (power_policy.h).
void start();

// Any task: 0 before the first measurement.
float batteryVolts();

} // namespace power_service
