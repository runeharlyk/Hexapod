#pragma once

#include <board.h>
#include <esp_attr.h>
#include <hal/gpio_ll.h>
#include <atomic>
#include <cstdint>

// Why the servos are without power on a board that switches their supply.
enum class ServoBlock : uint8_t {
    NONE,
    CHECKING,       // no pack proven yet
    NO_PACK,        // the battery's voltage falls under the charger's own load
    USB,            // plugged in
    CHARGER,        // the charger does not answer, so USB could not be seen
    BATTERY_LOW,    // latched until the next start
    UPDATING,       // new firmware is written
    SERVO_BOARD,    // a PCA9685 did not start or stopped answering
    SUPPLY,         // a leg's 6 V did not come up
    CURRENT_SENSOR, // an INA3221 did not start, stopped answering or lost its settings
    OVERLOAD,
    BENCH,        // a command of the first power-on holds the supply (bench.h)
    UNWATCHED,    // the battery's or the overload's watch did not start
    LEG_LOAD,     // a leg draws current before its servos get pulses
    LEG_OVERLOAD, // a leg drew more than its servos can (sensor_watch.h)
};

inline const char* name(ServoBlock block) {
    switch (block) {
        case ServoBlock::NONE: return "none";
        case ServoBlock::CHECKING: return "no pack proven yet";
        case ServoBlock::NO_PACK: return "no pack";
        case ServoBlock::USB: return "USB is plugged in";
        case ServoBlock::CHARGER: return "the charger does not answer";
        case ServoBlock::BATTERY_LOW: return "the battery is low";
        case ServoBlock::UPDATING: return "new firmware is written";
        case ServoBlock::SERVO_BOARD: return "a servo board does not answer";
        case ServoBlock::SUPPLY: return "a leg's supply did not come up";
        case ServoBlock::CURRENT_SENSOR: return "a current sensor does not answer";
        case ServoBlock::OVERLOAD: return "the servos drew too much current";
        case ServoBlock::BENCH: return "a test command holds the 6 V";
        case ServoBlock::UNWATCHED: return "the battery or the overload alarm cannot be watched";
        case ServoBlock::LEG_LOAD: return "a leg draws current with its servos at rest";
        case ServoBlock::LEG_OVERLOAD: return "a leg drew more current than its servos can";
    }
    return "?";
}

/**
 * The two pins between the servos and their pulses: the 6 V supplies' enable and the PCA9685s' shared output enable.
 * Resistors on the board hold both off through a reset of the pins and in deep sleep; a restart by software keeps the
 * pins as they were, so it must cut first.
 */
namespace servo_supply {

inline constexpr const board::PowerPins& PINS = board::BOARD.power;

// Set by the power task, read as the servos are switched on.
inline std::atomic<ServoBlock> block {ServoBlock::CHECKING};

// Why the robot last refused the servos power or took it, NONE once they are on again, and how often since boot it did.
inline std::atomic<ServoBlock> lastOff {ServoBlock::NONE};
inline std::atomic<uint32_t> offs {0};

// The reason before the count, so whoever sees a new count sees its reason.
inline void noteOff(ServoBlock why) {
    lastOff = why;
    offs++;
}

// Outputs first, then the supplies. Callable from any task, an interrupt and the panic handler: it writes the pins'
// registers itself and touches no flash.
FORCE_INLINE_ATTR void cut() {
    if constexpr (PINS.fitted()) {
        gpio_ll_set_level(&GPIO, PINS.servoOutputsOff, 1);
        gpio_ll_set_level(&GPIO, PINS.servoSupply, 0);
    }
}

// Only through overload_alarm, which keeps either from undoing a cut.
inline void raise() { gpio_ll_set_level(&GPIO, PINS.servoSupply, 1); }
inline void enableOutputs() { gpio_ll_set_level(&GPIO, PINS.servoOutputsOff, 0); }

} // namespace servo_supply
