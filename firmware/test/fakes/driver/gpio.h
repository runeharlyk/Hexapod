#pragma once

// Host stand-in for the pin functions I2CBus uses (driver/gpio.h). A pin reads low while a test holds it so.

#include <set>

enum gpio_num_t : int { GPIO_NUM_NC = -1 };
enum gpio_mode_t { GPIO_MODE_INPUT_OUTPUT_OD };

namespace fake_gpio {
inline std::set<int> heldLow;
}

inline int gpio_get_level(gpio_num_t pin) { return fake_gpio::heldLow.count(pin) ? 0 : 1; }
inline int gpio_set_level(gpio_num_t, uint32_t) { return 0; }
inline int gpio_set_direction(gpio_num_t, gpio_mode_t) { return 0; }
