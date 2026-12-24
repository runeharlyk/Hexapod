#pragma once

// Host stand-in for the pin registers servo_supply writes (hal/gpio_ll.h): it keeps each pin's level and every write in
// order.

#include <cstdint>
#include <map>
#include <utility>
#include <vector>

struct gpio_dev_t {};
inline gpio_dev_t GPIO;

namespace fake_gpio {
inline std::map<int, int> levels;
inline std::vector<std::pair<int, int>> writes;
} // namespace fake_gpio

// A pin nothing drives reads high, as the open drains it stands for are pulled up.
inline int gpio_ll_get_level(gpio_dev_t*, uint32_t pin) {
    const auto level = fake_gpio::levels.find(static_cast<int>(pin));
    return level == fake_gpio::levels.end() ? 1 : level->second;
}

inline void gpio_ll_set_level(gpio_dev_t*, uint32_t pin, uint32_t level) {
    fake_gpio::levels[static_cast<int>(pin)] = static_cast<int>(level);
    fake_gpio::writes.push_back({static_cast<int>(pin), static_cast<int>(level)});
}
