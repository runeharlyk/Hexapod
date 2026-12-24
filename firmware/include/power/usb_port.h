#pragma once

#include <optional>

/**
 * What the USB port can give, from half the voltage of its CC line (docs/firmware.md, Charger). It falls at once and
 * rises only after RAISE_AFTER equal readings in a row; a voltage no port gives counts as the weakest port.
 */
class UsbPort {
  public:
    static constexpr int LEAST_MA = 500;
    static constexpr int RAISE_AFTER = 3;

    // Once per poll; nothing when the converter failed.
    void read(std::optional<int> millivolts) {
        const int offered = millivolts ? milliampsAt(*millivolts) : LEAST_MA;
        _equal = offered == _offered ? _equal + 1 : 1;
        _offered = offered;
        if (offered < _milliamps || _equal >= RAISE_AFTER) _milliamps = offered;
    }

    int milliamps() const { return _milliamps; }

    static constexpr int milliampsAt(int millivolts) {
        if (millivolts < 350 || millivolts > 1020) return LEAST_MA;
        return millivolts < 655 ? 1500 : 2500;
    }

  private:
    int _milliamps = LEAST_MA;
    int _offered = LEAST_MA;
    int _equal = 0;
};
