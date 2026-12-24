#pragma once

#include <peripherals/i2c_bus.h>
#include <cstdint>
#include <optional>

/**
 * The 2S boost charger, as far as the power checks need it. Its defaults charge at the current it finds the port to
 * give, and its watchdog puts them back 40 s after the last write.
 */
class Bq25887 {
  public:
    Bq25887(I2CBus& bus, uint8_t addr) : _bus(bus), _addr(addr) {}

    // Whether USB is plugged in, a supply the charger finds too weak included; nothing when it does not answer.
    std::optional<bool> usbPresent() {
        uint8_t status = 0;
        if (_bus.readReg(_addr, REG_STATUS_2, &status, 1) != ESP_OK) return std::nullopt;
        return (status & (POWER_GOOD | VBUS_STATUS)) != 0;
    }

    // Stops charging and loads the battery's net with 8 to 16 mA, for a pack to prove itself.
    bool loadBattery() { return update(REG_CONTROL_2, EN_CHARGE, 0) && update(REG_INPUT_VOLTAGE, 0, EN_BAT_DISCHARGE); }

    // Both writes are tried whatever becomes of the first.
    bool unloadBattery() {
        const bool unloaded = update(REG_INPUT_VOLTAGE, EN_BAT_DISCHARGE, 0);
        return update(REG_CONTROL_2, 0, EN_CHARGE) && unloaded;
    }

  private:
    static constexpr uint8_t REG_INPUT_VOLTAGE = 0x02;
    static constexpr uint8_t EN_BAT_DISCHARGE = 0x40;
    static constexpr uint8_t REG_CONTROL_2 = 0x06;
    static constexpr uint8_t EN_CHARGE = 0x08;
    static constexpr uint8_t REG_STATUS_2 = 0x0C;
    static constexpr uint8_t POWER_GOOD = 0x80;
    static constexpr uint8_t VBUS_STATUS = 0x70;

    bool update(uint8_t reg, uint8_t clear, uint8_t set) {
        uint8_t value = 0;
        if (_bus.readReg(_addr, reg, &value, 1) != ESP_OK) return false;
        value = (value & ~clear) | set;
        return _bus.writeReg(_addr, reg, &value, 1) == ESP_OK;
    }

    I2CBus& _bus;
    uint8_t _addr;
};
