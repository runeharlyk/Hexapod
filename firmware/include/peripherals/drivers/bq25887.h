#pragma once

#include <peripherals/i2c_bus.h>
#include <array>
#include <cstdint>
#include <optional>

/**
 * The 2S boost charger (datasheet SLUSD89B). While it is served it keeps what the firmware wrote. 40 s after the last
 * time its watchdog puts the charge voltage, the charge current and charging itself back to its defaults, 4.20 V a
 * cell, 1.5 A and on; the input limit stays.
 */
class Bq25887 {
  public:
    /** A register with the bits of it that are a setting. */
    struct Setting {
        uint8_t reg;
        uint8_t mask;
        uint8_t value;
    };

    enum class Charging : uint8_t { OFF, TRICKLE, PRECHARGE, FAST, TAPER, TOP_OFF, DONE };

    struct Status {
        bool plugged;   // a supply is in, one found too weak included
        bool powerGood; // a supply is in and its kind detected, which writes the input limit anew
        Charging charging;
        bool temperature; // the thermistor reads too cold or too hot, or is not there
        bool timerExpired;
        bool fault; // the input's voltage or the chip's temperature is too high
    };

    static constexpr int MOST_CELL_MV = 4100;
    static constexpr int MOST_CHARGE_MA = 1500;
    static_assert(MOST_CELL_MV <= 4200 && MOST_CHARGE_MA <= 2200, "past the cells' or the charger's limit");

    /** What must be in the chip for it to charge. Its defaults, but for the charge voltage. */
    static constexpr std::array<Setting, 8> SETTINGS {{
        {0x00, 0xFF, (MOST_CELL_MV - 3400) / 5},
        {0x01, 0xFF, 0x40 | MOST_CHARGE_MA / 50}, // bit 6 is the ILIM pin's cap of 2.5 A
        {0x02, 0xFF, 0x84},                       // the supply's lowest voltage, and the battery's load off
        {0x04, 0xFF, 0x22},                       // precharge and end of charge 150 mA
        {0x05, 0xFF, 0x9D},                       // watchdog 40 s, safety timer 12 to 24 h
        {0x06, 0xF7, 0x75},                       // bit 3 is charging itself
        {0x08, 0x1F, 0x0D},                       // 8.0 V when warm, 20 % of the current when cool
        {0x2A, 0xC0, 0xC0},                       // balancing on
    }};

    Bq25887(I2CBus& bus, uint8_t addr) : _bus(bus), _addr(addr) {}

    // Whether USB is plugged in, a supply the charger finds too weak included; nothing when it does not answer.
    std::optional<bool> usbPresent() {
        const std::optional<uint8_t> status = read(REG_STATUS_2);
        if (!status) return std::nullopt;
        return (*status & (POWER_GOOD | VBUS_STATUS)) != 0;
    }

    std::optional<Status> status() {
        uint8_t s[4];
        if (_bus.readReg(_addr, REG_STATUS_1, s, sizeof(s)) != ESP_OK) return std::nullopt;
        const uint8_t thermistor = s[2] & 0x07;
        return Status {.plugged = (s[1] & (POWER_GOOD | VBUS_STATUS)) != 0,
                       .powerGood = (s[1] & POWER_GOOD) != 0,
                       .charging = static_cast<Charging>(s[0] & 0x07),
                       .temperature = thermistor == TS_COLD || thermistor == TS_HOT,
                       .timerExpired = (s[3] & 0x10) != 0,
                       .fault = (s[3] & 0xC0) != 0};
    }

    // Whether the chip holds it; nothing when it does not answer.
    std::optional<bool> holds(const Setting& setting) {
        const std::optional<uint8_t> value = read(setting.reg);
        if (!value) return std::nullopt;
        return (*value & setting.mask) == setting.value;
    }
    bool put(const Setting& setting) { return update(setting.reg, setting.mask, setting.value); }

    // With the chip's own search for a limit (EN_ICO, bit 5) off, so this one alone decides, and neither search forced.
    static constexpr Setting input(int milliamps) {
        return {0x03, 0xFF, static_cast<uint8_t>((milliamps - 500) / 100)};
    }

    std::optional<bool> charges() { return holds({REG_CONTROL_2, EN_CHARGE, EN_CHARGE}); }
    bool setCharging(bool on) { return update(REG_CONTROL_2, EN_CHARGE, on ? EN_CHARGE : 0); }

    // The only write that serves the watchdog. The register's other settings, top-off and forced PWM, stay off.
    bool serveWatchdog() {
        const uint8_t reset = 0x40;
        return _bus.writeReg(_addr, 0x07, &reset, 1) == ESP_OK;
    }

    // Stops charging and loads the battery's net with 8 to 16 mA, for a pack to prove itself.
    bool loadBattery() { return setCharging(false) && update(REG_INPUT_VOLTAGE, EN_BAT_DISCHARGE, EN_BAT_DISCHARGE); }

    // Charging stays off until ChargeControl allows it.
    bool unloadBattery() { return update(REG_INPUT_VOLTAGE, EN_BAT_DISCHARGE, 0); }

  private:
    static constexpr uint8_t REG_INPUT_VOLTAGE = 0x02;
    static constexpr uint8_t EN_BAT_DISCHARGE = 0x40;
    static constexpr uint8_t REG_CONTROL_2 = 0x06;
    static constexpr uint8_t EN_CHARGE = 0x08;
    static constexpr uint8_t REG_STATUS_1 = 0x0B;
    static constexpr uint8_t REG_STATUS_2 = 0x0C;
    static constexpr uint8_t POWER_GOOD = 0x80;
    static constexpr uint8_t VBUS_STATUS = 0x70;
    static constexpr uint8_t TS_COLD = 5, TS_HOT = 6;

    std::optional<uint8_t> read(uint8_t reg) {
        uint8_t value = 0;
        if (_bus.readReg(_addr, reg, &value, 1) != ESP_OK) return std::nullopt;
        return value;
    }

    bool update(uint8_t reg, uint8_t mask, uint8_t bits) {
        const std::optional<uint8_t> value = read(reg);
        if (!value) return false;
        const uint8_t next = (*value & ~mask) | bits;
        return _bus.writeReg(_addr, reg, &next, 1) == ESP_OK;
    }

    I2CBus& _bus;
    uint8_t _addr;
};
