#pragma once

#include <peripherals/i2c_bus.h>
#include <cstdint>
#include <optional>

/**
 * Three channels of current and voltage, each behind a 20 mOhm shunt, where a count of 40 uV is 2 mA. The counts begin
 * at bit 1 in the sum and its limit, which so read milliamps as they are, and at bit 3 in a channel's own register,
 * which reads 0.25 mA and ends at 8.19 A (SBOS576C, 8.2.2 and 8.2.14).
 */
class Ina3221 {
  public:
    static constexpr int CHANNELS = 3;

    Ina3221(I2CBus& bus, uint8_t addr) : _bus(bus), _addr(addr) {}

    // The voltages beside the currents and their alarm, which then sees an overload in twice the time.
    bool measureVoltagesToo() { return write(REG_CONFIG, SHUNTS_AND_BUS_VOLTAGES); }

    std::optional<int> millivolts(int channel) { return read(REG_BUS_1 + 2 * channel); }
    std::optional<int> milliamps(int channel) {
        const std::optional<int> quarters = read(REG_SHUNT_1 + 2 * channel);
        return quarters ? std::optional<int>(*quarters / 4) : std::nullopt;
    }

    struct Limits {
        int sum, channel; // mA; a channel's under the 8.19 A its register ends at
    };

    // Currents alone, all three every 0.46 ms, with CRITICAL low while the sum or a channel is over its limit. The
    // limits go in before the bits that apply them, and all are read back.
    bool alarmAbove(const Limits& limits) {
        for (int i = 0; i < SETTINGS; i++) {
            const Setting setting = settingOf(i, limits);
            if (!write(setting.reg, setting.value)) return false;
        }
        for (int i = 0; i < SETTINGS; i++) {
            if (!isMask(i) && check(i, limits) != Check::RIGHT) return false;
        }
        return flags().settings == Check::RIGHT;
    }

    enum class Check { RIGHT, WRONG, SILENT };
    static constexpr int SETTINGS = 6;
    // The one flags() checks and check() must not, since reading it clears them.
    static constexpr bool isMask(int setting) { return setting == CHANNELS + 1; }

    // One transfer: whether a setting is still as alarmAbove() left it, which a sensor that lost its power is not.
    Check check(int setting, const Limits& limits) {
        const Setting expected = settingOf(setting, limits);
        const std::optional<int> value = read(expected.reg);
        if (!value) return Check::SILENT;
        return *value == expected.value ? Check::RIGHT : Check::WRONG;
    }

    struct Flags {
        Check settings; // the mask's own
        int over;       // a bit per channel that passed its limit since the last call
    };

    Flags flags() {
        const std::optional<int> mask = read(REG_MASK);
        if (!mask) return {Check::SILENT, 0};
        if ((*mask & MASK_SETTINGS) != SUM_OF_ALL) return {Check::WRONG, 0};
        int over = 0;
        for (int channel = 0; channel < CHANNELS; channel++)
            if (*mask & CHANNEL_1_FLAG >> channel) over |= 1 << channel;
        return {Check::RIGHT, over};
    }

    // Of what each channel can show, so too low when one is beyond its 8.19 A.
    std::optional<int> totalMilliamps() { return read(REG_SUM); }

  private:
    static constexpr uint8_t REG_CONFIG = 0x00;
    static constexpr uint8_t REG_SHUNT_1 = 0x01;
    static constexpr uint8_t REG_BUS_1 = 0x02;
    static constexpr uint8_t REG_CHANNEL_LIMIT_1 = 0x07;
    static constexpr uint8_t REG_SUM = 0x0D;
    static constexpr uint8_t REG_SUM_LIMIT = 0x0E;
    static constexpr uint8_t REG_MASK = 0x0F;

    // All channels, continuous, conversions of 140 us, no averaging.
    static constexpr int SHUNTS = 0x7005;
    static constexpr int SHUNTS_AND_BUS_VOLTAGES = 0x7007;
    // The three summation bits; neither alarm latched. The bits below are flags.
    static constexpr int SUM_OF_ALL = 0x7000;
    static constexpr int MASK_SETTINGS = 0x7C00;
    static constexpr int CHANNEL_1_FLAG = 0x0200;

    struct Setting {
        uint8_t reg;
        int value;
    };

    static Setting settingOf(int i, const Limits& limits) {
        if (i < CHANNELS) return {static_cast<uint8_t>(REG_CHANNEL_LIMIT_1 + 2 * i), limits.channel * 4};
        if (i == CHANNELS) return {REG_SUM_LIMIT, limits.sum};
        return isMask(i) ? Setting {REG_MASK, SUM_OF_ALL} : Setting {REG_CONFIG, SHUNTS};
    }

    bool write(uint8_t reg, int value) {
        const uint8_t bytes[2] = {static_cast<uint8_t>(value >> 8), static_cast<uint8_t>(value)};
        return _bus.writeReg(_addr, reg, bytes, 2) == ESP_OK;
    }

    std::optional<int> read(uint8_t reg) {
        uint8_t bytes[2] = {};
        if (_bus.readReg(_addr, reg, bytes, 2) != ESP_OK) return std::nullopt;
        return static_cast<int16_t>(bytes[0] << 8 | bytes[1]);
    }

    I2CBus& _bus;
    uint8_t _addr;
};
