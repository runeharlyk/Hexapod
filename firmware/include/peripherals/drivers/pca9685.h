#pragma once

#include <board.h>
#include <peripherals/i2c_bus.h>
#include <algorithm>
#include <array>
#include <cmath>

class PCA9685Driver {
  public:
    static constexpr uint8_t DEFAULT_ADDR = 0x40;
    static constexpr uint16_t LAST_COUNT = 4095;
    // The count each channel's pulse begins at.
    using Starts = std::array<uint16_t, 16>;

    PCA9685Driver(uint8_t addr = DEFAULT_ADDR, const Starts& starts = {}) : _addr(addr), _starts(starts) {}

    // Starts the chip asleep with every channel fully off, and leaves it asleep until wakeup(). The
    // chip keeps its registers across an ESP reset, running or asleep with the last pose, and any
    // MODE1 write that clears SLEEP restarts those channels: the legs would jump to that pose. The
    // prescale can only be written while asleep.
    bool begin(uint32_t oscillatorHz, float pwmHz) {
        if (!I2CBus::instance().probe(_addr)) return false;

        allOff();
        writeReg(REG_MODE1, MODE1_SLEEP | MODE1_AI);
        writeReg(REG_PRESCALE, prescale(oscillatorHz, pwmHz));

        _initialized = true;
        return true;
    }

    // Every channel fully off, whatever pulse its registers held: a waking chip then restarts none. False when the
    // write did not reach the chip.
    bool allOff() { return writeReg(REG_ALL_LED_OFF_H, FULL_OFF_BIT); }

    void sleep() {
        uint8_t mode = readReg(REG_MODE1);
        writeReg(REG_MODE1, (mode & ~MODE1_RESTART) | MODE1_SLEEP);
        vTaskDelay(pdMS_TO_TICKS(5));
    }

    void wakeup() {
        uint8_t mode = readReg(REG_MODE1);
        uint8_t wakeMode = mode & ~MODE1_SLEEP;
        writeReg(REG_MODE1, wakeMode);
        vTaskDelay(pdMS_TO_TICKS(5));
        writeReg(REG_MODE1, wakeMode | MODE1_RESTART);
    }

    uint8_t setPWM(uint8_t channel, uint16_t width) {
        if (channel > 15) return 1;

        uint8_t buf[4];
        encode(channel, width, buf);
        return I2CBus::instance().writeReg(_addr, REG_LED0_ON_L + 4 * channel, buf, 4) == ESP_OK ? 0 : 1;
    }

    uint8_t setMultiplePWM(const uint16_t* values, uint8_t length) {
        if (length > 16) length = 16;

        uint8_t buf[64];
        for (uint8_t i = 0; i < length; i++) encode(i, values[i], buf + 4 * i);
        for (uint8_t from = 0; from < length; from += CHANNELS_PER_TRANSFER) {
            const uint8_t count = std::min<uint8_t>(length - from, CHANNELS_PER_TRANSFER);
            if (I2CBus::instance().writeReg(_addr, REG_LED0_ON_L + 4 * from, buf + 4 * from, 4 * count) != ESP_OK)
                return 1;
        }
        return 0;
    }

    bool isInitialized() const { return _initialized; }

    // Read back from the chip, since begin() and wakeup() do not check their writes: awake, counting up its registers
    // and at the prescale of the rate asked for.
    bool runsAt(uint32_t oscillatorHz, float pwmHz) {
        uint8_t mode = 0, scale = 0;
        return I2CBus::instance().readReg(_addr, REG_MODE1, &mode, 1) == ESP_OK && !(mode & MODE1_SLEEP) &&
               (mode & MODE1_AI) && I2CBus::instance().readReg(_addr, REG_PRESCALE, &scale, 1) == ESP_OK &&
               scale == prescale(oscillatorHz, pwmHz);
    }

    // begin() sets auto-increment, which the chip clears at power-on: a chip that answers without it has
    // lost power since. A failed read says nothing either way.
    bool lostConfiguration() {
        uint8_t mode = 0;
        return I2CBus::instance().readReg(_addr, REG_MODE1, &mode, 1) == ESP_OK && !(mode & MODE1_AI);
    }

  private:
    static constexpr uint8_t CHANNELS_PER_TRANSFER = board::BOARD.channelsPerTransfer;

    static constexpr uint8_t REG_MODE1 = 0x00;
    static constexpr uint8_t REG_MODE2 = 0x01;
    static constexpr uint8_t REG_PRESCALE = 0xFE;
    static constexpr uint8_t REG_LED0_ON_L = 0x06;
    static constexpr uint8_t REG_ALL_LED_OFF_H = 0xFD;

    static constexpr uint8_t MODE1_RESTART = 0x80;
    static constexpr uint8_t MODE1_SLEEP = 0x10;
    static constexpr uint8_t MODE1_AI = 0x20;

    static constexpr uint8_t FULL_OFF_BIT = 0x10;

    // A pulse of `width` counts, or none at 0. The chip skips a pulse at every new width if the pulse runs past its
    // last count or the start moves (NXP's data sheet, 7.3.3), so neither happens, a channel that is off included.
    void encode(uint8_t channel, uint16_t width, uint8_t out[4]) const {
        const uint16_t on = _starts[channel];
        const uint16_t off = std::min<uint32_t>(on + width, LAST_COUNT);
        out[0] = on & 0xFF;
        out[1] = on >> 8;
        out[2] = width ? off & 0xFF : 0;
        out[3] = width ? off >> 8 : FULL_OFF_BIT;
    }

    bool writeReg(uint8_t reg, uint8_t val) { return I2CBus::instance().writeReg(_addr, reg, &val, 1) == ESP_OK; }

    uint8_t readReg(uint8_t reg) {
        uint8_t val = 0;
        I2CBus::instance().readReg(_addr, reg, &val, 1);
        return val;
    }

    // The datasheet's prescale: round(oscillator / (4096 * rate)) - 1, within the chip's 3 to 255.
    static uint8_t prescale(uint32_t oscillatorHz, float pwmHz) {
        const float value = std::round(oscillatorHz / (4096.0f * pwmHz)) - 1;
        return static_cast<uint8_t>(std::clamp(value, 3.0f, 255.0f));
    }

    uint8_t _addr;
    Starts _starts;
    bool _initialized = false;
};
