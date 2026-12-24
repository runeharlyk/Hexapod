#pragma once

// Host stand-in for firmware/include/peripherals/i2c_bus.h, found first on the native include path.
// Each device is a 256-byte register file, or one of 16-bit registers (`words`), high byte first; every write is
// recorded so a test can check the order in which a driver touched the chip, not only where it left it. A device
// answers while it has registers and is not marked absent, so a test can unplug a chip and plug it back with its
// registers intact. Each transfer, answered or not, takes transferUs of the host clock, so a test can time what a
// driver spends on the bus. A read override answers a read in place of the register file, so a test can script a chip's
// replies, failures included; a write override refuses a write the chip would take, which then neither lands nor is
// recorded, as a glitch on the bus. A scan's probes are recorded in order; a busy bus refuses them, as the real one
// does when another task holds it, and a faulty one fails them, as the real one does when it is down or a probe times
// out.

#include <array>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <vector>
#include <host_clock.h>
#include <peripherals/i2c_health.h>

using esp_err_t = int;
constexpr esp_err_t ESP_OK = 0;
constexpr esp_err_t ESP_FAIL = -1;

using TickType_t = uint32_t;
#define pdMS_TO_TICKS(ms) static_cast<TickType_t>(ms)
inline void vTaskDelay(TickType_t ticks) { host_clock::advance(ticks * 1000); }
enum gpio_num_t : int {};

struct FakeWrite {
    uint8_t addr;
    uint8_t reg;
    std::vector<uint8_t> bytes;
};

class I2CBus {
  public:
    static I2CBus& instance() {
        static I2CBus inst;
        return inst;
    }

    void reset() {
        registers.clear();
        words.clear();
        writes.clear();
        absent.clear();
        attempts.clear();
        readOverride = nullptr;
        writeOverride = nullptr;
        transferUs = 0;
        probed.clear();
        busy = false;
        faulty = false;
    }

    // The bus is up before any driver touches it, so the servo controller's start-up has nothing to do.
    bool isInitialized() const { return true; }
    void begin(gpio_num_t, gpio_num_t, uint32_t) {}

    template <typename Transfers>
    bool together(Transfers&& transfers) {
        if (busy) return false;
        transfers();
        return true;
    }

    bool probe(uint8_t addr) { return registers.count(addr) + words.count(addr) != 0 && absent.count(addr) == 0; }

    i2c_health::Probe tryProbe(uint8_t addr) {
        if (busy) return i2c_health::Probe::BUSY;
        if (faulty) return i2c_health::Probe::FAULT;
        probed.push_back(addr);
        return probe(addr) ? i2c_health::Probe::PRESENT : i2c_health::Probe::ABSENT;
    }

    esp_err_t writeReg(uint8_t addr, uint8_t reg, const uint8_t* data, size_t len) {
        transfer(addr);
        if (writeOverride) {
            if (const std::optional<esp_err_t> answer = writeOverride(addr, reg, data, len)) return *answer;
        }
        if (!probe(addr)) return ESP_FAIL;
        writes.push_back({addr, reg, std::vector<uint8_t>(data, data + len)});
        if (words.count(addr)) {
            words[addr][reg] = static_cast<uint16_t>(data[0] << 8 | data[1]);
            return ESP_OK;
        }
        // Auto-increment, as on the PCA9685 with MODE1.AI set.
        for (size_t i = 0; i < len; i++) registers[addr][(reg + i) & 0xFF] = data[i];
        return ESP_OK;
    }

    esp_err_t readReg(uint8_t addr, uint8_t reg, uint8_t* data, size_t len) {
        transfer(addr);
        if (readOverride) {
            if (const std::optional<esp_err_t> answer = readOverride(addr, reg, data, len)) return *answer;
        }
        if (!probe(addr)) return ESP_FAIL;
        if (words.count(addr)) {
            data[0] = words[addr][reg] >> 8;
            data[1] = words[addr][reg] & 0xFF;
            return ESP_OK;
        }
        for (size_t i = 0; i < len; i++) data[i] = registers[addr][(reg + i) & 0xFF];
        return ESP_OK;
    }

    std::map<uint8_t, std::array<uint8_t, 256>> registers;
    std::map<uint8_t, std::array<uint16_t, 256>> words;
    std::vector<FakeWrite> writes;
    std::set<uint8_t> absent;
    // Register transfers addressed to each device, answered or not.
    std::map<uint8_t, int> attempts;
    // Answers a read, filling `data` as the chip would, or declines it to the register file.
    std::function<std::optional<esp_err_t>(uint8_t addr, uint8_t reg, uint8_t* data, size_t len)> readOverride;
    // Refuses a write with the error it returns, or declines it to the register file.
    std::function<std::optional<esp_err_t>(uint8_t addr, uint8_t reg, const uint8_t* data, size_t len)> writeOverride;
    int64_t transferUs = 0;
    // The addresses tryProbe() put on the bus, in order; a refused or failed probe is not listed.
    std::vector<uint8_t> probed;
    bool busy = false;
    bool faulty = false;

  private:
    void transfer(uint8_t addr) {
        attempts[addr]++;
        host_clock::advance(transferUs);
    }
};
