#pragma once

#include <driver/gpio.h>
#include <driver/i2c_master.h>
#include <esp_log.h>
#include <esp_rom_sys.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <functional>
#include <cstring>
#include <peripherals/i2c_health.h>

class I2CBus {
    static constexpr const char* TAG = "I2CBus";
    // The i2c_master driver takes milliseconds, not ticks. Long enough for any transfer here (a 64-byte
    // PCA9685 write takes under 6 ms at 100 kHz); short, because a held line costs the 5 ms control
    // loop this long on every transfer until the bus is free again.
    static constexpr int TRANSFER_TIMEOUT_MS = 20;
    static constexpr TickType_t LOCK_TIMEOUT = pdMS_TO_TICKS(50);

    // Bounded acquisition: a caller that cannot get the bus fails its transfer instead of blocking the
    // 5 ms control loop. Recursive because begin() -> end() and recover() -> begin() re-enter.
    class Lock {
      public:
        explicit Lock(SemaphoreHandle_t mutex, TickType_t timeout = LOCK_TIMEOUT)
            : _mutex(mutex), _held(xSemaphoreTakeRecursive(mutex, timeout) == pdTRUE) {}
        ~Lock() {
            if (_held) xSemaphoreGiveRecursive(_mutex);
        }
        Lock(const Lock&) = delete;
        Lock& operator=(const Lock&) = delete;

        bool held() const { return _held; }

      private:
        SemaphoreHandle_t _mutex;
        bool _held;
    };

  public:
    static constexpr i2c_port_t CAMERA_PORT = I2C_NUM_1;

    // The bus of the servo boards and the motion sensors, the control loop's.
    static I2CBus& instance() {
        static I2CBus inst(I2C_NUM_0, true);
        return inst;
    }

    // The bus on the camera's pins, for a board whose sensors share them (board.h); on any other board the camera's
    // driver holds this port itself, and the bus stays closed. A recovery deletes the driver's bus and opens it again,
    // which the driver refuses while the camera's device is on it, so this one is never recovered.
    static I2CBus& camera() {
        static I2CBus inst(CAMERA_PORT, false);
        return inst;
    }

    esp_err_t begin(gpio_num_t sda, gpio_num_t scl, uint32_t freq = 100000) {
        Lock lock(_mutex);
        if (!lock.held()) return ESP_ERR_TIMEOUT;

        if (_initialized) {
            end();
        }

        _sda = sda;
        _scl = scl;
        _freq = freq;

        i2c_master_bus_config_t bus_cfg = {};
        bus_cfg.i2c_port = _port;
        bus_cfg.sda_io_num = sda;
        bus_cfg.scl_io_num = scl;
        bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
        bus_cfg.glitch_ignore_cnt = 7;
#if CONFIG_IDF_TARGET_ESP32P4
        bus_cfg.flags.enable_internal_pullup = false;
#else
        bus_cfg.flags.enable_internal_pullup = true;
#endif

        esp_err_t err = i2c_new_master_bus(&bus_cfg, &_bus);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "i2c_new_master_bus failed: %s", esp_err_to_name(err));
            return err;
        }

        _initialized = true;
        _recovery.opened(xPortGetCoreID());
        return ESP_OK;
    }

    // begin() unless the bus is open: for one that several tasks use and any of them may be the first to want.
    esp_err_t open(gpio_num_t sda, gpio_num_t scl, uint32_t freq) {
        Lock lock(_mutex);
        if (!lock.held()) return ESP_ERR_TIMEOUT;
        return _initialized ? ESP_OK : begin(sda, scl, freq);
    }

    void end() {
        Lock lock(_mutex);
        if (!lock.held()) return;

        if (_initialized) {
            for (Device& d : _devices) {
                if (d.handle) i2c_master_bus_rm_device(d.handle);
                d = Device {};
            }
            i2c_del_master_bus(_bus);
            _bus = NULL;
            _initialized = false;
        }
    }

    bool isInitialized() const { return _initialized; }

    esp_err_t writeReg(uint8_t addr, uint8_t reg, const uint8_t* data, size_t len) {
        // Bounded stack buffer (no VLA); 64 covers the largest write (PCA9685).
        if (len > 64) return ESP_ERR_INVALID_SIZE;

        uint8_t buf[65];
        buf[0] = reg;
        if (len > 0 && data != nullptr) {
            memcpy(buf + 1, data, len);
        }
        return transfer(addr, [&](i2c_master_dev_handle_t dev) {
            return i2c_master_transmit(dev, buf, len + 1, TRANSFER_TIMEOUT_MS);
        });
    }

    esp_err_t readReg(uint8_t addr, uint8_t reg, uint8_t* data, size_t len) {
        return transfer(addr, [&](i2c_master_dev_handle_t dev) {
            return i2c_master_transmit_receive(dev, &reg, 1, data, len, TRANSFER_TIMEOUT_MS);
        });
    }

    // Runs `transfers` with no other task's in between; false when the bus could not be had.
    template <typename Transfers>
    bool together(Transfers&& transfers) {
        Lock lock(_mutex);
        if (!lock.held()) return false;
        transfers();
        return true;
    }

    // For a device with 16-bit register addresses and long blocks, which it takes in pieces of at most this: about 6 ms
    // each at 400 kHz, so that a caller who rests between two lets the others on this bus in. The lock is not fair.
    static constexpr size_t LONGEST_PIECE = 256;

    esp_err_t writeReg16(uint8_t addr, uint16_t reg, const uint8_t* data, size_t len) {
        if (len > LONGEST_PIECE) return ESP_ERR_INVALID_SIZE;
        const uint8_t start[2] = {uint8_t(reg >> 8), uint8_t(reg)};
        i2c_master_transmit_multi_buffer_info_t parts[2] = {{start, sizeof(start)}, {data, len}};
        return transfer(addr, [&](i2c_master_dev_handle_t dev) {
            return i2c_master_multi_buffer_transmit(dev, parts, 2, TRANSFER_TIMEOUT_MS);
        });
    }

    esp_err_t readReg16(uint8_t addr, uint16_t reg, uint8_t* data, size_t len) {
        if (len > LONGEST_PIECE) return ESP_ERR_INVALID_SIZE;
        const uint8_t start[2] = {uint8_t(reg >> 8), uint8_t(reg)};
        return transfer(addr, [&](i2c_master_dev_handle_t dev) {
            return i2c_master_transmit_receive(dev, start, sizeof(start), data, len, TRANSFER_TIMEOUT_MS);
        });
    }

    bool probe(uint8_t addr) {
        Lock lock(_mutex);
        if (!lock.held()) return false;
        if (!_initialized) return false;

        return i2c_master_probe(_bus, addr, TRANSFER_TIMEOUT_MS) == ESP_OK;
    }

    // A scan's probe (peripherals/i2c_scan.h), on the control task: it takes the bus without waiting, so a sweep never
    // waits on another task, and it tells a bus it could not have, or one that is down or failed the probe, from an
    // empty address. A probe the driver times out costs the tick 20 ms, the driver's own SCL-stretch limit for a probe.
    i2c_health::Probe tryProbe(uint8_t addr) {
        Lock lock(_mutex, 0);
        if (!lock.held()) return i2c_health::Probe::BUSY;
        if (!_initialized) return i2c_health::Probe::FAULT;
        const esp_err_t err = i2c_master_probe(_bus, addr, TRANSFER_TIMEOUT_MS);
        if (err == ESP_OK) return i2c_health::Probe::PRESENT;
        return err == ESP_ERR_NOT_FOUND ? i2c_health::Probe::ABSENT : i2c_health::Probe::FAULT;
    }

    static constexpr size_t MAX_DEVICES = 8;

    // Copies the failed transfers of every device the bus has transferred with since boot, in address
    // order, and returns how many; none when the bus stays busy past the lock timeout.
    size_t errors(i2c_health::DeviceErrors* out, size_t capacity) {
        Lock lock(_mutex);
        if (!lock.held()) return 0;
        const size_t n = _errors.size() < capacity ? _errors.size() : capacity;
        for (size_t i = 0; i < n; i++) out[i] = _errors[i];
        return n;
    }

    // Times since boot the bus clocked free a device that held SDA low.
    uint32_t recoveries() {
        Lock lock(_mutex);
        return lock.held() ? _recovery.count() : 0;
    }

  private:
    I2CBus(i2c_port_t port, bool recovers)
        : _mutex(xSemaphoreCreateRecursiveMutex()), _port(port), _recovers(recovers) {}
    ~I2CBus() {
        end();
        vSemaphoreDelete(_mutex);
    }
    I2CBus(const I2CBus&) = delete;
    I2CBus& operator=(const I2CBus&) = delete;

    SemaphoreHandle_t _mutex;
    const i2c_port_t _port;
    const bool _recovers;
    gpio_num_t _sda = GPIO_NUM_NC;
    gpio_num_t _scl = GPIO_NUM_NC;
    uint32_t _freq = 100000;
    bool _initialized = false;

    i2c_master_bus_handle_t _bus = NULL;

    // One handle per address, added on first use and kept until the bus closes: re-adding a device on
    // every address switch cost several heap allocations per 5 ms control tick.
    struct Device {
        uint8_t addr = 0xFF;
        i2c_master_dev_handle_t handle = NULL;
    };
    Device _devices[MAX_DEVICES];
    size_t _nextEviction = 0;
    // Kept apart from the device handles, which a restart of the bus drops: the counts are since boot.
    i2c_health::ErrorTable<MAX_DEVICES> _errors;
    i2c_health::RecoveryLimiter _recovery;

    template <typename Run>
    esp_err_t transfer(uint8_t addr, Run&& run) {
        Lock lock(_mutex);
        if (!lock.held()) return ESP_ERR_TIMEOUT;
        if (!_initialized) return ESP_ERR_INVALID_STATE;

        i2c_master_dev_handle_t dev = NULL;
        esp_err_t err = ensureDevice(addr, dev);
        if (err != ESP_OK) return err;
        _errors.track(addr);
        const int64_t start = esp_timer_get_time();
        err = run(dev);
        if (err != ESP_OK) afterFailure(addr, err, esp_timer_get_time() - start);
        return err;
    }

    // Called with the lock held.
    void afterFailure(uint8_t addr, esp_err_t err, int64_t elapsedUs) {
        const bool sdaLow = gpio_get_level(_sda) == 0;
        const bool sclLow = gpio_get_level(_scl) == 0;
        _errors.count(addr, i2c_health::classify(err == ESP_ERR_TIMEOUT, elapsedUs, TRANSFER_TIMEOUT_MS,
                                                 portTICK_PERIOD_MS, sdaLow, sclLow));
        if (_recovers && _recovery.due(sdaLow, sclLow, esp_timer_get_time(), xPortGetCoreID())) recover();
    }

    struct BusPins {
        gpio_num_t sdaPin;
        gpio_num_t sclPin;
        void sda(bool high) { gpio_set_level(sdaPin, high); }
        void scl(bool high) { gpio_set_level(sclPin, high); }
        bool sdaLow() const { return gpio_get_level(sdaPin) == 0; }
        void halfPeriod() { esp_rom_delay_us(5); } // 100 kHz, the usual rate for a bus clear
    };

    /**
     * Clocks a device that holds SDA low free on the pins. The driver's own bus clear does not reach it on
     * the ESP32-S3: it starts the hardware's nine SCL pulses and resets the whole peripheral straight after.
     * Called with the lock held; end() and begin() re-enter it.
     */
    void recover() {
        const gpio_num_t sda = _sda, scl = _scl;
        const uint32_t freq = _freq;
        end();
        BusPins pins {sda, scl};
        pins.sda(true);
        pins.scl(true);
        gpio_set_direction(sda, GPIO_MODE_INPUT_OUTPUT_OD);
        gpio_set_direction(scl, GPIO_MODE_INPUT_OUTPUT_OD);
        const int pulses = i2c_health::clockOut(pins);
        ESP_LOGW(TAG, "SDA was held low; clocked the bus free with %d pulse(s)", pulses);
        if (begin(sda, scl, freq) != ESP_OK) ESP_LOGE(TAG, "The bus did not start again after a recovery");
    }

    esp_err_t ensureDevice(uint8_t addr, i2c_master_dev_handle_t& out) {
        Device* slot = nullptr;
        for (Device& d : _devices) {
            if (d.handle && d.addr == addr) {
                out = d.handle;
                return ESP_OK;
            }
            if (!d.handle && !slot) slot = &d;
        }
        if (!slot) {
            // More distinct addresses than slots (e.g. a user-driven sweep); recycle one in turn.
            slot = &_devices[_nextEviction];
            _nextEviction = (_nextEviction + 1) % MAX_DEVICES;
            i2c_master_bus_rm_device(slot->handle);
            *slot = Device {};
        }
        i2c_device_config_t dev_cfg = {};
        dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        dev_cfg.device_address = addr;
        dev_cfg.scl_speed_hz = _freq;
        esp_err_t err = i2c_master_bus_add_device(_bus, &dev_cfg, &slot->handle);
        if (err != ESP_OK) {
            slot->handle = NULL;
            return err;
        }
        slot->addr = addr;
        out = slot->handle;
        return ESP_OK;
    }
};
