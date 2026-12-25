#pragma once

#include <mapping/ground_look.h>
extern "C" {
#include <vl53l5cx_api.h>
}
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>

/**
 * The VL53L5CX through ST's driver (firmware/vendor/vl53l5cx): 8 x 8 zones, 15 looks a second. It is a slow talker: a
 * start loads 84 KB into the sensor, which takes over 2 s.
 *
 * `Bus` has read(reg, data, size) and write(reg, data, size), which take at most LONGEST_PIECE bytes and say whether it
 * went well, and wait(ms). After each piece of a longer block the bus is left alone for a moment, so that its other
 * users get a turn.
 */
template <typename Bus>
class Vl53l5cx {
  public:
    static constexpr uint32_t LONGEST_PIECE = 256;
    static constexpr int64_t PERIOD_US = 1000000 / 15;

    enum class Reading : uint8_t { NOTHING, LOOK, BUS_ERROR };

    explicit Vl53l5cx(Bus &bus) : _bus(bus) {
        _device.platform = {
            .address = VL53L5CX_DEFAULT_I2C_ADDRESS, .link = this, .read = read, .write = write, .wait = wait};
    }

    /** Loads the sensor's program and starts its looks. Blocks for some 3 s, or less when the sensor does not answer.
     */
    bool start() {
        _failed = false;
        uint8_t alive = 0;
        return vl53l5cx_is_alive(&_device, &alive) == VL53L5CX_STATUS_OK && alive &&
               vl53l5cx_init(&_device) == VL53L5CX_STATUS_OK &&
               // The most looks a second depend on the zones, so those come first.
               vl53l5cx_set_resolution(&_device, VL53L5CX_RESOLUTION_8X8) == VL53L5CX_STATUS_OK &&
               vl53l5cx_set_ranging_frequency_hz(&_device, 15) == VL53L5CX_STATUS_OK &&
               vl53l5cx_set_ranging_mode(&_device, VL53L5CX_RANGING_MODE_CONTINUOUS) == VL53L5CX_STATUS_OK &&
               vl53l5cx_start_ranging(&_device) == VL53L5CX_STATUS_OK;
    }

    void stop() {
        _failed = false;
        vl53l5cx_stop_ranging(&_device);
    }

    /** The newest look, if there is a new one; its time is the caller's to set. */
    Reading poll(mapping::GroundLook &look) {
        _failed = false;
        uint8_t ready = 0;
        if (vl53l5cx_check_data_ready(&_device, &ready) != VL53L5CX_STATUS_OK) return Reading::BUS_ERROR;
        if (!ready) return Reading::NOTHING;
        if (vl53l5cx_get_ranging_data(&_device, &_results) != VL53L5CX_STATUS_OK) return Reading::BUS_ERROR;
        for (size_t zone = 0; zone < mapping::GroundLook::ZONES; zone++) {
            look.depthMm[zone] = static_cast<uint16_t>(_results.distance_mm[zone]);
            look.status[zone] = _results.target_status[zone];
        }
        return Reading::LOOK;
    }

  private:
    static_assert(mapping::GroundLook::ZONES == VL53L5CX_RESOLUTION_8X8);

    // ST's driver goes on after a failed transfer and waits up to 2 s for each answer. After the first failure nothing
    // more is sent and nothing waited for, until the next call from outside.
    static uint8_t read(void *link, uint16_t reg, uint8_t *data, uint32_t size) {
        // ST's driver takes the lengths in a frame at their word, also of one that did not arrive.
        std::memset(data, 0, size);
        return static_cast<Vl53l5cx *>(link)->inPieces(
            size, [&](Bus &bus, uint32_t from, uint32_t count) { return bus.read(reg + from, data + from, count); });
    }

    static uint8_t write(void *link, uint16_t reg, const uint8_t *data, uint32_t size) {
        return static_cast<Vl53l5cx *>(link)->inPieces(
            size, [&](Bus &bus, uint32_t from, uint32_t count) { return bus.write(reg + from, data + from, count); });
    }

    static void wait(void *link, uint32_t ms) {
        auto *self = static_cast<Vl53l5cx *>(link);
        if (!self->_failed) self->_bus.wait(ms);
    }

    template <typename Transfer>
    uint8_t inPieces(uint32_t size, Transfer transfer) {
        for (uint32_t from = 0; from < size && !_failed; from += LONGEST_PIECE) {
            _failed = !transfer(_bus, from, std::min(size - from, LONGEST_PIECE));
            if (size > LONGEST_PIECE) _bus.wait(1);
        }
        return _failed ? VL53L5CX_STATUS_ERROR : VL53L5CX_STATUS_OK;
    }

    Bus &_bus;
    bool _failed = false;
    VL53L5CX_Configuration _device {};
    VL53L5CX_ResultsData _results {};
};
