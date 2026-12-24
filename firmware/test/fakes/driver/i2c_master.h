#pragma once

// Host stand-in for ESP-IDF's I2C master driver (driver/i2c_master.h), with the rules I2CBus has to keep: one bus per
// port, and a bus is not deleted while a device is on it, whoever added the device. A transfer fails while a line of
// its bus is held low.

#include <cstddef>
#include <cstdint>
#include <vector>
#include <driver/gpio.h>

using esp_err_t = int;
constexpr esp_err_t ESP_OK = 0;
constexpr esp_err_t ESP_ERR_INVALID_STATE = 0x103;
constexpr esp_err_t ESP_ERR_INVALID_SIZE = 0x104;
constexpr esp_err_t ESP_ERR_NOT_FOUND = 0x105;
constexpr esp_err_t ESP_ERR_TIMEOUT = 0x107;
inline const char* esp_err_to_name(esp_err_t) { return "error"; }

#define portTICK_PERIOD_MS 1
inline int xPortGetCoreID() { return 1; }

enum i2c_port_t : int { I2C_NUM_0, I2C_NUM_1 };
enum { I2C_CLK_SRC_DEFAULT, I2C_ADDR_BIT_LEN_7 };

struct i2c_master_bus_config_t {
    int i2c_port, sda_io_num, scl_io_num, clk_source, glitch_ignore_cnt;
    struct {
        bool enable_internal_pullup;
    } flags;
};

struct i2c_device_config_t {
    int dev_addr_length, device_address;
    uint32_t scl_speed_hz;
};

struct FakeI2cPort {
    bool open = false;
    int sda = -1, scl = -1;
    int devices = 0;
    int opened = 0; // times since the last reset
    int transfers = 0;
    std::vector<uint8_t> sent; // by the last transfer
};
struct FakeI2cDevice {
    FakeI2cPort* port;
};
using i2c_master_bus_handle_t = FakeI2cPort*;
using i2c_master_dev_handle_t = FakeI2cDevice*;

namespace fake_i2c {
inline FakeI2cPort ports[2];
}

inline esp_err_t i2c_new_master_bus(const i2c_master_bus_config_t* config, i2c_master_bus_handle_t* bus) {
    FakeI2cPort& port = fake_i2c::ports[config->i2c_port];
    if (port.open) return ESP_ERR_INVALID_STATE;
    port.open = true;
    port.opened++;
    port.sda = config->sda_io_num;
    port.scl = config->scl_io_num;
    *bus = &port;
    return ESP_OK;
}

inline esp_err_t i2c_del_master_bus(i2c_master_bus_handle_t bus) {
    if (bus->devices) return ESP_ERR_INVALID_STATE;
    bus->open = false;
    return ESP_OK;
}

inline esp_err_t i2c_master_bus_add_device(i2c_master_bus_handle_t bus, const i2c_device_config_t*,
                                           i2c_master_dev_handle_t* device) {
    bus->devices++;
    *device = new FakeI2cDevice {bus};
    return ESP_OK;
}

inline esp_err_t i2c_master_bus_rm_device(i2c_master_dev_handle_t device) {
    device->port->devices--;
    delete device;
    return ESP_OK;
}

inline esp_err_t fakeTransfer(FakeI2cPort* port) {
    if (!port->open) return ESP_ERR_INVALID_STATE;
    port->transfers++;
    const bool held = fake_gpio::heldLow.count(port->sda) || fake_gpio::heldLow.count(port->scl);
    return held ? ESP_ERR_INVALID_STATE : ESP_OK;
}

struct i2c_master_transmit_multi_buffer_info_t {
    const uint8_t* write_buffer;
    size_t buffer_size;
};

inline esp_err_t i2c_master_transmit(i2c_master_dev_handle_t device, const uint8_t* data, size_t size, int) {
    device->port->sent.assign(data, data + size);
    return fakeTransfer(device->port);
}
inline esp_err_t i2c_master_multi_buffer_transmit(i2c_master_dev_handle_t device,
                                                  i2c_master_transmit_multi_buffer_info_t* parts, size_t count, int) {
    device->port->sent.clear();
    for (size_t i = 0; i < count; i++)
        device->port->sent.insert(device->port->sent.end(), parts[i].write_buffer,
                                  parts[i].write_buffer + parts[i].buffer_size);
    return fakeTransfer(device->port);
}
inline esp_err_t i2c_master_transmit_receive(i2c_master_dev_handle_t device, const uint8_t* data, size_t size, uint8_t*,
                                             size_t, int) {
    device->port->sent.assign(data, data + size);
    return fakeTransfer(device->port);
}
inline esp_err_t i2c_master_probe(i2c_master_bus_handle_t bus, uint16_t, int) { return fakeTransfer(bus); }
