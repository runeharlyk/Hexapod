// Host tests of the two I2C buses (peripherals/i2c_bus.h) on a stand-in for the IDF's driver: each on its own port and
// pins, one's failures apart from the other's, and a held SDA clocked free on the control loop's bus while the bus the
// camera shares is left open. The include path puts the register fake first, so the robot's own bus is included by its
// path.

#include <unity.h>

#include "../../include/peripherals/i2c_bus.h"

namespace {

constexpr auto SERVO_SDA = static_cast<gpio_num_t>(47), SERVO_SCL = static_cast<gpio_num_t>(21);
constexpr auto CAMERA_SDA = static_cast<gpio_num_t>(4), CAMERA_SCL = static_cast<gpio_num_t>(5);

FakeI2cPort& servoPort() { return fake_i2c::ports[I2C_NUM_0]; }
FakeI2cPort& cameraPort() { return fake_i2c::ports[I2C_NUM_1]; }

esp_err_t write(I2CBus& bus, uint8_t address) {
    const uint8_t value = 0;
    return bus.writeReg(address, 0, &value, 1);
}

uint32_t timeouts(I2CBus& bus, uint8_t address) {
    i2c_health::DeviceErrors devices[I2CBus::MAX_DEVICES];
    const size_t count = bus.errors(devices, I2CBus::MAX_DEVICES);
    for (size_t i = 0; i < count; i++)
        if (devices[i].address == address) return devices[i].timeouts;
    return 0;
}

} // namespace

void setUp() {
    fake_gpio::heldLow.clear();
    I2CBus::instance().begin(SERVO_SDA, SERVO_SCL, 400000);
    I2CBus::camera().begin(CAMERA_SDA, CAMERA_SCL, 400000);
    servoPort().opened = servoPort().transfers = cameraPort().opened = cameraPort().transfers = 0;
}

void tearDown() {
    I2CBus::instance().end();
    I2CBus::camera().end();
}

void test_the_two_buses_are_open_at_once_on_their_own_pins() {
    TEST_ASSERT_TRUE(servoPort().open);
    TEST_ASSERT_TRUE(cameraPort().open);
    TEST_ASSERT_EQUAL_INT(SERVO_SDA, servoPort().sda);
    TEST_ASSERT_EQUAL_INT(CAMERA_SDA, cameraPort().sda);
    TEST_ASSERT_EQUAL(ESP_OK, write(I2CBus::instance(), 0x40));
    TEST_ASSERT_EQUAL_INT(1, servoPort().transfers);
    TEST_ASSERT_EQUAL_INT(0, cameraPort().transfers);
    TEST_ASSERT_EQUAL(ESP_OK, write(I2CBus::camera(), 0x29));
    TEST_ASSERT_EQUAL_INT(1, servoPort().transfers);
}

void test_a_held_line_on_one_bus_leaves_the_other_working() {
    fake_gpio::heldLow = {CAMERA_SDA};
    TEST_ASSERT_NOT_EQUAL(ESP_OK, write(I2CBus::camera(), 0x29));
    TEST_ASSERT_EQUAL(ESP_OK, write(I2CBus::instance(), 0x40));
    TEST_ASSERT_EQUAL_UINT32(1, timeouts(I2CBus::camera(), 0x29));
    TEST_ASSERT_EQUAL_UINT32(0, timeouts(I2CBus::instance(), 0x40));
}

void test_a_held_sda_restarts_the_control_loops_bus() {
    fake_gpio::heldLow = {SERVO_SDA};
    TEST_ASSERT_NOT_EQUAL(ESP_OK, write(I2CBus::instance(), 0x40));
    TEST_ASSERT_EQUAL_INT(1, servoPort().opened);
    TEST_ASSERT_EQUAL_UINT32(1, I2CBus::instance().recoveries());
    fake_gpio::heldLow.clear();
    TEST_ASSERT_EQUAL(ESP_OK, write(I2CBus::instance(), 0x40));
}

// The camera's driver keeps a device of its own on the bus, so a restart could neither delete the bus nor open it
// again: every sensor on it would be lost for good, where a bus left open works again once the line is free.
void test_a_held_sda_leaves_the_cameras_bus_open() {
    i2c_master_dev_handle_t camera;
    i2c_master_bus_add_device(&cameraPort(), nullptr, &camera);
    fake_gpio::heldLow = {CAMERA_SDA};
    TEST_ASSERT_NOT_EQUAL(ESP_OK, write(I2CBus::camera(), 0x29));
    fake_gpio::heldLow.clear();
    TEST_ASSERT_EQUAL(ESP_OK, write(I2CBus::camera(), 0x29));
    TEST_ASSERT_EQUAL_INT(0, cameraPort().opened);
    TEST_ASSERT_EQUAL_UINT32(0, I2CBus::camera().recoveries());
    i2c_master_bus_rm_device(camera);
}

void test_a_16_bit_register_goes_out_high_byte_first_in_one_transfer() {
    I2CBus& bus = I2CBus::camera();
    std::vector<uint8_t> data(I2CBus::LONGEST_PIECE + 1, 0xAB);
    TEST_ASSERT_EQUAL(ESP_OK, bus.writeReg16(0x29, 0x2C34, data.data(), 3));
    TEST_ASSERT_TRUE(cameraPort().sent == (std::vector<uint8_t> {0x2C, 0x34, 0xAB, 0xAB, 0xAB}));
    TEST_ASSERT_EQUAL(ESP_OK, bus.readReg16(0x29, 0x5440, data.data(), 12));
    TEST_ASSERT_TRUE(cameraPort().sent == (std::vector<uint8_t> {0x54, 0x40}));
    TEST_ASSERT_EQUAL_INT(2, cameraPort().transfers);
    // Longer ones would hold the bus past the driver's timeout.
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_SIZE, bus.writeReg16(0x29, 0, data.data(), data.size()));
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_SIZE, bus.readReg16(0x29, 0, data.data(), data.size()));
    TEST_ASSERT_EQUAL_INT(2, cameraPort().transfers);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_the_two_buses_are_open_at_once_on_their_own_pins);
    RUN_TEST(test_a_held_line_on_one_bus_leaves_the_other_working);
    RUN_TEST(test_a_held_sda_restarts_the_control_loops_bus);
    RUN_TEST(test_a_held_sda_leaves_the_cameras_bus_open);
    RUN_TEST(test_a_16_bit_register_goes_out_high_byte_first_in_one_transfer);
    return UNITY_END();
}
