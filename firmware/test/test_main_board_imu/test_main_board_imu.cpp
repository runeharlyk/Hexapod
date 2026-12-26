// The main board's IMU as Peripherals sets it up: a stored calibration holds for the chip it was made on alone.

#define HEXAPOD_BOARD MAIN_BOARD
#define USE_MPU6050 1

#include <unity.h>

#include <cmath>
#include <cstring>
#include "../../include/peripherals/peripherals.h"

namespace FileSystem {
bool mkdirRecursive(const char *) { return false; }
bool replaceFile(const char *, const char *) { return false; }
} // namespace FileSystem

namespace {

constexpr float TILTED = 0.2f; // rad, of what the accelerometer read when it was calibrated

// Lies level and still, with three rotations in the FIFO at each read.
void connectChip() {
    I2CBus &bus = I2CBus::instance();
    bus.reset();
    auto &chip = bus.registers[0x6B];
    chip = {};
    chip[0x0F] = 0x70;
    chip[0x1B] = 3;
    chip[0x78] = 0x13 << 3;
}

ImuCalibration calibration() {
    ImuCalibration c = ImuCalibration_defaults();
    c.accel_offsets_count = c.gyro_offsets_count = 3;
    c.accel_offsets[0] = lroundf(sinf(TILTED) * LSM6DSV16XDriver::SCALE.accelLsbPerG);
    c.accel_offsets[2] = lroundf((cosf(TILTED) - 1) * LSM6DSV16XDriver::SCALE.accelLsbPerG);
    return c;
}

// The largest tilt the robot reads, lying level, after a start with `stored`.
float tiltAfterAStartWith(const ImuCalibration &stored) {
    connectChip();
    ImuCalibrationBus::publish(stored);
    Peripherals peripherals;
    peripherals.begin();
    TEST_ASSERT_TRUE(peripherals.imuActive());
    for (int i = 0; i < 50; ++i) peripherals.readIMU();
    return std::max(fabsf(peripherals.angleX()), fabsf(peripherals.angleY()));
}

} // namespace

void setUp() {}
void tearDown() {}

void test_a_calibration_from_the_first_robot_is_left_alone() {
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, tiltAfterAStartWith(calibration()));
}

void test_a_calibration_of_this_chip_is_applied_and_names_it() {
    connectChip();
    I2CBus::instance().registers[0x6B][0x2D] = 0x10; // 1 g up, 0x1000 counts of 0.244 mg
    Peripherals peripherals;
    peripherals.begin();
    ImuCalibration made = ImuCalibration_defaults();
    TEST_ASSERT_TRUE(peripherals.calibrateIMU(made) == imu_calibration::Check::OK);
    TEST_ASSERT_EQUAL_STRING("LSM6DSV16X", made.chip);

    ImuCalibration stored = calibration();
    strcpy(stored.chip, made.chip);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, TILTED, tiltAfterAStartWith(stored));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_a_calibration_from_the_first_robot_is_left_alone);
    RUN_TEST(test_a_calibration_of_this_chip_is_applied_and_names_it);
    return UNITY_END();
}
