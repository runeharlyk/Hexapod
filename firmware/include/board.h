#pragma once

#include <cstdint>

// What the wiring of a board fixes: pins, I2C addresses, the servos' channels and the parts that are fitted. The build
// environment picks the board by name (`-D HEXAPOD_BOARD=FREENOVE_S3_CAM`); the host builds take the default.
namespace board {

struct I2cPins {
    int sda;
    int scl;
};

struct CameraPins {
    int xclk;
    int vsync;
    int href;
    int pclk;
    int data[8]; // D0 to D7, which the sensor calls Y2 to Y9
};

// The supplies a board can switch and the battery it can watch; pins of -1 on a board that does neither.
struct PowerPins {
    int servoSupply = -1;      // high: the servos' 6 V
    int servoOutputsOff = -1;  // high: every PCA9685 output low, whatever the chips are told
    int fiveVolt = -1;         // high: the 5 V of the status LED and the lidar
    int batterySense = -1;     // on ADC1, a third of the battery's voltage
    int usbSense = -1;         // on ADC1, half the voltage of the USB port's CC line, which tells its current
    uint8_t charger = 0;       // BQ25887 address, on the camera's bus
    int overloadAlarm = -1;    // low while a side's servos draw too much, both current sensors' open drains
    uint8_t rightCurrents = 0; // INA3221 addresses, on the servos' bus: one channel a leg
    uint8_t leftCurrents = 0;

    constexpr bool fitted() const { return servoSupply >= 0; }
};

// The motion sensor on the servos' bus, mounted with its X to the right and its Y forward.
enum class Imu { MPU6050, LSM6DSV16X };

struct Board {
    const char* target; // the release image the app's update page installs, and the board an image names
    // Whether an update may name no board, as the images from before they named one do (ota_image.h).
    bool takesUnnamedImages = false;
    I2cPins servoBus;         // the servo boards and the motion sensors; the defaults of the peripheral settings
    uint8_t rightServoBoard;  // PCA9685 address, servos 0-8: legs 0-2
    uint8_t leftServoBoard;   // PCA9685 address, servos 9-17: legs 3-5
    uint8_t servoChannel[18]; // each servo's channel on its side's PCA9685, in servo order
    // Where in the PCA9685's 4096 counts of 20 ms each servo's pulse begins, in servo order.
    uint16_t pulseStart[18] = {};
    uint8_t channelsPerTransfer; // of a servo board's write, which takes 90 us a channel at 400 kHz
    Imu imu;
    bool hmc5883;
    int statusLed; // WS2812
    I2cPins cameraBus;
    bool cameraSharesBus; // other parts are on the camera's bus, so I2CBus::camera() opens it rather than its driver
    CameraPins camera;
    int lidarData;        // the pin the lidar's data comes in on
    int lidarMountingDeg; // the body angle its arrow points to, 90 for forward
    PowerPins power;
    bool newLegs;      // the new robot's (leg_design.h)
    const char* robot; // the name a servo calibration made on it carries; none on the first robot
    int tofEnable;     // the enable pin (LPn) of a VL53L5CX on the camera's bus that looks at the ground; -1 for none
};

// The Freenove ESP32-S3 WROOM CAM (the camera is wired as on the ESP32-S3-EYE) with two PCA9685 modules, an MPU6050 and
// an HMC5883L.
// clang-format off
inline constexpr Board FREENOVE_S3_CAM = {
    .target = "esp32-wroom-camera",
    .takesUnnamedImages = true,
    .servoBus = {.sda = 47, .scl = 21},
    .rightServoBoard = 0x41,
    .leftServoBoard = 0x40,
    .servoChannel = {8, 9, 10,  2, 3, 4,  5, 6, 7,
                     8, 9, 10,  2, 3, 4,  5, 6, 7},
    .channelsPerTransfer = 16,
    .imu = Imu::MPU6050,
    .hmc5883 = true,
    .statusLed = 48,
    .cameraBus = {.sda = 4, .scl = 5},
    .cameraSharesBus = false,
    .camera = {.xclk = 15, .vsync = 6, .href = 7, .pclk = 13, .data = {11, 9, 8, 10, 12, 18, 17, 16}},
    .lidarData = 14,
    .lidarMountingDeg = 90,
    .newLegs = false,
    .robot = "",
    .tofEnable = -1,
};

// The same with a VL53L5CX module wired to it, to try the sensor out.
inline constexpr Board FREENOVE_S3_CAM_TOF = [] {
    Board b = FREENOVE_S3_CAM;
    b.cameraSharesBus = true;
    b.tofEnable = 41;
    return b;
}();

// PROPOSAL, no board exists: the values of the main board's circuit as drawn on 2026-12-24. Its compass is another
// chip, whose driver is not written.
inline constexpr Board MAIN_BOARD = {
    .target = "main-board",
    .servoBus = {.sda = 47, .scl = 21},
    .rightServoBoard = 0x41,
    .leftServoBoard = 0x40,
    .servoChannel = {0, 1, 2,  3, 4, 5,  6, 7, 8,
                     0, 1, 2,  3, 4, 5,  6, 7, 8},
    // A side's tibias, then its thighs, then its hips, 2.15 ms apart, so that nine servos do not start on their new
    // targets at once. The two chips' clocks drift apart, so the sides cannot be kept from coinciding.
    .pulseStart = {2640, 1320, 0,  3080, 1760, 440,  3520, 2200, 880,
                   2640, 1320, 0,  3080, 1760, 440,  3520, 2200, 880},
    // No transfer on this bus may take longer than 0.3 ms, or the overload alarm's proofs come too late
    // (power/overload_guard.h).
    .channelsPerTransfer = 2,
    .imu = Imu::LSM6DSV16X,
    .hmc5883 = false,
    .statusLed = 48,
    .cameraBus = {.sda = 4, .scl = 5},
    .cameraSharesBus = true,
    .camera = {.xclk = 15, .vsync = 6, .href = 7, .pclk = 13, .data = {11, 9, 8, 10, 12, 18, 17, 16}},
    .lidarData = 38,
    .lidarMountingDeg = 90,
    .power = {.servoSupply = 14, .servoOutputsOff = 42, .fiveVolt = 46, .batterySense = 1, .usbSense = 2, .charger = 0x6B,
              .overloadAlarm = 3, .rightCurrents = 0x42, .leftCurrents = 0x43},
    .newLegs = true,
    .robot = "main-board",
    .tofEnable = 40,
};
// clang-format on

#ifndef HEXAPOD_BOARD
#define HEXAPOD_BOARD FREENOVE_S3_CAM
#endif

inline constexpr const Board& BOARD = HEXAPOD_BOARD;

} // namespace board
