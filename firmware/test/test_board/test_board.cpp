// Host tests of the board descriptions (board.h): what no wiring allows, a pin given to two things or to one the
// module or the flash holds, two servos on one channel, two chips on one address. Both descriptions are held to it, the
// one shipped and the proposal; the pins of the one shipped, which are the robot's wiring, are pinned here as well.

#include <unity.h>

#include <algorithm>
#include <string>
#include <vector>
#include <board.h>

namespace {

using board::Board;

std::vector<int> pinsOf(const Board& b) {
    std::vector<int> pins = {b.lidarData,     b.servoBus.sda, b.servoBus.scl, b.statusLed,   b.cameraBus.sda,
                             b.cameraBus.scl, b.camera.xclk,  b.camera.vsync, b.camera.href, b.camera.pclk};
    pins.insert(pins.end(), std::begin(b.camera.data), std::end(b.camera.data));
    for (const int pin : {b.power.servoSupply, b.power.servoOutputsOff, b.power.fiveVolt, b.power.batterySense,
                          b.power.usbSense, b.power.overloadAlarm})
        if (pin >= 0) pins.push_back(pin);
    if (b.tofEnable != -1) pins.push_back(b.tofEnable);
    return pins;
}

void check(const Board& b) {
    std::vector<int> pins = pinsOf(b);
    for (const int pin : pins) {
        // 19 and 20 are USB, 22 to 25 do not exist, 26 to 32 are the flash, 33 to 37 the octal PSRAM, 43 and 44 the
        // console.
        const bool usable =
            (pin >= 0 && pin <= 18) || pin == 21 || (pin >= 38 && pin <= 42) || (pin >= 45 && pin <= 48);
        TEST_ASSERT_TRUE_MESSAGE(usable, std::to_string(pin).c_str());
    }
    std::sort(pins.begin(), pins.end());
    TEST_ASSERT_TRUE_MESSAGE(std::adjacent_find(pins.begin(), pins.end()) == pins.end(), "a pin is used twice");
    std::vector<int> addresses = {b.rightServoBoard, b.leftServoBoard};
    if (b.power.fitted()) addresses.insert(addresses.end(), {b.power.rightCurrents, b.power.leftCurrents});
    std::sort(addresses.begin(), addresses.end());
    TEST_ASSERT_TRUE_MESSAGE(std::adjacent_find(addresses.begin(), addresses.end()) == addresses.end(),
                             "two chips on the servos' bus share an address");
    TEST_ASSERT_TRUE_MESSAGE(b.tofEnable == -1 || b.cameraSharesBus, "the ground sensor's bus is the camera driver's");
    for (int side = 0; side < 2; side++) {
        std::vector<int> channels(b.servoChannel + 9 * side, b.servoChannel + 9 * side + 9);
        std::sort(channels.begin(), channels.end());
        TEST_ASSERT_TRUE_MESSAGE(std::adjacent_find(channels.begin(), channels.end()) == channels.end(),
                                 "two servos of a side share a channel");
        TEST_ASSERT_LESS_THAN(16, channels.back());
    }
}

} // namespace

void setUp() {}
void tearDown() {}

void test_the_shipped_board_is_possible() { check(board::FREENOVE_S3_CAM); }

void test_the_proposed_board_is_possible() { check(board::MAIN_BOARD); }

void test_the_board_with_a_ground_sensor_to_try_is_possible() { check(board::FREENOVE_S3_CAM_TOF); }

void test_the_shipped_board_is_the_robots_wiring() {
    TEST_ASSERT_EQUAL_PTR(&board::FREENOVE_S3_CAM, &board::BOARD);
    const std::vector<int> wired = {14, 47, 21, 48, 4, 5, 15, 6, 7, 13, 11, 9, 8, 10, 12, 18, 17, 16};
    TEST_ASSERT_TRUE(pinsOf(board::BOARD) == wired);
    TEST_ASSERT_EQUAL(-1, board::BOARD.tofEnable);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_the_shipped_board_is_possible);
    RUN_TEST(test_the_proposed_board_is_possible);
    RUN_TEST(test_the_board_with_a_ground_sensor_to_try_is_possible);
    RUN_TEST(test_the_shipped_board_is_the_robots_wiring);
    return UNITY_END();
}
