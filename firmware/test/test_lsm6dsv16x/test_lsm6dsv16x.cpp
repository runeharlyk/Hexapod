// Host tests of the LSM6DSV16X driver against a chip with two register banks and a FIFO, as DS13510 describes them.
// That the real chip's rotation vector turns the body into the world, as assumed here, only the chip can show.

#include <unity.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <deque>
#include <imu_frame.h>
#include <peripherals/drivers/lsm6dsv16x.h>

namespace {

constexpr uint8_t ADDR = 0x6B;
constexpr float DEG = (float)M_PI / 180.0f;
constexpr int SETTLING_PACKETS = 120;
constexpr uint8_t GAME_ROTATION = 0x13;
constexpr uint8_t GYRO_BIAS = 0x16;

using Word = std::array<uint8_t, 7>;

struct Chip {
    std::array<uint8_t, 256> main {};
    std::array<uint8_t, 256> embedded {};
    std::deque<Word> fifo;
    size_t longestTransfer = 0;
    int failWordRead = -1; // counts down to the word whose read fails
    int failRateReads = 0;
    int failCountReads = 0;
    int resets = 0;

    void powerOn() {
        main = {};
        embedded = {};
        fifo.clear();
        main[0x0F] = 0x70;
        embedded[0x5E] = 0x5B;
    }
    bool embeddedOpen() const { return main[0x01] & 0x80; }
} chip;

void put16(uint8_t *at, int value) {
    at[0] = value & 0xFF;
    at[1] = value >> 8 & 0xFF;
}

enum class Rounding { NEAREST, DOWN };

uint16_t half(double value, Rounding rounding = Rounding::NEAREST) {
    if (value == 0.0) return 0;
    const auto whole = [&](double v) { return rounding == Rounding::NEAREST ? (int)lround(v) : (int)v; };
    int exponent;
    const double fraction = frexp(fabs(value), &exponent); // in [0.5, 1)
    const int bits =
        exponent < -13 ? whole(ldexp(fabs(value), 24)) : ((exponent + 14) << 10) + whole(ldexp(fraction, 11)) - 1024;
    return (value < 0 ? 0x8000 : 0) | bits;
}

Word word(uint8_t tag, uint16_t x, uint16_t y, uint16_t z) {
    static uint8_t slot = 0;
    Word w {};
    w[0] = tag << 3 | (slot++ & 3) << 1;
    put16(&w[1], x);
    put16(&w[3], y);
    put16(&w[5], z);
    return w;
}

// A turn by `degrees` about a body axis, from level.
Word turned(int axis, float degrees) {
    float v[3] = {};
    v[axis] = sinf(degrees * DEG / 2);
    return word(GAME_ROTATION, half(v[0]), half(v[1]), half(v[2]));
}

void connect() {
    I2CBus &bus = I2CBus::instance();
    bus.reset();
    chip = Chip {};
    chip.powerOn();
    bus.registers[ADDR] = {};
    bus.writeOverride = [](uint8_t, uint8_t reg, const uint8_t *data, size_t len) -> std::optional<esp_err_t> {
        chip.longestTransfer = std::max(chip.longestTransfer, len);
        if (reg == 0x01) {
            if (data[0] & 0x04) {
                chip.powerOn();
                ++chip.resets;
            } else {
                chip.main[0x01] = data[0];
            }
            return ESP_OK;
        }
        std::copy_n(data, len, (chip.embeddedOpen() ? chip.embedded : chip.main).begin() + reg);
        if (reg == 0x0A && !chip.embeddedOpen() && (data[0] & 7) == 0) chip.fifo.clear();
        return ESP_OK;
    };
    bus.readOverride = [](uint8_t, uint8_t reg, uint8_t *data, size_t len) -> std::optional<esp_err_t> {
        chip.longestTransfer = std::max(chip.longestTransfer, len);
        if (chip.embeddedOpen()) {
            std::copy_n(chip.embedded.begin() + reg, len, data);
            return ESP_OK;
        }
        if (reg == 0x1B) {
            if (chip.failCountReads > 0) {
                --chip.failCountReads;
                return ESP_FAIL;
            }
            put16(data, chip.fifo.size());
            data[1] |= 0x80; // the watermark flag beside the count's ninth bit
            return ESP_OK;
        }
        if (reg == 0x78) {
            if (chip.failWordRead >= 0 && chip.failWordRead-- == 0) return ESP_FAIL;
            const Word w = chip.fifo.empty() ? Word {} : chip.fifo.front();
            if (!chip.fifo.empty()) chip.fifo.pop_front();
            std::copy_n(w.begin(), len, data);
            return ESP_OK;
        }
        if (reg == 0x20 && chip.failRateReads > 0) {
            --chip.failRateReads;
            return ESP_FAIL;
        }
        std::copy_n(chip.main.begin() + reg, len, data);
        return ESP_OK;
    };
}

void start(LSM6DSV16XDriver &imu) {
    connect();
    TEST_ASSERT_TRUE(imu.begin());
}

void settle(LSM6DSV16XDriver &imu) {
    for (int i = 0; i < SETTLING_PACKETS; ++i) {
        chip.fifo.push_back(turned(0, 0));
        imu.update();
    }
}

void setAccel(float x, float y, float z) {
    put16(&chip.main[0x28], lroundf(x * 1000 / 0.244f));
    put16(&chip.main[0x2A], lroundf(y * 1000 / 0.244f));
    put16(&chip.main[0x2C], lroundf(z * 1000 / 0.244f));
}

void setGyro(float x, float y, float z) {
    put16(&chip.main[0x22], lroundf(x * 1000 / 35));
    put16(&chip.main[0x24], lroundf(y * 1000 / 35));
    put16(&chip.main[0x26], lroundf(z * 1000 / 35));
}

imu_calibration::Check calibrate(LSM6DSV16XDriver &imu) {
    static int16_t gyro[100][3];
    int16_t accel[3];
    TEST_ASSERT_TRUE(imu.sampleRaw(gyro, 100, accel));
    const auto check = imu_calibration::check(gyro, 100, accel, LSM6DSV16XDriver::SCALE);
    if (check == imu_calibration::Check::OK) TEST_ASSERT_TRUE(imu.calibrate());
    return check;
}

} // namespace

void setUp() {}
void tearDown() {}

void test_the_start_leaves_the_fusion_running_into_the_fifo() {
    LSM6DSV16XDriver imu;
    connect();
    chip.main[0x01] = 0x80; // a restart of the ESP32 left the other bank open
    TEST_ASSERT_TRUE(imu.begin());
    TEST_ASSERT_EQUAL(1, chip.resets);
    TEST_ASSERT_EQUAL_HEX8(0x00, chip.main[0x01]);
    TEST_ASSERT_EQUAL_HEX8(0x06, chip.main[0x10]);
    TEST_ASSERT_EQUAL_HEX8(0x06, chip.main[0x11]);
    TEST_ASSERT_EQUAL_HEX8(0x03, chip.main[0x15]);
    TEST_ASSERT_EQUAL_HEX8(0x02, chip.main[0x17]);
    TEST_ASSERT_EQUAL_HEX8(0x06, chip.main[0x0A]);
    TEST_ASSERT_EQUAL_HEX8(0x02, chip.embedded[0x04]);
    TEST_ASSERT_EQUAL_HEX8(0x02, chip.embedded[0x44]);
    TEST_ASSERT_EQUAL_HEX8(0x5B, chip.embedded[0x5E]);
}

void test_another_chip_at_the_address_is_refused() {
    LSM6DSV16XDriver imu;
    connect();
    I2CBus::instance().readOverride = [](uint8_t, uint8_t, uint8_t *data, size_t len) -> std::optional<esp_err_t> {
        std::fill_n(data, len, 0x68);
        return ESP_OK;
    };
    TEST_ASSERT_FALSE(imu.begin());
    TEST_ASSERT_FALSE(imu.update());
}

void test_nothing_is_fresh_until_the_fusion_has_settled() {
    LSM6DSV16XDriver imu;
    start(imu);
    for (int i = 1; i <= SETTLING_PACKETS; ++i) {
        chip.fifo.push_back(turned(0, 5));
        TEST_ASSERT_EQUAL(i == SETTLING_PACKETS, imu.update());
    }
    TEST_ASSERT_FALSE(imu.update());
}

void test_the_angles_are_the_bodys_through_the_frames_signs() {
    LSM6DSV16XDriver imu;
    start(imu);
    settle(imu);
    for (const float degrees : {-35.0f, -1.0f, 0.02f, 20.0f, 60.0f}) {
        const float expected[3][3] = {{degrees, 0, 0}, {0, degrees, 0}, {0, 0, degrees}};
        for (int axis = 0; axis < 3; ++axis) {
            chip.fifo.push_back(turned(axis, degrees));
            TEST_ASSERT_TRUE(imu.update());
            TEST_ASSERT_FLOAT_WITHIN(0.06f, expected[axis][0], imu_frame::ROLL_SIGN * imu.getRoll() / DEG);
            TEST_ASSERT_FLOAT_WITHIN(0.06f, expected[axis][1], imu_frame::PITCH_SIGN * imu.getPitch() / DEG);
            TEST_ASSERT_FLOAT_WITHIN(0.06f, expected[axis][2], imu_frame::YAW_SIGN * imu.getYaw() / DEG);
            float up[3];
            imu.getGravity(up);
            const float s = sinf(degrees * DEG), c = cosf(degrees * DEG);
            TEST_ASSERT_FLOAT_WITHIN(0.001f, axis == 1 ? -s : 0, up[0]);
            TEST_ASSERT_FLOAT_WITHIN(0.001f, axis == 0 ? s : 0, up[1]);
            TEST_ASSERT_FLOAT_WITHIN(0.001f, axis == 2 ? 1 : c, up[2]);
        }
    }
}

// Bit patterns from Python's struct module, so the reading is not checked against this file's own encoder alone.
void test_half_precision_numbers_are_read_as_ieee_754() {
    LSM6DSV16XDriver imu;
    start(imu);
    settle(imu);
    chip.fifo.push_back(word(GAME_ROTATION, 0x318F, 0, 0)); // sin 10
    TEST_ASSERT_TRUE(imu.update());
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 20.0f, imu.getRoll() / DEG);
    chip.fifo.push_back(word(GAME_ROTATION, 0xA478, 0, 0)); // -sin 1
    TEST_ASSERT_TRUE(imu.update());
    TEST_ASSERT_FLOAT_WITHIN(0.002f, -2.0f, imu.getRoll() / DEG);
    chip.fifo.push_back(word(GAME_ROTATION, 0x0032, 0, 0)); // 3e-6, a subnormal
    TEST_ASSERT_TRUE(imu.update());
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.00034f, imu.getRoll() / DEG);
    chip.fifo.push_back(word(GAME_ROTATION, 0, 0, 0x3C01)); // just over 1, by rounding
    TEST_ASSERT_TRUE(imu.update());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 180.0f, fabsf(imu.getYaw()) / DEG);
}

void test_the_newest_rotation_wins_and_other_words_are_skipped() {
    LSM6DSV16XDriver imu;
    start(imu);
    settle(imu);
    chip.fifo = {turned(0, 5), turned(0, 10), turned(0, 15), word(GYRO_BIAS, 100, 100, 100)};
    TEST_ASSERT_TRUE(imu.update());
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 15.0f, imu.getRoll() / DEG);
    TEST_ASSERT_TRUE(chip.fifo.empty());
    chip.fifo = {word(GYRO_BIAS, 100, 100, 100)};
    TEST_ASSERT_FALSE(imu.update());
}

void test_a_failed_word_leaves_the_last_attitude() {
    LSM6DSV16XDriver imu;
    start(imu);
    settle(imu);
    chip.fifo = {turned(0, 5), turned(0, 10), turned(0, 15)};
    chip.failWordRead = 1;
    TEST_ASSERT_FALSE(imu.update());
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.0f, imu.getRoll() / DEG);
    TEST_ASSERT_TRUE(imu.update());
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 15.0f, imu.getRoll() / DEG);
}

void test_a_backlog_is_dropped_and_counted() {
    LSM6DSV16XDriver imu;
    start(imu);
    settle(imu);
    const uint32_t before = imu.fifoResets();
    // Past 255 words the count's ninth bit is set.
    for (int i = 0; i < 257; ++i) chip.fifo.push_back(turned(0, 5));
    TEST_ASSERT_FALSE(imu.update());
    TEST_ASSERT_TRUE(chip.fifo.empty());
    TEST_ASSERT_EQUAL_HEX8(0x06, chip.main[0x0A]);
    TEST_ASSERT_EQUAL(before + 1, imu.fifoResets());
    chip.fifo.push_back(turned(0, 10));
    TEST_ASSERT_TRUE(imu.update());
}

void test_no_transfer_outlasts_the_overload_alarms_limit() {
    LSM6DSV16XDriver imu;
    start(imu);
    settle(imu);
    setAccel(0, 0, 1);
    calibrate(imu);
    chip.fifo = {turned(0, 5), turned(0, 10), turned(0, 15)};
    TEST_ASSERT_TRUE(imu.update());
    // 0.3 ms at 400 kHz are 120 clocks: 9 a byte, three bytes of addresses, and start, restart and stop.
    TEST_ASSERT_LESS_OR_EQUAL(120, (chip.longestTransfer + 3) * 9 + 3);
}

void test_the_rate_and_the_temperature_are_scaled() {
    LSM6DSV16XDriver imu;
    start(imu);
    setGyro(100, -250, 30);
    put16(&chip.main[0x20], -5 * 256);
    imu.update();
    float rate[3];
    imu.getGyro(rate);
    TEST_ASSERT_FLOAT_WITHIN(0.03f, 100.0f, rate[0] / DEG);
    TEST_ASSERT_FLOAT_WITHIN(0.03f, -250.0f, rate[1] / DEG);
    TEST_ASSERT_FLOAT_WITHIN(0.03f, 30.0f, rate[2] / DEG);
    TEST_ASSERT_EQUAL_FLOAT(20.0f, imu.getTemperature());
}

// A chip mounted 3 degrees nose down and 2 to the side, whose gyro is 0.8 deg/s off.
void test_a_calibration_levels_a_crooked_chip_and_survives_a_restart() {
    LSM6DSV16XDriver imu;
    start(imu);
    settle(imu);
    const float a = -3 * DEG, b = 2 * DEG;
    // The chip's attitude, a turn about x and then about its own y, and the up it feels.
    const float q[4] = {cosf(a / 2) * cosf(b / 2), sinf(a / 2) * cosf(b / 2), cosf(a / 2) * sinf(b / 2),
                        sinf(a / 2) * sinf(b / 2)};
    float up[3];
    imu_angles::gravity(up, q);
    setAccel(up[0], up[1], up[2]);
    setGyro(0.8f, -0.8f, 0.4f);
    const Word lying = word(GAME_ROTATION, half(q[1]), half(q[2]), half(q[3]));
    chip.fifo.push_back(lying);
    TEST_ASSERT_TRUE(imu.update());
    TEST_ASSERT_FLOAT_WITHIN(0.1f, -3.0f, imu.getRoll() / DEG);

    const uint32_t before = imu.fifoResets();
    TEST_ASSERT_TRUE(calibrate(imu) == imu_calibration::Check::OK);
    TEST_ASSERT_GREATER_THAN(before, imu.fifoResets());
    int16_t accel[3], gyro[3];
    TEST_ASSERT_TRUE(imu.readOffsets(accel, gyro));

    LSM6DSV16XDriver restarted;
    TEST_ASSERT_TRUE(restarted.begin());
    settle(restarted);
    restarted.writeOffsets(accel, gyro);
    setGyro(0.8f, -0.8f, 0.4f);
    for (LSM6DSV16XDriver *each : {&imu, &restarted}) {
        chip.fifo = {lying};
        TEST_ASSERT_TRUE(each->update());
        TEST_ASSERT_FLOAT_WITHIN(0.06f, 0.0f, each->getRoll() / DEG);
        TEST_ASSERT_FLOAT_WITHIN(0.06f, 0.0f, each->getPitch() / DEG);
        float rate[3];
        each->getGyro(rate);
        for (const float r : rate) TEST_ASSERT_FLOAT_WITHIN(0.04f, 0.0f, r / DEG);
    }
}

void test_a_tilted_robot_is_not_calibrated() {
    LSM6DSV16XDriver imu;
    start(imu);
    setAccel(0, 0.5f, 0.866f);
    TEST_ASSERT_TRUE(calibrate(imu) == imu_calibration::Check::TILTED);
    setAccel(0, 0.26f, 0.966f);
    TEST_ASSERT_TRUE(calibrate(imu) == imu_calibration::Check::OK);
}

// A robot that turns on a slope of `tilt` degrees to one side, in double precision, and the chip on it: three rotations
// and a rate between two reads. How a real chip rounds is not documented.
struct Turning {
    double tilt, yaw = 0.37, rate = 0; // degrees, off the grid of the turns so that none ends at exactly half a turn
    Rounding rounding = Rounding::NEAREST;
    float gyroBias = 0;

    std::array<double, 4> attitude() const {
        const double t = tilt * M_PI / 360, y = yaw * M_PI / 360;
        std::array<double, 4> q {cos(y) * cos(t), cos(y) * sin(t), sin(y) * sin(t), sin(y) * cos(t)};
        if (q[0] < 0)
            for (double &c : q) c = -c;
        return q;
    }
    double heading() const {
        const auto a = attitude();
        const float q[4] = {(float)a[0], (float)a[1], (float)a[2], (float)a[3]};
        float up[3], rpy[3];
        imu_angles::gravity(up, q);
        imu_angles::rollPitchYaw(rpy, q, up);
        return rpy[2] / DEG;
    }
    void read(LSM6DSV16XDriver &imu, double wanted) {
        turn(wanted);
        TEST_ASSERT_TRUE(imu.update());
    }
    void turn(double wanted, double most = 300.0 / 120) {
        for (int i = 0; i < 3; ++i) {
            rate += std::clamp(wanted - rate, -most, most);
            yaw += rate / 120;
            const auto q = attitude();
            chip.fifo.push_back(word(GAME_ROTATION, half(q[1], rounding), half(q[2], rounding), half(q[3], rounding)));
        }
        const double measured = rate * 1.01; // three times the data sheet's typical error of scale
        setGyro(gyroBias, measured * sin(tilt * M_PI / 180) + gyroBias, measured * cos(tilt * M_PI / 180) + gyroBias);
    }
};

float apart(double a, double b) { return fabs(remainder(a - b, 360.0)); }

// Near half a turn w is almost 0 and x, y and z, rounded, no longer tell it: alone they put the heading up to 2.5
// degrees off, and let it stand still and jump. The gyro's error of scale is what remains of a jump in a fast turn.
void test_the_heading_passes_half_a_turn_without_a_jump() {
    for (const Rounding rounding : {Rounding::NEAREST, Rounding::DOWN}) {
        for (const float tilt : {0.0f, 3.0f, -15.0f}) {
            for (const float rate : {3.0f, -3.0f, 5.0f, -5.0f, 60.0f, -60.0f}) {
                LSM6DSV16XDriver imu;
                start(imu);
                settle(imu);
                Turning robot {tilt};
                robot.rounding = rounding;
                robot.gyroBias = 1.0f;
                for (int i = 0; i < 800; ++i) robot.read(imu, 0);
                float worst = 0, jump = 0;
                double before = imu.getYaw() / DEG, trueBefore = robot.heading();
                while (fabs(robot.yaw) < 400) {
                    robot.read(imu, rate);
                    const double now = imu.getYaw() / DEG, trueNow = robot.heading();
                    worst = std::max(worst, apart(now, trueNow));
                    jump = std::max(jump, apart(now - before, trueNow - trueBefore));
                    before = now;
                    trueBefore = trueNow;
                }
                char what[96];
                snprintf(what, sizeof(what), "%s, tilt %.0f, %.0f deg/s: off by %.2f, jump %.2f",
                         rounding == Rounding::NEAREST ? "nearest" : "down", tilt, rate, worst, jump);
                TEST_ASSERT_LESS_THAN_FLOAT_MESSAGE(0.6f, worst, what);
                TEST_ASSERT_LESS_THAN_FLOAT_MESSAGE(fabsf(rate) < 10 ? 0.2f : 0.4f, jump, what);
            }
        }
    }
}

void test_a_robot_resting_near_half_a_turn_keeps_its_heading() {
    LSM6DSV16XDriver imu;
    start(imu);
    settle(imu);
    Turning robot {2};
    robot.gyroBias = 1.0f;
    for (int i = 0; i < 800; ++i) robot.read(imu, 0);
    while (robot.yaw < 178) robot.read(imu, 30);
    float worst = 0;
    for (int i = 0; i < 60 * 40; ++i) {
        robot.read(imu, 0);
        worst = std::max(worst, apart(imu.getYaw() / DEG, robot.heading()));
    }
    TEST_ASSERT_LESS_THAN_FLOAT(0.6f, worst);
}

void test_a_dropped_backlog_ends_the_carried_heading() {
    LSM6DSV16XDriver imu;
    start(imu);
    settle(imu);
    Turning robot {0};
    while (robot.yaw < 172) robot.read(imu, 30);
    for (int i = 0; i < 9; ++i) chip.fifo.push_back(turned(2, 174));
    TEST_ASSERT_FALSE(imu.update());
    chip.fifo = {turned(2, 177)};
    TEST_ASSERT_TRUE(imu.update());
    const double z = 2047.0 / 2048; // the half-precision number nearest to sin 88.5
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 2 * asin(z) / DEG, fabsf(imu.getYaw()) / DEG);
}

// How far off half a turn the chip's own w may put the heading: half a step of z just under 1 is 2^-12, and
// 2 acos(1 - 2^-12) is 2.53 degrees.
constexpr float CHIPS_OWN_DEG = 2.6f;

// The robot turns towards half a turn and back while the gyro does not answer: once, and until the FIFO overflows.
void test_a_failed_gyro_read_carries_no_heading_on() {
    for (const int failed : {1, 2, 6}) {
        LSM6DSV16XDriver imu;
        start(imu);
        settle(imu);
        Turning robot {0};
        while (robot.yaw < 178) robot.read(imu, 60);
        const float before = imu.getYaw();
        const uint32_t resets = imu.fifoResets();
        chip.failRateReads = failed;
        for (int i = 0; i < failed; ++i) {
            robot.turn(-60);
            TEST_ASSERT_FALSE(imu.update());
            TEST_ASSERT_EQUAL_FLOAT(before, imu.getYaw());
        }
        robot.turn(-60);
        const bool fresh = imu.update();
        TEST_ASSERT_EQUAL_MESSAGE(fresh, resets == imu.fifoResets(), "a heading that does not continue is counted");
        if (!fresh) continue;
        TEST_ASSERT_LESS_THAN_FLOAT(CHIPS_OWN_DEG, apart(imu.getYaw() / DEG, robot.heading()));
        while (robot.yaw > 150) robot.read(imu, -60);
        TEST_ASSERT_LESS_THAN_FLOAT(0.6f, apart(imu.getYaw() / DEG, robot.heading()));
    }
}

// The heading of a level robot by the newest rotation alone.
double headingOfTheChip(const Word &newest) {
    const double z = ldexp(1024 + ((newest[6] << 8 | newest[5]) & 0x3FF), ((newest[6] & 0x7F) >> 2) - 25);
    return -2 * asin(z) / DEG;
}

// The robot turns on through a read that fails and back just before the next one, whose rate says nothing of the turn
// before it.
void test_a_rate_is_not_carried_over_a_gap() {
    for (const char *failed : {"rate", "count", "word"}) {
        for (double from = 170; from < 177; from += 0.5) {
            LSM6DSV16XDriver imu;
            start(imu);
            settle(imu);
            Turning robot {0};
            while (robot.yaw < from) robot.read(imu, 60);
            robot.turn(60);
            if (*failed == 'r') chip.failRateReads = 1;
            if (*failed == 'c') chip.failCountReads = 1;
            if (*failed == 'w') chip.failWordRead = 2;
            TEST_ASSERT_FALSE(imu.update());
            robot.turn(-60, 120);
            const Word newest = chip.fifo.back();
            const uint32_t resets = imu.fifoResets();
            TEST_ASSERT_TRUE(imu.update());
            char what[60];
            snprintf(what, sizeof(what), "a failed %s at %.1f deg", failed, from);
            TEST_ASSERT_LESS_THAN_FLOAT_MESSAGE(0.02f, apart(fabs(imu.getYaw()) / DEG, fabs(headingOfTheChip(newest))),
                                                what);
            TEST_ASSERT_EQUAL_MESSAGE(resets, imu.fifoResets(), what);
        }
    }
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_the_start_leaves_the_fusion_running_into_the_fifo);
    RUN_TEST(test_another_chip_at_the_address_is_refused);
    RUN_TEST(test_nothing_is_fresh_until_the_fusion_has_settled);
    RUN_TEST(test_the_angles_are_the_bodys_through_the_frames_signs);
    RUN_TEST(test_half_precision_numbers_are_read_as_ieee_754);
    RUN_TEST(test_the_newest_rotation_wins_and_other_words_are_skipped);
    RUN_TEST(test_a_failed_word_leaves_the_last_attitude);
    RUN_TEST(test_a_backlog_is_dropped_and_counted);
    RUN_TEST(test_no_transfer_outlasts_the_overload_alarms_limit);
    RUN_TEST(test_the_rate_and_the_temperature_are_scaled);
    RUN_TEST(test_a_calibration_levels_a_crooked_chip_and_survives_a_restart);
    RUN_TEST(test_a_tilted_robot_is_not_calibrated);
    RUN_TEST(test_the_heading_passes_half_a_turn_without_a_jump);
    RUN_TEST(test_a_robot_resting_near_half_a_turn_keeps_its_heading);
    RUN_TEST(test_a_dropped_backlog_ends_the_carried_heading);
    RUN_TEST(test_a_failed_gyro_read_carries_no_heading_on);
    RUN_TEST(test_a_rate_is_not_carried_over_a_gap);
    return UNITY_END();
}
