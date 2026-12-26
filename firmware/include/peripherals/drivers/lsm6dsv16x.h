#pragma once

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <optional>
#include <peripherals/i2c_bus.h>
#include <peripherals/imu_angles.h>
#include <peripherals/imu_calibration.h>

/**
 * ST's LSM6DSV16X, whose own fusion (SFLP) turns the accelerometer and the gyro into a rotation vector and hands it out
 * through the FIFO alone. It learns the gyro's bias whenever the chip lies still. Registers and formats: DS13510 rev 3
 * and AN5763 rev 4.
 *
 * No transfer takes more than 8 data bytes, 0.25 ms at 400 kHz: on the main board a longer one would hold up the
 * overload alarm's readings (power/overload_guard.h).
 */
class LSM6DSV16XDriver {
  public:
    static constexpr const char* NAME = "LSM6DSV16X";
    static constexpr uint8_t DEFAULT_ADDR = 0x6B;
    // +-1000 deg/s and +-8 g: in MuJoCo the sprint, the roughest gait, turns the body at up to 300 deg/s and shakes it
    // with 4 g.
    static constexpr imu_calibration::Scale SCALE = {1000.0f / 35.0f, 1000.0f / 0.244f};

    LSM6DSV16XDriver(uint8_t addr = DEFAULT_ADDR) : _addr(addr) {}

    bool begin() {
        _initialized = false;
        if (!I2CBus::instance().probe(_addr)) return false;
        // The reset comes first because a restart of the ESP32 may have left another register bank open.
        if (!write(FUNC_CFG_ACCESS, POWER_ON_RESET)) return false;
        vTaskDelay(pdMS_TO_TICKS(RESET_MS));
        uint8_t id = 0;
        if (!read(WHO_AM_I, &id, 1) || id != ID) return false;

        if (!write(CTRL6, GYRO_1000_DPS) || !write(CTRL8, ACCEL_8_G) || !write(CTRL1, ODR_120_HZ) ||
            !write(CTRL2, ODR_120_HZ))
            return false;
        vTaskDelay(pdMS_TO_TICKS(GYRO_ON_MS));
        if (!startFusion() || !write(FIFO_CTRL4, FIFO_CONTINUOUS)) return false;

        _unsettled = SETTLING_PACKETS;
        _last.reset();
        _packets = 0;
        _initialized = true;
        return true;
    }

    // Returns whether a fresh rotation vector was read, so callers do not republish a stale orientation.
    bool update() {
        // Without the rate the rotations wait in the FIFO, since the last one may point the other way by now.
        // The rate of the next read says nothing of the turn before it, so after a failed one the heading starts again
        // from the chip's own w: in the same frame, so no FIFO reset to the odometry.
        if (!_initialized) return false;
        if (!readTemperatureAndGyro()) {
            _last.reset();
            return false;
        }
        const std::optional<Rotation> newest = drain();
        if (!newest || _unsettled > 0) return false;
        const Quaternion q = levelled(carried(*newest));
        const float wxyz[4] = {q.w, q.x, q.y, q.z};
        imu_angles::gravity(_gravity, wxyz);
        imu_angles::rollPitchYaw(_rpy, wxyz, _gravity);
        return true;
    }

    // Raw counts for the calibration's stillness and level check; `gyro` takes `count` samples 10 ms apart, about the
    // chip's own rate, and `accel` the mean of as many. calibrate() makes their means the offsets.
    bool sampleRaw(int16_t (*gyro)[3], size_t count, int16_t accel[3]) {
        float gyroSum[3] = {}, accelSum[3] = {};
        for (size_t s = 0; s < count; ++s) {
            int16_t a[3];
            if (!readTriple(OUTX_L_G, gyro[s]) || !readTriple(OUTX_L_A, a)) return false;
            for (int i = 0; i < 3; ++i) {
                gyroSum[i] += gyro[s][i];
                accelSum[i] += a[i];
            }
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        for (int i = 0; i < 3; ++i) {
            _sampledGyro[i] = (int16_t)lroundf(gyroSum[i] / count);
            accel[i] = _sampledAccel[i] = (int16_t)lroundf(accelSum[i] / count);
        }
        _sampledAccel[2] -= (int16_t)lroundf(SCALE.accelLsbPerG);
        return true;
    }

    bool calibrate() {
        if (!_initialized) return false;
        writeOffsets(_sampledAccel, _sampledGyro);
        return true;
    }

    bool readOffsets(int16_t accel[3], int16_t gyro[3]) const {
        memcpy(accel, _accelOffset, sizeof(_accelOffset));
        memcpy(gyro, _gyroOffset, sizeof(_gyroOffset));
        return true;
    }

    // Kept here and not in the chip: whether its fusion sees its offset registers is not documented.
    void writeOffsets(const int16_t accel[3], const int16_t gyro[3]) {
        memcpy(_accelOffset, accel, sizeof(_accelOffset));
        memcpy(_gyroOffset, gyro, sizeof(_gyroOffset));
        ++_fifoResets;
    }

    void getGyro(float out[3]) const { memcpy(out, _gyro, sizeof(_gyro)); }

    // The world's up in the body frame, a unit vector.
    void getGravity(float out[3]) const { memcpy(out, _gravity, sizeof(_gravity)); }

    float getRoll() const { return _rpy[0]; }
    float getPitch() const { return _rpy[1]; }
    float getYaw() const { return _rpy[2]; }
    // How often the FIFO was emptied unread or the offsets changed: a yaw after it does not continue the one before.
    uint32_t fifoResets() const { return _fifoResets; }
    float getTemperature() const { return _temp; }

  private:
    struct Quaternion {
        float w, x, y, z;
    };

    // The FIFO carries x, y and z as half-precision numbers, and w is what completes them to a unit quaternion. How the
    // chip rounds is not documented, so each may be a step off, which leaves w between two bounds.
    struct Rotation {
        Quaternion q;
        float least, most;
    };

    static constexpr uint8_t FUNC_CFG_ACCESS = 0x01;
    static constexpr uint8_t FIFO_CTRL4 = 0x0A;
    static constexpr uint8_t WHO_AM_I = 0x0F;
    static constexpr uint8_t CTRL1 = 0x10; // accelerometer
    static constexpr uint8_t CTRL2 = 0x11; // gyro
    static constexpr uint8_t CTRL6 = 0x15;
    static constexpr uint8_t CTRL8 = 0x17;
    static constexpr uint8_t FIFO_STATUS1 = 0x1B;
    static constexpr uint8_t OUT_TEMP_L = 0x20; // the gyro's six bytes follow
    static constexpr uint8_t OUTX_L_G = 0x22;
    static constexpr uint8_t OUTX_L_A = 0x28;
    static constexpr uint8_t FIFO_DATA_OUT_TAG = 0x78;
    // In the bank of the embedded functions.
    static constexpr uint8_t EMB_FUNC_EN_A = 0x04;
    static constexpr uint8_t EMB_FUNC_FIFO_EN_A = 0x44;
    static constexpr uint8_t SFLP_ODR = 0x5E;

    static constexpr uint8_t ID = 0x70;
    static constexpr uint8_t POWER_ON_RESET = 0x04;
    static constexpr uint8_t EMBEDDED_BANK = 0x80;
    static constexpr uint8_t MAIN_BANK = 0x00;
    static constexpr uint8_t GYRO_1000_DPS = 0x03;
    static constexpr uint8_t ACCEL_8_G = 0x02;
    static constexpr uint8_t ODR_120_HZ = 0x06;
    static constexpr uint8_t FUSION_120_HZ = 0x5B;
    static constexpr uint8_t GAME_ROTATION = 0x02;
    static constexpr uint8_t FIFO_BYPASS = 0x00;
    static constexpr uint8_t FIFO_CONTINUOUS = 0x06;
    static constexpr uint8_t TAG_GAME_ROTATION = 0x13;

    static constexpr int RESET_MS = 35;   // 30 in AN5763, section 5.7
    static constexpr int GYRO_ON_MS = 80; // 70 in AN5763, table 23
    // 1 s: the fusion takes 0.7 s to find the attitude and 0.8 s the gyro's bias (DS13510, table 1).
    static constexpr int SETTLING_PACKETS = 120;
    static constexpr float PACKET_S = 1.0f / 120;
    static constexpr int BIAS_READS = 400; // 10 s
    // Between the bounds of w, up to some 150 degrees from the heading at the start: nearer half a turn the chip's
    // rotation moves in steps that would pass for bias.
    static constexpr float WELL_KNOWN = 0.004f;
    // rad/s, 5 deg/s: in a faster turn the gyro's error of scale would pass for bias.
    static constexpr float HARDLY_TURNING = 0.087f;
    static constexpr size_t WORD_SIZE = 7;
    // Three collect between two reads 25 ms apart.
    static constexpr uint16_t MAX_WORDS = 8;

    bool write(uint8_t reg, uint8_t value) { return I2CBus::instance().writeReg(_addr, reg, &value, 1) == ESP_OK; }

    bool read(uint8_t reg, uint8_t* data, size_t len) {
        return I2CBus::instance().readReg(_addr, reg, data, len) == ESP_OK;
    }

    static int16_t littleEndian(const uint8_t* b) { return (int16_t)(b[0] | b[1] << 8); }

    bool readTriple(uint8_t reg, int16_t out[3]) {
        uint8_t b[6];
        if (!read(reg, b, sizeof(b))) return false;
        for (int i = 0; i < 3; ++i) out[i] = littleEndian(b + 2 * i);
        return true;
    }

    bool startFusion() {
        const bool started = write(FUNC_CFG_ACCESS, EMBEDDED_BANK) && write(SFLP_ODR, FUSION_120_HZ) &&
                             write(EMB_FUNC_FIFO_EN_A, GAME_ROTATION) && write(EMB_FUNC_EN_A, GAME_ROTATION);
        return write(FUNC_CFG_ACCESS, MAIN_BANK) && started;
    }

    static float radPerS(int counts) { return counts / SCALE.gyroLsbPerDegS * (float)M_PI / 180.0f; }

    bool readTemperatureAndGyro() {
        uint8_t b[8];
        if (!read(OUT_TEMP_L, b, sizeof(b))) return false;
        _temp = littleEndian(b) / 256.0f + 25.0f;
        for (int i = 0; i < 3; ++i) {
            const int16_t raw = littleEndian(b + 2 + 2 * i);
            _rate[i] = radPerS(raw);
            _gyro[i] = radPerS(raw - _gyroOffset[i]);
        }
        return true;
    }

    // The newest rotation vector in the FIFO, which it empties a word a transfer; nothing when a transfer fails.
    std::optional<Rotation> drain() {
        uint8_t status[2];
        if (!read(FIFO_STATUS1, status, sizeof(status))) {
            _last.reset();
            return std::nullopt;
        }
        const uint16_t words = status[0] | (status[1] & 0x01) << 8;
        if (words > MAX_WORDS) {
            resetFifo();
            return std::nullopt;
        }
        std::optional<Rotation> newest;
        for (uint16_t i = 0; i < words; ++i) {
            uint8_t word[WORD_SIZE];
            if (!read(FIFO_DATA_OUT_TAG, word, sizeof(word))) {
                _last.reset();
                return std::nullopt;
            }
            if (word[0] >> 3 != TAG_GAME_ROTATION) continue;
            newest = rotation(word + 1);
            ++_packets;
            if (_unsettled > 0) --_unsettled;
        }
        return newest;
    }

    void resetFifo() {
        write(FIFO_CTRL4, FIFO_BYPASS);
        write(FIFO_CTRL4, FIFO_CONTINUOUS);
        _last.reset();
        ++_fifoResets;
    }

    static float halfToFloat(uint16_t half) {
        const int exponent = half >> 10 & 0x1F;
        const int fraction = half & 0x3FF;
        const float magnitude = exponent == 0 ? ldexpf(fraction, -24) : ldexpf(fraction + 1024, exponent - 25);
        return half & 0x8000 ? -magnitude : magnitude;
    }

    static Rotation rotation(const uint8_t* b) {
        float v[3], squares = 0, least = 0, most = 0;
        for (int i = 0; i < 3; ++i) {
            const uint16_t half = littleEndian(b + 2 * i), magnitude = half & 0x7FFF;
            v[i] = halfToFloat(half);
            const float above = halfToFloat(magnitude + 1), below = magnitude ? halfToFloat(magnitude - 1) : 0.0f;
            squares += v[i] * v[i];
            least += below * below;
            most += above * above;
        }
        const auto completes = [](float sum) { return sqrtf(std::max(0.0f, 1.0f - sum)); };
        return {unit({completes(squares), v[0], v[1], v[2]}), completes(most), completes(least)};
    }

    static Quaternion unit(const Quaternion& q) {
        const float norm = sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
        return {q.w / norm, q.x / norm, q.y / norm, q.z / norm};
    }

    // Near half a turn from the heading at the start w is almost 0 and its bounds lie up to 4 degrees apart. The gyro
    // carries the last w on between them, less its bias, which is learned away from there while the robot hardly turns.
    Quaternion carried(const Rotation& chip) {
        const float dt = _packets * PACKET_S;
        _packets = 0;
        const Quaternion& now = chip.q;
        float w = now.w;
        if (_last) {
            const Quaternion& was = _last->q;
            // The chip keeps w positive, so past half a turn all signs change.
            const float sign = was.w * now.w + was.x * now.x + was.y * now.y + was.z * now.z < 0 ? -1.0f : 1.0f;
            const float fastest = std::max({fabsf(_rate[0]), fabsf(_rate[1]), fabsf(_rate[2])});
            if (fastest < HARDLY_TURNING && chip.most - chip.least < WELL_KNOWN) learnBias(was, now, sign, dt);
            const float along =
                now.x * (_rate[0] - _bias[0]) + now.y * (_rate[1] - _bias[1]) + now.z * (_rate[2] - _bias[2]);
            w = std::clamp(sign * _w - along * dt / 2, chip.least, chip.most);
        }
        _last = chip;
        _w = w;
        return unit({w, now.x, now.y, now.z});
    }

    // From the turn between two rotations in the body's axes, against what the gyro measured of it.
    void learnBias(const Quaternion& was, const Quaternion& now, float sign, float dt) {
        const float turn[3] = {was.w * now.x - was.x * now.w - was.y * now.z + was.z * now.y,
                               was.w * now.y + was.x * now.z - was.y * now.w - was.z * now.x,
                               was.w * now.z - was.x * now.y + was.y * now.x - was.z * now.w};
        _biasReads = std::min(_biasReads + 1, BIAS_READS);
        for (int i = 0; i < 3; ++i) _bias[i] += (_rate[i] - 2 * sign * turn[i] / dt - _bias[i]) / _biasReads;
    }

    // Takes out the shortest turn that brings what the accelerometer read on the level to straight up, which holds its
    // own offset and the tilt it is mounted with.
    Quaternion levelled(const Quaternion& q) const {
        const float x = _accelOffset[0], y = _accelOffset[1], z = _accelOffset[2] + SCALE.accelLsbPerG;
        const float upright = sqrtf(x * x + y * y + z * z) + z;
        const float norm = sqrtf(upright * upright + x * x + y * y);
        const float w = upright / norm, cx = -y / norm, cy = x / norm;
        return {q.w * w - q.x * cx - q.y * cy, q.w * cx + q.x * w - q.z * cy, q.w * cy + q.y * w + q.z * cx,
                q.z * w + q.x * cy - q.y * cx};
    }

    uint8_t _addr;
    bool _initialized = false;
    int _unsettled = 0;
    int16_t _accelOffset[3] = {};
    int16_t _gyroOffset[3] = {};
    int16_t _sampledAccel[3] = {};
    int16_t _sampledGyro[3] = {};
    float _gravity[3] = {0.0f, 0.0f, 1.0f};
    float _gyro[3] = {};
    std::optional<Rotation> _last;
    float _w = 1.0f;
    int _packets = 0;    // since the last rotation reported
    float _rate[3] = {}; // the gyro's, no offset taken out
    float _bias[3] = {};
    int _biasReads = 0;
    float _rpy[3] = {};
    float _temp = 0;
    std::atomic<uint32_t> _fifoResets {0}; // the calibration counts from an adapter task
};
