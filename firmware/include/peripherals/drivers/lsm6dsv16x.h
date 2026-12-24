#pragma once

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
 * through the FIFO alone. It learns the gyro's bias whenever the chip lies still. Registers and formats: DS13510 rev 4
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
        _initialized = true;
        return true;
    }

    // Returns whether a fresh rotation vector was read, so callers do not republish a stale orientation.
    bool update() {
        if (!_initialized) return false;
        readTemperatureAndGyro();
        const std::optional<Quaternion> newest = drain();
        if (!newest || _unsettled > 0) return false;
        const Quaternion q = levelled(*newest);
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

    void readTemperatureAndGyro() {
        uint8_t b[8];
        if (!read(OUT_TEMP_L, b, sizeof(b))) return;
        _temp = littleEndian(b) / 256.0f + 25.0f;
        for (int i = 0; i < 3; ++i) {
            const float dps = (littleEndian(b + 2 + 2 * i) - _gyroOffset[i]) / SCALE.gyroLsbPerDegS;
            _gyro[i] = dps * (float)M_PI / 180.0f;
        }
    }

    // The newest rotation vector in the FIFO, which it empties a word a transfer; nothing when a transfer fails.
    std::optional<Quaternion> drain() {
        uint8_t status[2];
        if (!read(FIFO_STATUS1, status, sizeof(status))) return std::nullopt;
        const uint16_t words = status[0] | (status[1] & 0x01) << 8;
        if (words > MAX_WORDS) {
            resetFifo();
            return std::nullopt;
        }
        std::optional<Quaternion> newest;
        for (uint16_t i = 0; i < words; ++i) {
            uint8_t word[WORD_SIZE];
            if (!read(FIFO_DATA_OUT_TAG, word, sizeof(word))) return std::nullopt;
            if (word[0] >> 3 != TAG_GAME_ROTATION) continue;
            newest = quaternion(word + 1);
            if (_unsettled > 0) --_unsettled;
        }
        return newest;
    }

    void resetFifo() {
        write(FIFO_CTRL4, FIFO_BYPASS);
        write(FIFO_CTRL4, FIFO_CONTINUOUS);
        ++_fifoResets;
    }

    static float halfToFloat(uint16_t half) {
        const int exponent = half >> 10 & 0x1F;
        const int fraction = half & 0x3FF;
        const float magnitude = exponent == 0 ? ldexpf(fraction, -24) : ldexpf(fraction + 1024, exponent - 25);
        return half & 0x8000 ? -magnitude : magnitude;
    }

    // The FIFO carries x, y and z; w is what completes them to a unit quaternion.
    static Quaternion quaternion(const uint8_t* b) {
        Quaternion q {0.0f, halfToFloat(littleEndian(b)), halfToFloat(littleEndian(b + 2)),
                      halfToFloat(littleEndian(b + 4))};
        const float squares = q.x * q.x + q.y * q.y + q.z * q.z;
        if (squares > 1.0f) {
            const float norm = sqrtf(squares);
            return {0.0f, q.x / norm, q.y / norm, q.z / norm};
        }
        q.w = sqrtf(1.0f - squares);
        return q;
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
    float _rpy[3] = {};
    float _temp = 0;
    std::atomic<uint32_t> _fifoResets {0}; // the calibration counts from an adapter task
};
