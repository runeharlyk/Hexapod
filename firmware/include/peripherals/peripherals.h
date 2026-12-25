#pragma once

#include <esp_log.h>
#include <platform_shared/message.pb.h>
#include <algorithm>
#include <atomic>
#include <cstring>
#include <type_traits>

#include <board.h>
#include <feature_flags.h>
#include <message_types.h>
#include <peripherals/i2c_bus.h>
#include <peripherals_settings_service.h>
#include <imu_calibration_service.h>
#include <peripherals/imu_calibration.h>

#if FT_ENABLED(USE_MPU6050)
#include <peripherals/drivers/lsm6dsv16x.h>
#include <peripherals/drivers/mpu6050.h>
#endif

#if FT_ENABLED(USE_MAG)
#include <peripherals/drivers/hmc5883.h>
#endif

class Peripherals {
  public:
    void begin() {
        if (!I2CBus::instance().isInitialized()) {
            PeripheralSettings cfg = PeripheralSettings_defaults();
            PeripheralSettingsBus::peek(cfg); // stored config if the service published first
            ESP_LOGI(TAG, "I2C bus sda=%d scl=%d %d Hz", (int)cfg.sda, (int)cfg.scl, (int)cfg.frequency);
            I2CBus::instance().begin(static_cast<gpio_num_t>(cfg.sda), static_cast<gpio_num_t>(cfg.scl),
                                     (uint32_t)cfg.frequency);
        }
#if FT_ENABLED(USE_MPU6050)
        _imuReady = _imu.begin();
        if (!_imuReady)
            ESP_LOGW(TAG, "%s init failed", ImuDriver::NAME);
        else
            ESP_LOGI(TAG, "%s ready", ImuDriver::NAME);
        ImuCalibration calibration;
        const bool stored = ImuCalibrationBus::peek(calibration) && calibration.accel_offsets_count == 3;
        if (stored && !imu_calibration::madeOn(calibration.chip, ImuDriver::NAME)) {
            ESP_LOGW(TAG, "the stored calibration is another IMU's: calibrate this %s", ImuDriver::NAME);
        } else if (stored && _imuReady) {
            const int16_t accel[3] = {(int16_t)calibration.accel_offsets[0], (int16_t)calibration.accel_offsets[1],
                                      (int16_t)calibration.accel_offsets[2]};
            const int16_t gyro[3] = {(int16_t)calibration.gyro_offsets[0], (int16_t)calibration.gyro_offsets[1],
                                     (int16_t)calibration.gyro_offsets[2]};
            _imu.writeOffsets(accel, gyro);
            ESP_LOGI(TAG, "%s calibration applied", ImuDriver::NAME);
        }
#endif
#if FT_ENABLED(USE_MAG)
        _magReady = board::BOARD.hmc5883 && _mag.begin();
        if (!_magReady)
            ESP_LOGW(TAG, "HMC5883 init failed");
        else
            ESP_LOGI(TAG, "HMC5883 ready");
#endif
    }

    bool readIMU() {
#if FT_ENABLED(USE_MPU6050)
        if (!_imuReady || _calibrating) return false;
        return _imu.update();
#else
        return false;
#endif
    }

    float angleX() {
#if FT_ENABLED(USE_MPU6050)
        return _imu.getRoll();
#else
        return 0.0f;
#endif
    }

    float angleZ() {
#if FT_ENABLED(USE_MPU6050)
        return _imu.getYaw();
#else
        return 0.0f;
#endif
    }

    // How often the IMU's FIFO was reset: angleZ after a reset does not continue angleZ before it.
    uint32_t imuFifoResets() const {
#if FT_ENABLED(USE_MPU6050)
        return _imu.fifoResets();
#else
        return 0;
#endif
    }

    // Gravity unit vector in body frame, DMP convention (world-UP). The learned policy wants
    // world-DOWN, so its runner negates.
    void gravityBody(float out[3]) {
#if FT_ENABLED(USE_MPU6050)
        _imu.getGravity(out);
#else
        out[0] = out[1] = 0.0f;
        out[2] = 1.0f;
#endif
    }

    void gyroRad(float out[3]) {
#if FT_ENABLED(USE_MPU6050)
        _imu.getGyro(out);
#else
        out[0] = out[1] = out[2] = 0.0f;
#endif
    }

    float angleY() {
#if FT_ENABLED(USE_MPU6050)
        return _imu.getPitch();
#else
        return 0.0f;
#endif
    }

    bool readMagnetometer() {
#if FT_ENABLED(USE_MAG)
        if (!_magReady) return false;
        // Read from the stored settings each time so a new offset applies without a restart.
        PeripheralSettings cfg;
        if (PeripheralSettingsBus::peek(cfg)) _mag.setOffset({cfg.mag_offset_x, cfg.mag_offset_y, cfg.mag_offset_z});
        return _mag.update();
#else
        return false;
#endif
    }

    // Runs for the second or two the driver takes, on a task on core 1 that the request waits for
    // (request_handlers.cpp, calibrateImuOnCore1); the control loop skips its IMU reads meanwhile. The caller
    // checks that the robot rests.
    imu_calibration::Check calibrateIMU(ImuCalibration &result) {
#if FT_ENABLED(USE_MPU6050)
        static int16_t gyro[100][3];
        int16_t accel[3];
        if (!_imuReady || _calibrating.exchange(true)) return imu_calibration::Check::MOVING;
        imu_calibration::Check check = imu_calibration::Check::MOVING;
        if (_imu.sampleRaw(gyro, 100, accel)) check = imu_calibration::check(gyro, 100, accel, ImuDriver::SCALE);
        int16_t accelOffsets[3], gyroOffsets[3];
        if (check == imu_calibration::Check::OK && _imu.calibrate() && _imu.readOffsets(accelOffsets, gyroOffsets)) {
            result = ImuCalibration_defaults();
            result.accel_offsets_count = result.gyro_offsets_count = 3;
            strncpy(result.chip, ImuDriver::NAME, sizeof(result.chip) - 1);
            for (int i = 0; i < 3; ++i) {
                result.accel_offsets[i] = accelOffsets[i];
                result.gyro_offsets[i] = gyroOffsets[i];
            }
        }
        _calibrating = false;
        return check;
#else
        return imu_calibration::Check::MOVING;
#endif
    }

    bool imuActive() const {
#if FT_ENABLED(USE_MPU6050)
        return _imuReady;
#else
        return false;
#endif
    }

    bool magActive() const {
#if FT_ENABLED(USE_MAG)
        return _magReady;
#else
        return false;
#endif
    }

    // Compass heading in degrees, 0 = magnetic north + declination. 0 when absent.
    float heading() const {
#if FT_ENABLED(USE_MAG)
        return _magReady ? _mag.getHeading() : 0.0f;
#else
        return 0.0f;
#endif
    }

    // The IMU's half of a telemetry tick, as the motion sees it.
    void fillTelemetry(socket_message_TickSample &tick) {
#if FT_ENABLED(USE_MAG)
        if (_magReady) std::copy_n(_mag.raw(), 3, tick.mag);
#endif
        tick.rpy[0] = angleX();
        tick.rpy[1] = angleY();
        tick.rpy[2] = angleZ();
        gyroRad(tick.gyro);
        gravityBody(tick.gravity);
    }

    IMUAnglesMsg getIMUAngles() {
        IMUAnglesMsg msg;
#if FT_ENABLED(USE_MPU6050)
        msg.rpy[0] = _imu.getRoll();
        msg.rpy[1] = _imu.getPitch();
        msg.rpy[2] = _imu.getYaw();
        msg.temperature = _imu.getTemperature();
        msg.success = _imuReady;
#endif
#if FT_ENABLED(USE_MAG)
        msg.heading = heading();
#endif
        return msg;
    }

  private:
    static constexpr const char *TAG = "Peripherals";
#if FT_ENABLED(USE_MPU6050)
    using ImuDriver = std::conditional_t<board::BOARD.imu == board::Imu::LSM6DSV16X, LSM6DSV16XDriver, MPU6050Driver>;
    ImuDriver _imu;
    bool _imuReady {false};
    std::atomic<bool> _calibrating {false};
#endif
#if FT_ENABLED(USE_MAG)
    HMC5883Driver _mag;
    bool _magReady {false};
#endif
};
