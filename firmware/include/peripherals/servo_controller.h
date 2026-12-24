#ifndef ServoController_h
#define ServoController_h

#include <esp_log.h>
#include <esp_timer.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <board.h>
#include <event_bus.h>
#include <message_types.h>
#include <platform_shared/api.pb.h>
#include <platform_shared/message.pb.h>
#include <settings/servo_settings.h>
#include <peripherals/i2c_bus.h>
#include <peripherals/servo_board.h>
#include <utils/math_utils.h>
#include <kinematics.h>
#include <servo_travel.h>

#ifndef NUM_SERVO
#define NUM_SERVO 18
#endif

#ifndef FACTORY_SERVO_OSCILLATOR_FREQUENCY
#define FACTORY_SERVO_OSCILLATOR_FREQUENCY 25000000
#endif

struct ServoCfg {
    float centerPwm;
    float conversion;
    float direction;
    float centerAngle;
};

enum class SERVO_CONTROL_STATE { DEACTIVATED, PWM, ANGLE };

class ServoController {
  public:
    ServoController()
        : _left(board::BOARD.leftServoBoard, FACTORY_SERVO_OSCILLATOR_FREQUENCY, FACTORY_SERVO_PWM_FREQUENCY),
          _right(board::BOARD.rightServoBoard, FACTORY_SERVO_OSCILLATOR_FREQUENCY, FACTORY_SERVO_PWM_FREQUENCY) {
        noteCoxaTravel();
    }

    void begin() {
        if (!I2CBus::instance().isInitialized()) {
            constexpr board::I2cPins pins = board::BOARD.servoBus;
            I2CBus::instance().begin(static_cast<gpio_num_t>(pins.sda), static_cast<gpio_num_t>(pins.scl), 400000);
        }
        const int64_t now = esp_timer_get_time();
        if (!_left.begin(now)) ESP_LOGW(TAG, "servo board 0x%02X does not answer", _left.address());
        if (!_right.begin(now)) ESP_LOGW(TAG, "servo board 0x%02X does not answer", _right.address());

        _signalSub = EventBus<ServoSignalMsg>::subscribe([this](ServoSignalMsg const &m) { servoEvent(m); });
        _calibrationSub = ServoSettingsBus::subscribe([this](api_ServoSettings const &s) { applyCalibration(s); });
        api_ServoSettings pending;
        if (ServoSettingsBus::peek(pending)) applyCalibration(pending); // if the service published first
    }

    // Control task, as every call below that writes the cached pulses or the driven servos is; the servo page's switch
    // reaches it through the motion inbox. Every servo limp until it is written: the boards wake with every channel
    // off, and no pulse from before is kept for a board started again after losing power to restore. The wake is the
    // tick's write of each board, reported as one, so a board left asleep because its all-off failed shows as a failed
    // write.
    void activate() {
        if (is_active) return;
        control_state = SERVO_CONTROL_STATE::ANGLE;
        is_active = true;
        std::fill(std::begin(left_pwm), std::end(left_pwm), 0);
        std::fill(std::begin(right_pwm), std::end(right_pwm), 0);
        _driven = 0;
        _owed = nullptr;
        const int64_t now = esp_timer_get_time();
        const bool leftWasAnswering = _left.answering();
        const bool rightWasAnswering = _right.answering();
        const ServoBoard::Write left = _left.wakeup(now);
        const ServoBoard::Write right = _right.wakeup(now);
        _leftWrite = report(_left, leftWasAnswering, left);
        _rightWrite = report(_right, rightWasAnswering, right);
    }

    // A bit per servo written since the boards were activated, in servo order; the others are limp, and all are while
    // the boards sleep.
    uint32_t driven() const { return _driven; }

    // Whether both boards take what is written to them. It says nothing of the servos' own supply, which no board
    // measures.
    bool answering() const { return _left.answering() && _right.answering(); }

    void deactivate() {
        if (!is_active) return;
        is_active = false;
        _driven = 0;
        _owed = nullptr;
        control_state = SERVO_CONTROL_STATE::DEACTIVATED;
        _left.sleep();
        _right.sleep();
    }

    void servoEvent(ServoSignalMsg const &msg) {
        control_state = SERVO_CONTROL_STATE::PWM;
        pcaWrite(msg.id, msg.pwm);
    }

    // A joint angle held within its travel at this servo's calibration: a coxa within its leg's JOINT_LIMIT_DEG and
    // its pulses within the servo's safe span (and for TUNED and WALK_NN within the travel they were searched and
    // trained in), a femur's and a tibia's within JOINT_LIMIT_DEG.
    float withinTravel(int servo, float angleDeg, CoxaTravel travel = CoxaTravel::SERVO) const {
        return jointWithinTravel(angleDeg, servo, _coxaTravel[servo / 3], travel);
    }

    // The coxa angles of a leg within its JOINT_LIMIT_DEG whose pulses lie within its servo's safe span, at its own
    // calibration.
    JointTravel coxaTravelOf(int leg) const { return _coxaTravel[leg]; }

    void setAngles(float new_angles[NUM_SERVO], CoxaTravel travel) {
        control_state = SERVO_CONTROL_STATE::ANGLE;
        for (int i = 0; i < NUM_SERVO; i++) {
            // Last line of defence: a NaN or infinity from any mode keeps the servo where it was.
            if (!std::isfinite(new_angles[i])) {
                _nonFiniteSinceLog++;
                continue;
            }
            const int joint = i % 3;
            const float requested = std::fabs(new_angles[i]);
            // Peak is tracked from the PRE-clamp command on every tick, not only when clamping:
            // a run with zero clamps still needs to say how much travel was left.
            if (requested > _peakAbs[joint]) {
                _peakAbs[joint] = requested;
                _peakLeg[joint] = (uint8_t)(i / 3);
            }
            const float angle = withinTravel(i, new_angles[i], travel);
            if (angle != new_angles[i]) _clampedSinceLog[joint]++;
            target_angles[i] = angle + (joint == 2 ? 90.0f : 0.0f);
        }
        reportJointTravel();
    }

    // Commands beyond travel mean the gait is asking for motion the robot cannot make. Report per joint type (which
    // joint saturates identifies the cause, and an aggregate cannot), but not at 200 Hz. Counts are per joint command,
    // so the ceiling is 6 legs x window, not 1 per tick.
    void reportJointTravel() {
        const int64_t now = esp_timer_get_time();
        if (now - _lastClampLog < 2000000) return;
        _lastClampLog = now;
        const uint32_t total = _clampedSinceLog[0] + _clampedSinceLog[1] + _clampedSinceLog[2];
        if (_nonFiniteSinceLog) {
            ESP_LOGE(TAG, "%lu non-finite joint commands ignored", (unsigned long)_nonFiniteSinceLog);
            _nonFiniteSinceLog = 0;
        }
        if (total) {
            ESP_LOGW(TAG,
                     "joint travel exceeded: coxa %lu femur %lu tibia %lu commands clamped; "
                     "peak |cmd| coxa %.1f (leg %u) femur %.1f (leg %u) tibia %.1f (leg %u) deg",
                     (unsigned long)_clampedSinceLog[0], (unsigned long)_clampedSinceLog[1],
                     (unsigned long)_clampedSinceLog[2], _peakAbs[0], (unsigned)_peakLeg[0], _peakAbs[1],
                     (unsigned)_peakLeg[1], _peakAbs[2], (unsigned)_peakLeg[2]);
        } else {
            ESP_LOGD(TAG, "joint travel ok; peak |cmd| coxa %.1f femur %.1f/%.1f tibia %.1f/%.1f deg", _peakAbs[0],
                     _peakAbs[1], JOINT_LIMIT_DEG[0][1], _peakAbs[2], JOINT_LIMIT_DEG[0][2]);
        }
        for (int j = 0; j < 3; j++) {
            _clampedSinceLog[j] = 0;
            _peakAbs[j] = 0.0f;
        }
    }

    // Float -> uint16_t is undefined for negatives, so the pulse is clipped to the PCA9685's 0 to 4095 counts. A coxa's
    // pulse stays within the servo's safe span, which its angle's travel reaches only up to the float rounding of its
    // edge.
    static uint16_t toPwm(float angle, const ServoCfg &cfg, int joint) {
        const float pwm = (angle + cfg.centerAngle) * cfg.direction * cfg.conversion + cfg.centerPwm;
        if (joint == 0) return (uint16_t)CLIP(pwm, (float)SERVO_SAFE_PULSE_MIN, (float)SERVO_SAFE_PULSE_MAX);
        return (uint16_t)CLIP(pwm, 0.0f, 4095.0f);
    }

    void calculatePWM() {
        for (int i = 0; i < 9; i++) {
            const ServoCfg &sr = cfg[i];
            const ServoCfg &sl = cfg[i + 9];

            right_pwm[CHANNEL[i]] = toPwm(target_angles[i], sr, i % 3);
            left_pwm[CHANNEL[i + 9]] = toPwm(target_angles[i + 9], sl, i % 3);
        }
        writeInTurn();
    }

    void applyCalibration(const api_ServoSettings &s) {
        size_t n = s.servos_count < NUM_SERVO ? s.servos_count : NUM_SERVO;
        for (size_t i = 0; i < n; i++) {
            cfg[i].centerPwm = s.servos[i].center_pwm;
            cfg[i].conversion = s.servos[i].conversion;
            cfg[i].direction = s.servos[i].direction;
            cfg[i].centerAngle = s.servos[i].center_angle;
        }
        noteCoxaTravel();
        logShortCoxaTravel();
    }

    // Control task, IDLE: one joint dragged in the app, through the same travel, calibration and direction as the
    // motion's angles, written to its own channel alone, so every other servo holds its pulse. It is its board's write
    // of the tick, backed off and reported as the motion's are.
    void setJointAngle(int servo, float angleDeg) {
        if (servo < 0 || servo >= NUM_SERVO || !std::isfinite(angleDeg)) return;
        const int joint = servo % 3;
        target_angles[servo] = withinTravel(servo, angleDeg) + (joint == 2 ? 90.0f : 0.0f);
        const ServoCfg &c = cfg[servo];
        const bool right = servo < 9;
        uint16_t *pwm = right ? right_pwm : left_pwm;
        pwm[CHANNEL[servo]] = toPwm(target_angles[servo], c, joint);
        if (is_active) _driven |= 1u << servo;
        _writtenThisTick |= 1u << servo;
        ServoBoard &board = right ? _right : _left;
        const int64_t start = esp_timer_get_time();
        const bool wasAnswering = board.answering();
        const ServoBoard::Write write = board.writeChannel(pwm, CHANNEL_COUNT, CHANNEL[servo], start);
        _writeUs += static_cast<uint32_t>(esp_timer_get_time() - start);
        (right ? _rightWrite : _leftWrite) = report(board, wasAnswering, write);
    }

    // The joint angle whose pulse is the servo's calibrated centre (toPwm's inverse at centerPwm): the calibration's
    // centre angle negated, less the tibia's square knee. A coxa's is held within its travel, as its centre pulse is.
    float centreAngle(int servo) const {
        const float angle = -cfg[servo].centerAngle - (servo % 3 == 2 ? 90.0f : 0.0f);
        return servo % 3 == 0 ? withinTravel(servo, angle) : angle;
    }

    // Control task, IDLE: every servo to its calibrated centre pulse, the pose the calibration page lines joints up in.
    // The settings refuse a coxa centre outside the servo's safe pulses; one stored before they did is held to them.
    void setCenterPwm() {
        for (int i = 0; i < 9; i++) {
            right_pwm[CHANNEL[i]] = centrePulse(i);
            left_pwm[CHANNEL[i + 9]] = centrePulse(i + 9);
        }
        writeBoards();
    }

    void updateServoState() {
        if (control_state == SERVO_CONTROL_STATE::ANGLE) calculatePWM();
    }

    // Control task, a tick without angles from the motion: the board the last pose has not reached gets it now, so a
    // mode that stops driving the servos leaves both sides in the same pose.
    void finishPose() {
        if (_owed && control_state == SERVO_CONTROL_STATE::ANGLE) writeBoard(*_owed);
        _owed = nullptr;
    }

    // Control task, before the tick's writes: a tick that writes nothing reports no write.
    void startTick() {
        _rightWrite = _leftWrite = socket_message_ServoWrite_SERVO_WRITE_NONE;
        _writtenThisTick = 0;
        _writeUs = 0;
    }

    // Control task, after the tick's writes: what they did, and the pulses they wrote or meant to write in servo order,
    // of the servos written alone.
    void fillTelemetry(socket_message_TickSample &tick) const {
        tick.servo_write_right = _rightWrite;
        tick.servo_write_left = _leftWrite;
        tick.servo_write_us = _writeUs;
        for (int i = 0; i < NUM_SERVO; i++) {
            if (!(_writtenThisTick & (1u << i))) continue;
            tick.pwm[i] = (i < 9 ? right_pwm : left_pwm)[CHANNEL[i]];
        }
    }

  private:
    uint16_t centrePulse(int servo) const {
        const float pwm = cfg[servo].centerPwm;
        if (servo % 3 == 0) return (uint16_t)CLIP(pwm, (float)SERVO_SAFE_PULSE_MIN, (float)SERVO_SAFE_PULSE_MAX);
        return (uint16_t)pwm;
    }

    // Each coxa's travel at its calibration, the angles within its leg's JOINT_LIMIT_DEG whose pulses lie within the
    // servo's safe span.
    void noteCoxaTravel() {
        for (int leg = 0; leg < 6; leg++) {
            const ServoCfg &c = cfg[leg * 3];
            _coxaTravel[leg] = coxaTravel(leg, c.centerPwm, c.conversion, c.direction, c.centerAngle);
        }
    }

    // A coxa whose calibrated centre leaves it less than its leg's JOINT_LIMIT_DEG on a side clips there the strides
    // the walkable envelope plans to that travel, said once per calibration.
    void logShortCoxaTravel() const {
        char sides[SHORT_COXA_SIDES_SIZE];
        if (shortCoxaSides(_coxaTravel, sides, sizeof(sides)))
            ESP_LOGW(TAG, "coxa travel under its leg's limit at this calibration, strides clip there:%s", sides);
    }

    // One board a tick: the servos take a pulse every 20 ms, so a board written every 10 ms loses them nothing, and the
    // tick keeps the bus time of the other. While a servo is still limp both are written, so the first pose after an
    // activation reaches every servo on its own tick.
    void writeInTurn() {
        if (_driven != ALL_SERVOS) {
            writeBoards();
            return;
        }
        ServoBoard &board = _owed ? *_owed : _right;
        writeBoard(board);
        _owed = &board == &_right ? &_left : &_right;
    }

    void writeBoards() {
        if (is_active) _driven = ALL_SERVOS;
        _owed = nullptr;
        writeBoard(_left);
        writeBoard(_right);
    }

    void writeBoard(ServoBoard &board) {
        const bool right = &board == &_right;
        _writtenThisTick |= right ? RIGHT_SERVOS : ALL_SERVOS & ~RIGHT_SERVOS;
        const int64_t start = esp_timer_get_time();
        const bool wasAnswering = board.answering();
        const ServoBoard::Write write = board.write(right ? right_pwm : left_pwm, CHANNEL_COUNT, start);
        // The log line of a transition comes after the timestamp: console time is not bus time.
        _writeUs += static_cast<uint32_t>(esp_timer_get_time() - start);
        (right ? _rightWrite : _leftWrite) = report(board, wasAnswering, write);
    }

    socket_message_ServoWrite report(const ServoBoard &board, bool wasAnswering, ServoBoard::Write write) {
        if (board.answering() != wasAnswering) {
            if (wasAnswering) {
                ESP_LOGW(TAG, "servo board 0x%02X stopped answering; retrying every %lld ms", board.address(),
                         (long long)(WriteBackoff::RETRY_INTERVAL_US / 1000));
            } else {
                ESP_LOGI(TAG, "servo board 0x%02X answers again", board.address());
            }
        }
        switch (write) {
            case ServoBoard::Write::OK: return socket_message_ServoWrite_SERVO_WRITE_OK;
            case ServoBoard::Write::FAILED: return socket_message_ServoWrite_SERVO_WRITE_FAILED;
            case ServoBoard::Write::SKIPPED: return socket_message_ServoWrite_SERVO_WRITE_SKIPPED;
            case ServoBoard::Write::RESTARTED: return socket_message_ServoWrite_SERVO_WRITE_RESTARTED;
        }
        return socket_message_ServoWrite_SERVO_WRITE_NONE;
    }

    void pcaWrite(int index, int value) {
        if (index < 0 || index >= NUM_SERVO) {
            ESP_LOGE(TAG, "Invalid servo id %d (0-%d)", index, NUM_SERVO - 1);
            return;
        }
        if (value < 0 || value > 4096) {
            ESP_LOGE(TAG, "Invalid PWM %d for servo %d (0-4096)", value, index);
            return;
        }
        // The servo page's slider drives a coxa within the servo's safe pulses, holding one beyond at the span's end.
        if (index % 3 == 0) value = CLIP(value, (int)SERVO_SAFE_PULSE_MIN, (int)SERVO_SAFE_PULSE_MAX);
        (index < 9 ? _right : _left).setPWM(CHANNEL[index], value);
    }

    static constexpr const char *TAG = "ServoController";

    static_assert(std::size(board::Board {}.servoChannel) == NUM_SERVO);
    static constexpr const uint8_t (&CHANNEL)[NUM_SERVO] = board::BOARD.servoChannel;
    // A write covers the channels from 0 to the last one a servo is on.
    static constexpr uint8_t CHANNEL_COUNT = *std::max_element(std::begin(CHANNEL), std::end(CHANNEL)) + 1;

    // Servos 0-8 are legs 0-2, the right side, and servos 9-17 the left legs (docs/conventions.md). The femur and tibia
    // servos are mounted mirrored across the body, so their directions differ by side; the coxa servos are not, and a
    // positive coxa angle turns every leg counter-clockwise seen from above. One leg per row: coxa, femur, tibia.
    // clang-format off
    ServoCfg cfg[NUM_SERVO] = {{306, 2, 1, 0}, {306, 2, 1, 0},  {306, 2, -1, 0},
                               {306, 2, 1, 0}, {306, 2, 1, 0},  {306, 2, -1, 0},
                               {306, 2, 1, 0}, {306, 2, 1, 0},  {306, 2, -1, 0},
                               {306, 2, 1, 0}, {306, 2, -1, 0}, {306, 2, 1, 0},
                               {306, 2, 1, 0}, {306, 2, -1, 0}, {306, 2, 1, 0},
                               {306, 2, 1, 0}, {306, 2, -1, 0}, {306, 2, 1, 0}};
    // clang-format on

    ServoBoard _left;
    ServoBoard _right;

    uint16_t left_pwm[16] = {0};
    uint16_t right_pwm[16] = {0};
    static constexpr uint32_t ALL_SERVOS = (1u << NUM_SERVO) - 1;
    static constexpr uint32_t RIGHT_SERVOS = (1u << 9) - 1;
    ServoBoard *_owed = nullptr; // the board the newest pose has not been written to
    uint32_t _driven = 0;
    uint32_t _writtenThisTick = 0; // a bit per servo this tick wrote, for its telemetry

    SERVO_CONTROL_STATE control_state = SERVO_CONTROL_STATE::DEACTIVATED;
    bool is_active {false};
    int64_t _lastClampLog {0};
    // Per joint type: coxa, femur, tibia. Reset each log window.
    uint32_t _clampedSinceLog[3] = {0, 0, 0};
    uint32_t _nonFiniteSinceLog = 0;
    float _peakAbs[3] = {0.0f, 0.0f, 0.0f};
    uint8_t _peakLeg[3] = {0, 0, 0};
    float target_angles[NUM_SERVO] = {0};
    JointTravel _coxaTravel[6] = {};
    // This tick's write, kept for its telemetry.
    socket_message_ServoWrite _rightWrite = socket_message_ServoWrite_SERVO_WRITE_NONE;
    socket_message_ServoWrite _leftWrite = socket_message_ServoWrite_SERVO_WRITE_NONE;
    uint32_t _writeUs = 0;

    EventBus<ServoSignalMsg>::Handle _signalSub;
    ServoSettingsBus::Handle _calibrationSub;
};

#endif
