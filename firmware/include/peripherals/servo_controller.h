#ifndef ServoController_h
#define ServoController_h

#include <esp_log.h>
#include <esp_timer.h>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <utility>
#include <board.h>
#include <event_bus.h>
#include <message_types.h>
#include <platform_shared/api.pb.h>
#include <platform_shared/message.pb.h>
#include <settings/servo_settings.h>
#include <peripherals/i2c_bus.h>
#include <peripherals/servo_board.h>
#include <power/leg_supplies.h>
#include <power/overload_alarm.h>
#include <power/servo_supply.h>
#include <power/step_rate_limit.h>
#include <power/supply_claim.h>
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
    static constexpr uint32_t ALL_SERVOS = (1u << NUM_SERVO) - 1;

    ServoController()
        : _left(board::BOARD.leftServoBoard, FACTORY_SERVO_OSCILLATOR_FREQUENCY, FACTORY_SERVO_PWM_FREQUENCY,
                starts(9)),
          _right(board::BOARD.rightServoBoard, FACTORY_SERVO_OSCILLATOR_FREQUENCY, FACTORY_SERVO_PWM_FREQUENCY,
                 starts(0)) {
        if constexpr (NEW_LEGS) {
            for (int i = 0; i < NUM_SERVO; i++)
                cfg[i] = {FACTORY_CENTER_PWM, FACTORY_CONVERSION, factoryDirection(i), factoryCentreAngle(i)};
        }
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
    //
    // On a board that switches the servos' supply, false when they stay without power: the supply is blocked or
    // another's, or a part of it failed. The supply is raised only onto two boards seen to run with every channel off,
    // with the outputs still held off and the overload alarm watching; the first tick whose pulses reached every board
    // it drives turns the outputs on (endTick), by when every leg was seen to have its voltage and to draw no current.
    // The control task waits here meanwhile, 0.2 s at the most, in which the servos are limp anyway.
    bool activate() {
        if (is_active) return true;
        if constexpr (SWITCHED) {
            if (const ServoBlock block = servo_supply::block; block != ServoBlock::NONE) return refuse(block);
            switch (supplyClaim.take(SupplyUser::ROBOT)) {
                case SupplyUser::UPDATE: return refuse(ServoBlock::UPDATING);
                case SupplyUser::BENCH: return refuse(ServoBlock::BENCH);
                case SupplyUser::NOBODY:
                case SupplyUser::ROBOT: break;
            }
        }
        control_state = SERVO_CONTROL_STATE::ANGLE;
        is_active = true;
        std::fill(std::begin(left_pwm), std::end(left_pwm), 0);
        std::fill(std::begin(right_pwm), std::end(right_pwm), 0);
        _driven = 0;
        _owed = nullptr;
        _pagePulses = 0;
        const int64_t now = esp_timer_get_time();
        if constexpr (SWITCHED) {
            _outputsOn = false;
            noteMovement();
            const bool left = _left.startLimp(now);
            const bool right = _right.startLimp(now);
            if (!left || !right) return switchOff(ServoBlock::SERVO_BOARD);
            const ServoBlock fault = raiseSupply();
            return fault == ServoBlock::NONE || switchOff(fault);
        }
        const bool leftWasAnswering = _left.answering();
        const bool rightWasAnswering = _right.answering();
        const ServoBoard::Write left = _left.wakeup(now);
        const ServoBoard::Write right = _right.wakeup(now);
        _leftWrite = report(_left, leftWasAnswering, left);
        _rightWrite = report(_right, rightWasAnswering, right);
        return true;
    }

    // Control task: whether the servos lost their power since the last call, for the motion to leave its mode.
    bool takeLoss() { return std::exchange(_lost, false); }

    // Control task: whether the walk has to keep the servos' currents down, which it cannot where nothing measures them
    // and must not where they are being measured.
#if CURRENT_LOG
    static constexpr bool limitsLoad() { return false; }
#else
    static constexpr bool limitsLoad() { return SWITCHED; }
#endif
    std::optional<ServoLoad> takeLoad() {
        if constexpr (SWITCHED) return overload_alarm::takeLoad();
        return std::nullopt;
    }

    // Any task: whether the servos may have power.
    bool powered() const { return is_active.load(); }

    // Any task: whether no servo has power, or none was asked to move for STILL_MS. A stand that levels itself moves
    // its servos by a count or two.
    bool still() const {
        return !is_active || static_cast<uint32_t>(esp_timer_get_time() / 1000) - _movedAtMs.load() >= STILL_MS;
    }

    // A bit per servo written since the boards were activated, in servo order; the others are limp, and all are while
    // the boards sleep.
    uint32_t driven() const { return _driven; }

    // Whether both boards take what is written to them. It says nothing of the servos' own supply, which no board
    // measures.
    bool answering() const { return _left.answering() && _right.answering(); }

    // The supply goes first and needs no bus, so a dead one cannot keep it on.
    void deactivate() {
        if constexpr (SWITCHED) {
            servo_supply::cut();
            overload_alarm::release();
            supplyClaim.giveBack(SupplyUser::ROBOT);
            supplyClaim.giveBack(SupplyUser::BENCH);
        }
        if (!is_active) return;
        is_active = false;
        _driven = 0;
        _owed = nullptr;
        control_state = SERVO_CONTROL_STATE::DEACTIVATED;
        _left.sleep();
        _right.sleep();
    }

    // Any task: a pulse of the servo page, which the next tick writes. The newest of each servo counts.
    void servoEvent(ServoSignalMsg const &msg) {
        if (msg.id < 0 || msg.id >= NUM_SERVO) {
            ESP_LOGE(TAG, "Invalid servo id %d (0-%d)", msg.id, NUM_SERVO - 1);
            return;
        }
        const int longest = PCA9685Driver::LAST_COUNT - board::BOARD.pulseStart[msg.id];
        if (msg.pwm > longest) {
            ESP_LOGE(TAG, "Invalid PWM %d for servo %d (0-%d)", msg.pwm, msg.id, longest);
            return;
        }
        _pagePulse[msg.id] = msg.pwm;
        _pagePulses |= 1u << msg.id;
    }

    // A joint angle held within its travel at this servo's calibration: a coxa within its leg's JOINT_LIMIT_DEG and
    // its pulses within the servo's safe span (and for TUNED and WALK_NN within the travel they were searched and
    // trained in), each within the travel its leg's other joints leave it, where those are held.
    float withinTravel(int servo, float angleDeg, CoxaTravel travel = CoxaTravel::SERVO) const {
        const float *leg = &target_angles[servo / 3 * 3];
        const float held =
            jointWithinLeg(angleDeg, servo, _coxaTravel[servo / 3], travel, leg[0], leg[1], leg[2] - 90.0f);
        return servo % 3 == 0 ? coxaOverKnee(servo / 3, held, _driven) : held;
    }

    // The coxa angles of a leg within its JOINT_LIMIT_DEG whose pulses lie within its servo's safe span, at its own
    // calibration.
    JointTravel coxaTravelOf(int leg) const { return _coxaTravel[leg]; }

    // `servos`, a bit each: those the pose is for. The others keep their pulse, or stay limp.
    void setAngles(float new_angles[NUM_SERVO], CoxaTravel travel, uint32_t servos = ALL_SERVOS) {
        control_state = SERVO_CONTROL_STATE::ANGLE;
        _posed = servos;
        for (int i = 0; i < NUM_SERVO; i++) {
            if (!(servos & (1u << i))) continue;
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
            const float angle = jointWithinTravel(new_angles[i], i, _coxaTravel[i / 3], travel);
            if (angle != new_angles[i]) _clampedSinceLog[joint]++;
            target_angles[i] = angle + (joint == 2 ? 90.0f : 0.0f);
        }
        // Also where a tibia keeps its angle over a femur that moves on.
        for (int leg = 0; leg < 6; leg++) {
            const float folded = tibiaTravel(leg, target_angles[leg * 3 + 1]).min + 90.0f;
            if (!(servos & (1u << (leg * 3 + 2))) || target_angles[leg * 3 + 2] >= folded) continue;
            _clampedSinceLog[2]++;
            target_angles[leg * 3 + 2] = folded;
        }
        // Also where a coxa keeps its angle over a knee that stretches.
        for (int leg = 0; leg < 6; leg++) {
            float &coxa = target_angles[leg * 3];
            const float held = coxaOverKnee(leg, coxa, _driven | servos);
            if (!(servos & (1u << (leg * 3))) || coxa == held) continue;
            _clampedSinceLog[0]++;
            coxa = held;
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
                     _peakAbs[1], jointTravel(0, 1).max, _peakAbs[2], -jointTravel(0, 2).min);
        }
        for (int j = 0; j < 3; j++) {
            _clampedSinceLog[j] = 0;
            _peakAbs[j] = 0.0f;
        }
    }

    // Float -> uint16_t is undefined for negatives, so the pulse is clipped to the PCA9685's 0 to 4095 counts. A coxa's
    // pulse stays within the servo's safe span, which its angle's travel reaches only up to the float rounding of its
    // edge; the new robot's femurs and tibias, whose travel is wider than their servos', are held to it too.
    static uint16_t toPwm(float angle, const ServoCfg &cfg, int joint) {
        const float pwm = (angle + cfg.centerAngle) * cfg.direction * cfg.conversion + cfg.centerPwm;
        if (joint == 0 || NEW_LEGS)
            return (uint16_t)CLIP(pwm, (float)SERVO_SAFE_PULSE_MIN, (float)SERVO_SAFE_PULSE_MAX);
        return (uint16_t)CLIP(pwm, 0.0f, 4095.0f);
    }

    void calculatePWM() {
        for (int i = 0; i < NUM_SERVO; i++)
            if (_posed & (1u << i)) pulseOf(i) = toPwm(target_angles[i], cfg[i], i % 3);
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
        if (is_active) _driven |= 1u << servo;
        writeServo(servo, toPwm(target_angles[servo], cfg[servo], joint));
    }

    // The joint angle reported for a servo at its calibrated centre. A coxa's is held within its travel whatever its
    // knee, which its pulse does not follow either; on the first robot, whose settings take any centre angle, its
    // centre pulse may turn it further.
    float centreAngle(int servo) const {
        const float angle = angleAtCentre(servo, cfg[servo].centerAngle);
        return servo % 3 == 0 ? jointWithinTravel(angle, servo, _coxaTravel[servo / 3], CoxaTravel::SERVO) : angle;
    }

    // Control task, IDLE: each of `servos` to its calibrated centre pulse, the pose the calibration page lines joints
    // up in. The settings refuse a coxa centre outside the servo's safe pulses; one stored before they did is held to
    // them.
    void setCenterPwm(uint32_t servos = ALL_SERVOS) {
        for (int i = 0; i < NUM_SERVO; i++) {
            if (!(servos & (1u << i))) continue;
            target_angles[i] = centreAngle(i) + (i % 3 == 2 ? 90.0f : 0.0f);
            pulseOf(i) = centrePulse(i);
        }
        writeBoards(servos);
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

    // Control task, before the motion's writes: a tick that writes nothing reports no write. The servo page's pulses go
    // out here, dropped while the servos of a board that switches their supply are off.
    void startTick() {
        _rightWrite = _leftWrite = socket_message_ServoWrite_SERVO_WRITE_NONE;
        _writtenThisTick = 0;
        _writeUs = 0;
        const uint32_t pulses = _pagePulses.exchange(0);
        if (!pulses || (SWITCHED && !is_active)) return;
        control_state = SERVO_CONTROL_STATE::PWM;
        noteMovement();
        for (int servo = 0; servo < NUM_SERVO; servo++)
            if (pulses & (1u << servo)) writeServo(servo, heldPulse(servo, _pagePulse[servo]));
    }

    // Control task, after the tick's writes, on a board that switches the supply: the first pulses that reached their
    // boards turn the outputs on. Before that one failed write, and after it a board backed off, takes the power away:
    // a side that holds its last pulses while the other walks on is worse than a robot that sits down. A supply the
    // overload alarm has cut is switched off here for the rest of the robot.
    void endTick() {
        if constexpr (SWITCHED) {
            if (!is_active) return;
            noteMovedPulses();
            const ServoBlock cut = overload_alarm::cause();
            const bool answering = _left.answering() && _right.answering();
            if (cut != ServoBlock::NONE) {
                _lost = true;
                switchOff(cut);
            } else if (_outputsOn ? !answering : failed(_leftWrite) || failed(_rightWrite)) {
                _lost = true;
                switchOff(ServoBlock::SERVO_BOARD);
            } else if (!_outputsOn && _writtenThisTick && overload_alarm::enableOutputs()) {
                _outputsOn = true;
                servo_supply::lastOff = ServoBlock::NONE;
            }
        }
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
    static constexpr bool SWITCHED = board::BOARD.power.fitted();

    // A coxa's angle within the travel its knee leaves it; a knee whose servo is not among `driven` may lie straight.
    float coxaOverKnee(int leg, float coxa, uint32_t driven) const {
        const bool held = driven & (1u << (leg * 3 + 2));
        const JointTravel limit =
            coxaTravelOver(leg, held ? target_angles[leg * 3 + 2] - 90.0f : jointTravel(leg, 2).max);
        return CLIP(coxa, limit.min, limit.max);
    }

    static constexpr uint32_t STILL_MS = 1000;
    static constexpr int STILL_COUNTS = 4; // some 2 deg of a servo

    void noteMovement() { _movedAtMs = static_cast<uint32_t>(esp_timer_get_time() / 1000); }

    void noteMovedPulses() {
        for (int i = 0; i < 16; i++) {
            if (std::abs(left_pwm[i] - _stillLeft[i]) <= STILL_COUNTS &&
                std::abs(right_pwm[i] - _stillRight[i]) <= STILL_COUNTS)
                continue;
            std::copy(std::begin(left_pwm), std::end(left_pwm), _stillLeft);
            std::copy(std::begin(right_pwm), std::end(right_pwm), _stillRight);
            noteMovement();
            return;
        }
    }

    static bool failed(socket_message_ServoWrite write) {
        return write != socket_message_ServoWrite_SERVO_WRITE_NONE && write != socket_message_ServoWrite_SERVO_WRITE_OK;
    }

    bool refuse(ServoBlock why) {
        servo_supply::noteOff(why);
        ESP_LOGW(TAG, "servos stay off: %s", name(why));
        return false;
    }

    bool switchOff(ServoBlock why) {
        deactivate();
        return refuse(why);
    }

    // With both boards running limp: NONE, or why the supply must go off again. A cut counts before what it caused.
    static ServoBlock raiseSupply() {
        LegSupplies legs(I2CBus::instance());
        if (!legs.startAlarms()) return ServoBlock::CURRENT_SENSOR;
        overload_alarm::watch();
        overload_alarm::raise();
        const ServoBlock fault = legs.check();
        overload_alarm::started();
        const ServoBlock cut = overload_alarm::cause();
        return cut == ServoBlock::NONE ? fault : cut;
    }

    uint16_t &pulseOf(int servo) { return (servo < 9 ? right_pwm : left_pwm)[CHANNEL[servo]]; }

    uint16_t centrePulse(int servo) const {
        const float pwm = cfg[servo].centerPwm;
        if (servo % 3 == 0 || NEW_LEGS)
            return (uint16_t)CLIP(pwm, (float)SERVO_SAFE_PULSE_MIN, (float)SERVO_SAFE_PULSE_MAX);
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
    // tick keeps the bus time of the other. A pose for a servo that is still limp goes to both, so the first pose after
    // an activation reaches every servo on its own tick.
    void writeInTurn() {
        if (_posed & ~_driven) {
            writeBoards(_posed);
            return;
        }
        ServoBoard &board = _owed ? *_owed : _right;
        writeBoard(board);
        _owed = &board == &_right ? &_left : &_right;
    }

    void writeBoards(uint32_t servos) {
        if (is_active) _driven |= servos;
        _owed = nullptr;
        writeBoard(_left);
        writeBoard(_right);
    }

    void writeBoard(ServoBoard &board) {
        const bool right = &board == &_right;
        _writtenThisTick |= right ? RIGHT_SERVOS : ALL_SERVOS & ~RIGHT_SERVOS;
        send(board, [&](int64_t now) { return board.write(right ? right_pwm : left_pwm, CHANNEL_COUNT, now); });
    }

    void writeServo(int servo, uint16_t pulse) {
        const bool right = servo < 9;
        uint16_t *pwm = right ? right_pwm : left_pwm;
        pwm[CHANNEL[servo]] = pulse;
        _writtenThisTick |= 1u << servo;
        ServoBoard &board = right ? _right : _left;
        send(board, [&](int64_t now) { return board.writeChannel(pwm, CHANNEL_COUNT, CHANNEL[servo], now); });
    }

    // Several writes to a board in one tick report the worst of them.
    template <typename Write>
    void send(ServoBoard &board, Write &&transfer) {
        const int64_t start = esp_timer_get_time();
        const bool wasAnswering = board.answering();
        const ServoBoard::Write write = transfer(start);
        // The log line of a transition comes after the timestamp: console time is not bus time.
        _writeUs += static_cast<uint32_t>(esp_timer_get_time() - start);
        socket_message_ServoWrite &told = &board == &_right ? _rightWrite : _leftWrite;
        const socket_message_ServoWrite result = report(board, wasAnswering, write);
        if (!failed(told)) told = result;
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

    // The servo page drives a coxa within the servo's safe pulses, holding one beyond at the span's end, and the new
    // robot's femurs and tibias within their joint's travel too: a safe pulse turns a femur centred level down to -103
    // deg, where the feet of two legs can meet (leg_design.h).
    uint16_t heldPulse(int servo, int pulse) const {
        const int joint = servo % 3;
        if (joint == 0) return CLIP(pulse, (int)SERVO_SAFE_PULSE_MIN, (int)SERVO_SAFE_PULSE_MAX);
        if constexpr (!NEW_LEGS) return pulse;
        const JointTravel travel = jointTravel(servo);
        const float square = joint == 2 ? 90.0f : 0.0f;
        const auto [low, high] =
            std::minmax({toPwm(travel.min + square, cfg[servo], joint), toPwm(travel.max + square, cfg[servo], joint)});
        return CLIP(pulse, (int)low, (int)high);
    }

    static constexpr const char *TAG = "ServoController";

    static_assert(std::size(board::Board {}.servoChannel) == NUM_SERVO);
    static constexpr const uint8_t (&CHANNEL)[NUM_SERVO] = board::BOARD.servoChannel;

    // By channel, those of the side whose first servo is `first`.
    static PCA9685Driver::Starts starts(int first) {
        PCA9685Driver::Starts starts {};
        for (int i = first; i < first + 9; i++) starts[CHANNEL[i]] = board::BOARD.pulseStart[i];
        return starts;
    }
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
    static constexpr uint32_t RIGHT_SERVOS = (1u << 9) - 1;
    ServoBoard *_owed = nullptr; // the board the newest pose has not been written to
    uint32_t _driven = 0;
    uint32_t _posed = 0;           // a bit per servo the last pose is for
    uint32_t _writtenThisTick = 0; // a bit per servo this tick wrote, for its telemetry

    SERVO_CONTROL_STATE control_state = SERVO_CONTROL_STATE::DEACTIVATED;
    std::atomic<bool> is_active {false};
    std::atomic<uint16_t> _pagePulse[NUM_SERVO] = {}; // the servo page's newest pulses
    std::atomic<uint32_t> _pagePulses {0};            // a bit per servo with one to write
    // On a board that switches the servos' supply.
    bool _outputsOn = false;
    bool _lost = false;
    std::atomic<uint32_t> _movedAtMs {0};
    uint16_t _stillLeft[16] = {}; // the pulses the servos have held since then
    uint16_t _stillRight[16] = {};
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
