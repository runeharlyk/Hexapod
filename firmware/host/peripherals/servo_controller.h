#pragma once

// Host stand-in for firmware/include/peripherals/servo_controller.h with the interface Hexapod and the
// motion code use. It drives no PCA9685; it keeps what the servos would receive, the joint angles last sent
// held within travel as the robot's controller holds them, whether the boards are awake and which servos a pulse
// drives, which is what a simulated robot's actuators need. It keeps angles rather than pulses, so of a calibration it
// takes only each coxa's travel, the factory's until one arrives on ServoSettingsBus, and none of the servo page's
// single pulses (ServoSignalMsg), and a write never fails, so no board is backed off, left asleep or started again;
// setAnswering() alone says that the boards do not answer. Hexapod owns its ServoController, so the output and the coxa
// travel are shared by every instance and read through output() and coxaTravelOf().

#include <cmath>
#include <optional>
#include <utility>
#include <kinematics.h>
#include <message_types.h>
#include <platform_shared/message.pb.h>
#include <power/step_rate_limit.h>
#include <servo_travel.h>
#include <settings/servo_settings.h>

class ServoController {
  public:
    static constexpr uint32_t ALL_SERVOS = (1u << NUM_SERVO) - 1;

    struct Output {
        bool awake = false;            // activated, so the PCA9685s run
        bool answering = true;         // as the test sets it; the writes succeed all the same
        bool refuse = false;           // set by a test: the servos stay without power, as on a board that switches it
        bool lost = false;             // set by a test: they lost it
        bool limitsLoad = false;       // set with the first load: the walk keeps the servos' currents down
        std::optional<ServoLoad> load; // set by a test or a simulation: what the current sensors show
        unsigned writes = 0;           // poses sent since boot
        uint32_t driven = 0;           // a bit per servo written since the boards were activated; the rest are limp
        unsigned jointWrites = 0;      // single joints written, in IDLE
        unsigned centrings = 0;        // writes that sent servos to their centre pulse, in IDLE
        float angles[NUM_SERVO] = {};
        JointTravel coxa[6] = {factoryCoxa(0), factoryCoxa(1), factoryCoxa(2),
                               factoryCoxa(3), factoryCoxa(4), factoryCoxa(5)};
    };

    static const Output &output() { return state(); }
    static void refusePower(bool refuse) { state().refuse = refuse; }
    static void losePower() {
        state().awake = false;
        state().driven = 0;
        state().lost = true;
    }
    static void showLoad(const ServoLoad &load) {
        state().limitsLoad = true;
        state().load = load;
    }
    static void reset() { state() = {}; }

    // As the robot's controller does: a calibration published on ServoSettingsBus is applied when the bus delivers it,
    // and one published before, as by a settings service that started first, at once. The bus keeps its last value
    // until host_bus::resetAll(), so a robot made after another takes the calibration last published to that one.
    void begin() {
        _calibrationSub = ServoSettingsBus::subscribe([](ServoSettings const &s) { applyCalibration(s); });
        ServoSettings pending;
        if (ServoSettingsBus::peek(pending)) applyCalibration(pending);
    }
    static void applyCalibration(const ServoSettings &s) {
        for (int leg = 0; leg < 6 && leg * 3 < static_cast<int>(s.servos_count); ++leg) {
            const api_Servo &c = s.servos[leg * 3];
            state().coxa[leg] = coxaTravel(leg, c.center_pwm, c.conversion, c.direction, c.center_angle);
        }
    }
    static JointTravel coxaTravelOf(int leg) { return state().coxa[leg]; }
    // As the robot's controller does: the boards wake with every channel off, so every servo is limp until written.
    bool activate() {
        if (state().refuse) return false;
        if (state().awake) return true;
        state().awake = true;
        state().driven = 0;
        return true;
    }
    bool takeLoss() { return std::exchange(state().lost, false); }
    static bool limitsLoad() { return state().limitsLoad; }
    std::optional<ServoLoad> takeLoad() { return std::exchange(state().load, std::nullopt); }
    void endTick() {}
    uint32_t driven() const { return state().driven; }
    static void setAnswering(bool answering) { state().answering = answering; }
    bool answering() const { return state().answering; }
    void deactivate() {
        state().awake = false;
        state().driven = 0;
    }
    // At the factory centres, which this stand-in keeps whatever calibration arrives, as it takes only each coxa's
    // travel from one: on the legs in use every coxa and femur at 0, every tibia at -90.
    float centreAngle(int servo) const { return 0.0f - factoryCentreAngle(servo) - (servo % 3 == 2 ? 90.0f : 0.0f); }
    // As the robot's controller holds a joint: a coxa within its calibration's travel, at the factory one its leg's
    // full JOINT_LIMIT_DEG.
    static float withinTravel(int servo, float angleDeg, CoxaTravel travel = CoxaTravel::SERVO) {
        const float *leg = &state().angles[servo / 3 * 3];
        const float held = jointWithinLeg(angleDeg, servo, state().coxa[servo / 3], travel, leg[0], leg[1], leg[2]);
        return servo % 3 == 0 ? coxaOverKnee(servo / 3, held, state().driven) : held;
    }
    // As the robot's controller does: a pulse sent to sleeping boards drives no servo.
    void setCenterPwm(uint32_t servos = ALL_SERVOS) {
        for (int i = 0; i < NUM_SERVO; ++i)
            if (servos & (1u << i)) state().angles[i] = centreAngle(i);
        state().centrings++;
        if (state().awake) state().driven |= servos;
        _right = _left = socket_message_ServoWrite_SERVO_WRITE_OK;
    }
    // As the robot's controller does: that joint alone, held within its travel, a write of its own board (servos 0-8
    // on the right one); a malformed one writes nothing.
    void setJointAngle(int servo, float angleDeg) {
        if (servo < 0 || servo >= NUM_SERVO || !std::isfinite(angleDeg)) return;
        state().angles[servo] = withinTravel(servo, angleDeg);
        state().jointWrites++;
        if (state().awake) state().driven |= 1u << servo;
        (servo < 9 ? _right : _left) = socket_message_ServoWrite_SERVO_WRITE_OK;
    }
    // As the robot's controller does: each joint of `servos` held within its travel, and a non-finite command ignored.
    void setAngles(float angles[NUM_SERVO], CoxaTravel travel, uint32_t servos = ALL_SERVOS) {
        for (int i = 0; i < NUM_SERVO; ++i)
            if ((servos & (1u << i)) && std::isfinite(angles[i]))
                state().angles[i] = jointWithinTravel(angles[i], i, state().coxa[i / 3], travel);
        for (int leg = 0; leg < 6; ++leg)
            if (servos & (1u << (leg * 3 + 2)))
                state().angles[leg * 3 + 2] =
                    std::max(state().angles[leg * 3 + 2], tibiaTravel(leg, state().angles[leg * 3 + 1]).min);
        for (int leg = 0; leg < 6; ++leg)
            if (servos & (1u << (leg * 3)))
                state().angles[leg * 3] = coxaOverKnee(leg, state().angles[leg * 3], state().driven | servos);
        state().writes++;
        if (state().awake) state().driven |= servos;
        _right = _left = socket_message_ServoWrite_SERVO_WRITE_OK;
    }
    void updateServoState() {}
    // The robot's controller writes one board a tick; this stand-in gives every servo its angle at once.
    void finishPose() {}
    // As the robot's controller does: a tick that sends nothing reports no write, and one that does reports it
    // succeeded on each board it wrote, which this stand-in never fails.
    void startTick() { _right = _left = socket_message_ServoWrite_SERVO_WRITE_NONE; }
    void fillTelemetry(socket_message_TickSample &tick) const {
        tick.servo_write_right = _right;
        tick.servo_write_left = _left;
    }

  private:
    static float coxaOverKnee(int leg, float coxa, uint32_t driven) {
        const bool held = driven & (1u << (leg * 3 + 2));
        const JointTravel limit = coxaTravelOver(leg, held ? state().angles[leg * 3 + 2] : jointTravel(leg, 2).max);
        return CLIP(coxa, limit.min, limit.max);
    }

    static constexpr JointTravel factoryCoxa(int leg) {
        return coxaTravel(leg, FACTORY_CENTER_PWM, FACTORY_CONVERSION, factoryDirection(leg * 3),
                          factoryCentreAngle(leg * 3));
    }

    ServoSettingsBus::Handle _calibrationSub;
    socket_message_ServoWrite _right = socket_message_ServoWrite_SERVO_WRITE_NONE;
    socket_message_ServoWrite _left = socket_message_ServoWrite_SERVO_WRITE_NONE;

    static Output &state() {
        static Output output;
        return output;
    }
};
