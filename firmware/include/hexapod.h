#pragma once

#include <peripherals/peripherals.h>
#include <peripherals/servo_controller.h>
#include <motion.h>
#include <event_bus.h>

class Hexapod {
  public:
    Hexapod() : _motionService(&_servoController, &_peripherals) {}

    void initialize() {
        _peripherals.begin();
        _servoController.begin();
        _motionService.begin();
    }

    void readSensors() {
        imuFresh = false;
        magFresh = false;
        EXECUTE_EVERY_N_MS(25, {
            const bool imu = _peripherals.readIMU();
            imuFresh = imu;
            // 15 Hz part; polling it on the 40 Hz IMU tick just returns the last sample.
            magFresh = _peripherals.readMagnetometer();
            if (imu || magFresh) EventBus<IMUAnglesMsg>::publish(_peripherals.getIMUAngles());
        });
    }

    // The servo write of a tick happens here (IDLE's joints and centring) or in updateActuators.
    void planMotion() {
        _servoController.startTick();
        updatedMotion = _motionService.updateMotion(imuFresh);
    }

    void updateActuators() {
        if (updatedMotion) {
            _servoController.setAngles(_motionService.getAngles(), _motionService.coxaTravel(),
                                       _motionService.posedServos());
            _servoController.updateServoState();
        } else {
            _servoController.finishPose();
        }
        _servoController.endTick();
        _motionService.logMail();
    }

    void animationPlay(const AnimationCommandMsg &c) { _motionService.handleAnimationCommand(c); }
    void animationStop() { _motionService.handleAnimationStop(); }
    void animationPose(const PoseMsg &p) { _motionService.handleAnimationPose(p); }
    void animationControlLost() { _motionService.animationControlLost(); }
    void setJoint(int servo, float degrees) { _motionService.setJoint(servo, degrees); }
    bool requestGait(GaitType gait) { return _motionService.requestGait(gait); }
    void requestStance(Stance stance) { _motionService.requestStance(stance); }
    void sitDown() { _motionService.requestSitDown(); }
    const ServoController &servos() const { return _servoController; }
    int centreServos() { return _motionService.requestCentreServos(); }
    void validateAnimation(const char *name, const anim::ParamValue *values, int count,
                           socket_message_AnimationReport &r) {
        _motionService.validateAnimation(name, values, count, r);
    }

    bool imuPresent() const { return _peripherals.imuActive(); }

    void fillTelemetry(socket_message_TickSample &tick) {
        tick.imu_fresh = imuFresh;
        tick.mag_fresh = magFresh;
        _peripherals.fillTelemetry(tick);
        _motionService.fillTelemetry(tick);
        _servoController.fillTelemetry(tick);
    }
    bool resting() const { return _motionService.resting(); }
    const MotionService &motion() const { return _motionService; }
    bool resetOdometry() { return _motionService.resetOdometry(); }
    int startGoal(const Goal &goal, const CommandMsg &style, GaitType gait, GoalOwner owner) {
        return _motionService.startGoal(goal, style, gait, owner);
    }
    void cancelGoal() { _motionService.cancelGoal(); }
    int startRoomMove(const Goal &goal, const RoomMove &move) { return _motionService.startRoomMove(goal, move); }
    void endRoomMove() { _motionService.endRoomMove(); }
    void beginRoomWalk(uint32_t takeovers) { _motionService.beginRoomWalk(takeovers); }
    void endRoomWalk() { _motionService.endRoomWalk(); }
    void scanTakenIn(unsigned long endedMs) { _motionService.scanTakenIn(endedMs); }
    void takeRoomWalkOver(WalkTakeover by) { _motionService.takeRoomWalkOver(by); }
    // Control task, after the tick: how the body stands, on a tick that read the IMU.
    std::optional<mapping::MotionSample> bodyMotion(int64_t timeUs) const {
        return imuFresh ? _motionService.bodyMotion(timeUs) : std::nullopt;
    }
    void goalClientGone(GoalOwner owner) { _motionService.clientGone(owner); }
    void goalOwnerHeard(GoalOwner owner) { _motionService.ownerHeard(owner); }
    imu_calibration::Check calibrateIMU(ImuCalibration &result) { return _peripherals.calibrateIMU(result); }
    bool magnetometerPresent() const { return _peripherals.magActive(); }

    void emitTelemetry() {
        if (updatedMotion) EXECUTE_EVERY_N_MS(20, { _motionService.publishState(); });
    }

  private:
    MotionService _motionService;
    Peripherals _peripherals;
    ServoController _servoController;
    bool updatedMotion = false;
    bool imuFresh = false;
    bool magFresh = false;
};
