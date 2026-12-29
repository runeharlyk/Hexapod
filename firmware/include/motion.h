#ifndef MotionService_h
#define MotionService_h

#include <algorithm>
#include <iterator>
#include <utility>
#include <esp_log.h>
#include <esp_timer.h>
#include <kinematics.h>
#include <leg_clearance.h>
#include <peripherals/servo_controller.h>
#include <peripherals/peripherals.h>
#include <utils/timing.h>
#include <utils/math_utils.h>
#include <gait.h>
#include <gait_morph.h>
#include <gait_speed.h>
#include <imu_frame.h>
#include <odometry.h>
#include <goal_controller.h>
#include <heading_hold.h>
#include <event_bus.h>
#include <message_types.h>
#include <policy_runner.h>
#include <self_level.h>
#include <animation/animation_runner.h>
#include <animation/mode_arbiter.h>
#include <motion_inbox.h>
#include <mapping/motion_history.h>
#include <robot_gaits.h>
#include <stand_up.h>

/** The goal status the motion pushes: a few pushes a tick at most, to the app's bridge. */
using GoalStatusBus = EventBus<socket_message_GoalStatus, 4, 2, 1>;
/** The stance the motion takes, pushed on each change, to the app's bridge. */
using StanceBus = EventBus<StanceMsg, 4, 2, 1>;

class MotionService {
  public:
    MotionService(ServoController *servoController, Peripherals *peripherals)
        : _servoController(servoController), _peripherals(peripherals) {
        stanceFeet(Stance::DEFAULT, feetScale(_feetDistance), default_feet_pos);
        _inbox.noteFeet(default_feet_pos);
        crabRestCoxas(kinematics, _crabRestCoxas);
        gait.setGait(gait_state);
        target_gait_state = gait_state;
    }

    void begin() {
        _animation.begin(kinematics, default_feet_pos);
        ESP_LOGI("MotionService", "Subscribing to event buses...");
        _cmdSubHandle = EventBus<CommandMsg>::subscribe([&](CommandMsg const &c) { _inbox.postCommand(c, millis()); });
        _modeSubHandle = EventBus<ModeMsg>::subscribe([&](ModeMsg const &m) { _inbox.postMode(m, _animation.busy()); });
        _gaitSubHandle = EventBus<GaitMsg>::subscribe([&](GaitMsg const &g) { _inbox.postGait(g.gait); });
        _servoSwitchSubHandle =
            EventBus<ServoStateMsg>::subscribe([&](ServoStateMsg const &s) { _inbox.postServoSwitch(s.active); });
        ESP_LOGI("MotionService", "Event bus subscriptions completed");
        body_state.updateFeet(default_feet_pos);
        EventBus<ModeMsg>::publish({motionState});
        EventBus<GaitMsg>::publish({gait_state.gait_type});
        StanceBus::publish({_stance});
    }

  private:
    // Control task, at the start of the tick after the gait arrived; the goal it ends was ended on arrival. A gait that
    // walks only the default stance is refused in the crab, and one made for other legs always, and the gait in force
    // is published again as the reply. requestGait already refuses such a gait from a client, so one reaches here only
    // from the handheld or if the crab was taken after it.
    void handleInputGait(GaitType gait) {
        if (!robotWalks(gait) || (defaultStanceOnly(gait) && crab())) {
            _gaitRefused = gait;
            selectGait(_requestedGait);
            return;
        }
        _requestedGait = gait;
        // A schedule swap waits for a tick that may take it (updateAutoGait).
        if (!gaitSwappable()) return;
        applyRequestedGait();
    }

    // Control task: a gait the motion chose itself, a goal's or the crab's, selected and published as one a client
    // asked for; MotionService takes its own selection rather than the publish, which is not delivered back.
    void selectGait(GaitType gait) {
        _inbox.selectGait(gait);
        EventBus<GaitMsg>::publish({gait}, _gaitSubHandle);
    }

    // Control task, at the start of the tick after the stance arrived, once its modes and gait were taken; the goal it
    // ends was ended on arrival. The policy was trained on the default stance, so the crab is refused in WALK_NN and in
    // an ANIMATE that hands back to it. TUNED and AUTO walk the default stance alone, so the crab first selects
    // TRI_GATE, which TUNED's walk stops for. The feet then step to the stance once no walk steps them: a walk stops
    // for it as for a posture (applyWalkTarget), a stand takes it once the feet are still (takeStandPosture), and the
    // modes that stand on no gait leave the feet where they are until a stand or a walk takes it. The crab is refused
    // too where a corner coxa's calibration cannot turn it as far as the crab walks it (crabWithinTravel).
    void handleInputStance(Stance stance) {
        if (stance == _stance) return;
        const bool walkNn =
            motionState == MOTION_STATE::WALK_NN || (_borrowedMode && _previousMode == MOTION_STATE::WALK_NN);
        if (stance == Stance::CRAB && (walkNn || !crabWithinTravel())) {
            // Answered with the stance in force, so a client that showed the crab comes back to it; the inbox noted the
            // crab as it handed it over, and has the stance in force again.
            _crabRefused = walkNn ? CrabRefusal::WALK_NN : CrabRefusal::TRAVEL;
            noteStance();
            StanceBus::publish({_stance});
            return;
        }
        if (stance == Stance::CRAB && defaultStanceOnly(_requestedGait)) {
            if (motionState == MOTION_STATE::WALK && gait_state.gait_type == GaitType::TUNED)
                stopLocomotionCommand(false);
            selectGait(GaitType::TRI_GATE);
            handleInputGait(GaitType::TRI_GATE);
        }
        _stance = stance;
        noteStance();
        StanceBus::publish({stance});
        if (motionState == MOTION_STATE::WALK) applyWalkTarget();
    }

    // Whether every corner coxa turns, within its own calibration's safe pulses, as far as the crab walks it.
    bool crabWithinTravel() const {
        JointTravel travel[6];
        for (int leg = 0; leg < 6; ++leg) travel[leg] = _servoController->coxaTravelOf(leg);
        return ::crabWithinTravel(_crabRestCoxas, travel);
    }

    // Control task: a calibration that arrives while the crab is in force and leaves a corner coxa short of it steps
    // the feet back to the default stance, as a client's DEFAULT would, through the inbox.
    void leaveCrabBeyondTravel() {
        if (_stance != Stance::CRAB || crabWithinTravel()) return;
        _leavingCrab = true;
        requestStance(Stance::DEFAULT);
    }

    // Loads _requestedGait into the live schedule. Only safe while the gait is not stepping.
    void applyRequestedGait() {
        const GaitType requested = _requestedGait;
        loadGait(requested == GaitType::AUTO ? _autoGait : requested);
    }

    // Control task, at the start of the tick after the mode arrived, in arrival order. The rules live in decideMode
    // (animation/mode_arbiter.h); this executes them. The goal a mode ends was ended on arrival
    // (MotionInbox::postMode). Every mode applied, and the mode a refused borrow keeps, is published as APPLIED: the
    // robot reports a mode only once it is in it, and the observers that show the mode forward APPLIED alone. The mode
    // is noted for the replies before it is reported, so a client that heard the report finds it in force. An ANIMATE
    // applied earlier in the tick from a held IDLE has not begun its ease yet but counts as busy, so a later mode
    // waits.
    void handleInputMode(ModeMsg const &m) {
        _handbackSent = false;
        const ModeArbiterDecision d =
            decideMode({motionState, _borrowedMode, _previousMode, m.mode, m.kind, _animation.busy() || _enterFromHeld,
                        _idleHeld, crab(), WALKS_POLICY});
        if (d.action == ModeArbiterDecision::RESTATE) _walkNnRefused |= m.mode == MOTION_STATE::WALK_NN;
        _borrowedMode = d.borrowed;
        _previousMode = d.previous;
        if (d.cancelPending) _animation.cancelPendingPlay();
        if (d.requestLeave) _animation.requestLeave();
        if (d.action == ModeArbiterDecision::APPLY) {
            // Servos that stay without power leave the robot in no mode that drives them.
            if (d.mode != MOTION_STATE::DEACTIVATED && !_servoController->activate())
                return handleInputMode({MOTION_STATE::DEACTIVATED});
            applyMode(d.mode);
        }
        noteModeState();
        if (d.action == ModeArbiterDecision::APPLY || d.action == ModeArbiterDecision::RESTATE)
            EventBus<ModeMsg>::publish({motionState, ModeMsgKind::APPLIED});
    }

    // Control task. Whether the handheld drives is reported with the mode, so a change of it reports the mode applied
    // again: the mode's observers see the same mode, and the app's bridge reads the flag as it pushes the report.
    void reportHandheldDriving(bool driving) {
        if (driving == _handheldReported) return;
        _handheldReported = driving;
        EventBus<ModeMsg>::publish({motionState, ModeMsgKind::APPLIED});
    }

    // Control task.
    void applyMode(MOTION_STATE mode) {
        const bool enteringWalk = mode == MOTION_STATE::WALK && motionState != MOTION_STATE::WALK;
        const bool leavingPolicy = motionState == MOTION_STATE::WALK_NN;
        const bool deactivating = mode == MOTION_STATE::DEACTIVATED && motionState != MOTION_STATE::DEACTIVATED;
        // ANIMATE entered from an IDLE whose servos were written eases from the angles they hold (decideMode).
        if (mode != MOTION_STATE::ANIMATE)
            _enterFromHeld = false;
        else if (motionState == MOTION_STATE::IDLE && _idleHeld)
            _enterFromHeld = true;
        // ANIMATE's pose, a play's or the ease's half done, is no motion's: IDLE holds it as one it wrote.
        if (mode != MOTION_STATE::IDLE)
            _idleHeld = false;
        else if (motionState == MOTION_STATE::ANIMATE)
            _idleHeld = true;
        motionState = mode;
#if FT_ENABLED(USE_POLICY)
        // The policy was trained on the stance of fd 0 alone, so WALK_NN walks it whatever the feet distance, which
        // the stance takes again, stepped, once WALK_NN is left.
        if (mode == MOTION_STATE::WALK_NN) {
            std::copy(&DEFAULT_STANCE[0][0], &DEFAULT_STANCE[0][0] + 6 * 4, &default_feet_pos[0][0]);
            _inbox.noteFeet(default_feet_pos);
            _policy.reset(gait, DEFAULT_STANCE);
        }
#endif
        if (leavingPolicy && mode != MOTION_STATE::WALK_NN) updateFeetTarget(_feetDistance, _feetStance);
        // ANIMATE drives no gait, so a half-stride left in gait_state would resume after it. WALK_NN's policy moves the
        // feet under the stroke the walk before it left commanded: a stand after it stepped that stroke on from feet
        // the gait never placed, a joint by tens of degrees in a tick, so it is snapped out too and the feet ease home.
        if (!isWalkingMode(mode))
            stopLocomotionCommand(!actuated(mode) || mode == MOTION_STATE::ANIMATE || leavingPolicy);
        // WALK_NN keeps the command, and its policy moves the ride height and the feet; a stride or a posture left
        // from before it would be walked through whatever it left. The stick comes back with the next heartbeat.
        // The classic stroke WALK_NN left in gait_state is snapped out too: ramped out from the feet the policy left,
        // it took a joint past its travel at some phases of the walk before.
        if (enteringWalk) stopLocomotionCommand(leavingPolicy);
        if (mode == MOTION_STATE::DEACTIVATED) _servoController->deactivate();
        // Every servo goes limp, so the angles a client is answered with are none rather than the pose they held.
        if (deactivating) publishState();
    }

  public:
    // Adapter task. A play from any active mode borrows ANIMATE and hands the mode back when the
    // player finishes; a play while already in ANIMATE (borrowed or sticky) chains. The clip is loaded
    // before the mode changes, so a refused play leaves the robot in its mode and pose; whether the
    // borrow is granted is decided by handleInputMode. The play judges the mode the control task applied
    // last (MotionInbox::appliedMode); a stop, a pose and a lost control judge MotionInbox::animating.
    void handleAnimationCommand(AnimationCommandMsg const &c) {
        const MOTION_STATE mode = _inbox.appliedMode();
        if (!actuated(mode)) return;
        float feet[6][4];
        _inbox.feet(feet);
        if (!_animation.requestPlay(c, feet)) return;
        if (mode == MOTION_STATE::ANIMATE) return;
        EventBus<ModeMsg>::publish({MOTION_STATE::ANIMATE, ModeMsgKind::BORROW});
    }

    // Adapter task. A stop only makes sense in ANIMATE, which a play's borrow still queued is about to enter.
    void handleAnimationStop() {
        if (_inbox.animating()) _animation.requestStop();
    }

    // Adapter task, when the last client on every transport has gone. Outside ANIMATE a play may be
    // loaded with its borrow still in flight; dropping it keeps an unattended loop from starting.
    void animationControlLost() {
        if (_inbox.animating())
            _animation.controlLost();
        else
            _animation.cancelPendingPlay();
    }

    // Adapter task. Puppeteer poses apply only in ANIMATE, or once a queued borrow of it is applied.
    void handleAnimationPose(PoseMsg const &p) {
        if (_inbox.animating()) _animation.setPuppet(p);
    }

    // Adapter task: a clip, played with `values`, validated on the feet the robot stands on, as the control task noted
    // them last; the live feet the control task rewrites are never read here.
    void validateAnimation(const char *name, const anim::ParamValue *values, int count,
                           socket_message_AnimationReport &r) {
        float feet[6][4];
        _inbox.feet(feet);
        _animation.validate(name, values, count, r, feet);
    }

    // Adapter task: a joint dragged on the app's 3D model, in degrees as the robot reports its angles. It moves that
    // servo alone, in IDLE alone (MotionInbox::postJoint), from the control task's next tick. A servo that does not
    // exist or an angle that is no number is dropped here, as input from the network.
    void setJoint(int servo, float degrees) {
        if (servo < 0 || servo >= NUM_SERVO || !std::isfinite(degrees)) return;
        _inbox.postJoint(servo, degrees);
    }

    // Adapter task: a gait a client asked for, published for the control task and every client unless the robot does
    // not offer it in the crab (MotionInbox::gaitOffered). A refused one is logged and published nowhere, and the
    // control task answers it with the gait in force at its next tick. False when refused.
    bool requestGait(GaitType gait) {
        if (!_inbox.gaitOffered(gait)) {
            ESP_LOGW("MotionService", "Gait %d refused: %s", (int)gait, gaitRefusal(gait));
            _inbox.postGaitRefused();
            return false;
        }
        EventBus<GaitMsg>::publish({gait});
        return true;
    }

    // Adapter task: a stance a client asked for, taken by the control task at its next tick (handleInputStance).
    void requestStance(Stance stance) { _inbox.postStance(stance); }

    // Adapter task: the reply to the calibration page's "Centre all servos", 200 when the control task centres every
    // servo at its next tick, 409 when the robot is not idle or a mode is on its way.
    int requestCentreServos() { return _inbox.postCentreServos() ? 200 : 409; }

  private:
    // Control task, at the start of the tick after the command arrived; the dead-man's window runs from its arrival.
    void handleCommand(CommandMsg const &c, unsigned long arrivalMs) {
        lastCommandMillis = arrivalMs;
        lastCommand = c;
        commandTimedOut = false;
        const MOTION_STATE mode = motionState;
        steering = isWalkingMode(mode) && (c.lx != 0.f || c.ly != 0.f || c.rx != 0.f);
        CommandMsg clamped = c;
        clampPosture(clamped.s1, clamped.h, clamped.fd, _stance);
        // The searched gait rides at its own height, outside the grid the envelope was measured on.
        const bool tuned = mode == MOTION_STATE::WALK && gait_state.gait_type == GaitType::TUNED;
        // A crab taken during TUNED's walk selected TRI_GATE and stopped it: TUNED steps no command more, and the stick
        // and the posture wait for the swap, as a classic walk's wait for its settle.
        if (tuned && crab()) {
            lastWalkCommand_ = clamped;
            return;
        }
        // A classic walk takes its posture between steps only (settleWalkPosture); every other mode takes it now.
        if (mode != MOTION_STATE::WALK || tuned) {
            float h = c.h, fd = c.fd;
            if (mode == MOTION_STATE::WALK_NN) {
                h = clamped.h;
            } else if (!tuned) {
                // A stand takes the stance in force with its posture; every other mode keeps the feet's.
                clampStandPosture(kinematics, h, fd, mode == MOTION_STATE::STAND ? _stance : _feetStance);
            }
            _walkPostureValid = false;
            if (mode == MOTION_STATE::STAND) {
                // A walk left for STAND may still be ramping down or have feet in the air, and a stance change may
                // still be stepping; a posture taken under any of them is stepped through. takeStandPosture waits
                // until the feet are still.
                _standPosture = {0.f, h, fd};
                _standPosturePending = true;
            } else {
                _standPosturePending = false;
                if (mode != MOTION_STATE::WALK_NN) updateFeetTarget(fd, _feetStance);
                target_body_state.zm = bodyHeightMm(h);
            }
        }
        const float tiltLimit = mode == MOTION_STATE::STAND ? STAND_TILT_LIMIT_RAD : BODY_TILT_LIMIT_RAD;
        target_body_state.omega = c.ry * tiltLimit;
        switch (mode) {
            case MOTION_STATE::STAND: {
                // The body moves by the inverse of this pose (docs/conventions.md): +lx shifts it right, +ly forward,
                // +rx lowers its right side and +ry its nose.
                target_body_state.xm = -c.lx * 50.f;
                target_body_state.ym = -c.ly * 50.f;
                target_body_state.phi = -c.rx * STAND_TILT_LIMIT_RAD;
                target_gait_state.step_x = 0;
                target_gait_state.step_y = 0;
                target_gait_state.step_angle = 0;
                break;
            }
#if FT_ENABLED(USE_POLICY)
            case MOTION_STATE::WALK_NN: {
                _policy.setCommand(c);
                target_body_state.xm = target_body_state.ym = 0;
                target_body_state.phi = 0;
                break;
            }
#endif
            case MOTION_STATE::WALK: {
                // Kept whatever the gait, so a classic gait loaded later walks this stick and no older one.
                lastWalkCommand_ = clamped;
                if (tuned) {
                    // It rides at its own height and lift, so a classic walk after it cannot start in the stand's.
                    _atRest = false;
                    // The searched gait maps a velocity to stride and cadence, which were optimized together: a stride
                    // from the stick under the stride-derived cadence reproduces neither. The stick is read as a
                    // velocity over the range the search covered, forward, rightward and counter-clockwise, as
                    // classicWalkTarget signs its stroke.
                    const float cmd[3] = {c.ly * TUNED_CMD_VX_MAX, c.lx * TUNED_CMD_VY_MAX, -c.rx * TUNED_CMD_YAW_MAX};
                    float a[6];
                    tuned_gait::velocity_to_gait(cmd, a);
                    target_gait_state.step_x = a[0] * tuned_gait::STEP_XY_MM;
                    target_gait_state.step_y = a[1] * tuned_gait::STEP_XY_MM;
                    target_gait_state.step_angle = a[2] * tuned_gait::STEP_ANGLE_RAD;
                    // s1 trims the lift around the searched value: the classic walk's (s1+1)*20 tops out at 40 mm,
                    // short of the searched 68 mm.
                    target_gait_state.step_height =
                        CLIP(tuned_gait::STEP_HEIGHT_MM + c.s1 * TUNED_LIFT_TRIM_MM, tuned_gait::STEP_HEIGHT_MIN_MM,
                             tuned_gait::STEP_HEIGHT_MAX_MM);
                    target_gait_state.step_depth = tuned_gait::STEP_DEPTH_MM;
                    target_gait_state.step_speed = c.s + 1.f;
                    target_gait_state.phase_rate =
                        tuned_gait::PHASE_RATE_MIN +
                        (a[5] + 1.f) * 0.5f * (tuned_gait::PHASE_RATE_MAX - tuned_gait::PHASE_RATE_MIN);
                    target_body_state.zm = -tuned_gait::RIDE_MM;
                    std::copy(std::begin(cmd), std::end(cmd), std::begin(_tunedVelocity));
                    _tunedLogDue = true;
                } else {
                    walkClassic(clamped);
                }
                break;
            }
            default: break;
        }
    }

    // The stick passes through three clip1() stages inside velocity_to_gait plus a CLIP on lift, and
    // stride saturates at half stick, so a bench operator cannot otherwise tell a mapping that
    // saturated from a command that was ignored. Once a second is enough to read while driving.
    void logTunedCommand(const float cmd[3], const gait_state_t &g) {
        const unsigned long now = millis();
        if (now - _lastTunedLog < 1000) return;
        _lastTunedLog = now;
        ESP_LOGI("MotionService",
                 "TUNED cmd v=[%.3f %.3f %.3f] -> step x/y %.1f/%.1f angle %.3f lift %.1f rate %.2f zm %.1f", cmd[0],
                 cmd[1], cmd[2], g.step_x, g.step_y, g.step_angle, g.step_height, g.phase_rate, target_body_state.zm);
    }

    // The speed the last stick asks for, as a share of BI's top speed at the posture: AUTO's speed signal, the same
    // whichever gait walks it.
    float commandSpeed01() const { return _walkSpeed01; }

    // Schedules cannot be swapped while stepping: changing offset[] reassigns every leg's phase at once, and a leg at
    // the top of its swing in one gait is a stance leg in the next, so its foot is commanded straight down, 78 mm in a
    // single tick as measured. Retiming legs one by one is deliberately not attempted; the swap waits for a tick the
    // gait is not stepping. AUTO picked while a classic gait steps chooses from the TARGET command, so the ramp's
    // window at each start and stop is enough to choose the gait for the walk about to happen: changing gait at speed
    // needs a brief stop, and a stick pushed past the top of the gait walks at that top until the next stop
    // (autoWalkTarget).
    void updateAutoGait() {
        if (!gaitSwappable()) return;

        // A manual selection that arrived mid-stride was deferred; this is the window to honour it.
        if (_requestedGait != GaitType::AUTO) {
            if (_requestedGait == gait_state.gait_type) return;
            applyRequestedGait();
            ESP_LOGI("MotionService", "Deferred gait -> %d", (int)gait_state.gait_type);
            return;
        }

        const GaitType next = _autoGait;
        if (next == gait_state.gait_type) return;
        loadGait(next);
        if (walkPostureOf(lastWalkCommand_).climb)
            ESP_LOGI("MotionService", "Auto gait -> %d for the climb", (int)next);
        else
            ESP_LOGI("MotionService", "Auto gait -> %d at %.2f of BI's top speed", (int)next, commandSpeed01());
    }

    // A stance change steps the feet with a zero stroke, so a gait that is not commanded can still have a foot in the
    // air; a posture being settled into steps them next. Either way a swap would land under a swinging foot.
    bool gaitSwappable() const {
        return !gaitIsCommanded(gait_state) && !gait.hasPendingStanceChange() && !_postureSettling;
    }

  public:
    // imuFresh: the IMU was read on this tick, so its DMP packet and gyro rate are this tick's.
    bool updateMotion(bool imuFresh) {
        guardRoomWalk(imuFresh);
        MotionInbox::Mail mail = _inbox.take(millis());
        if (mail.sitDown || _sittingDown) sitDown(mail);
        if (mail.servoSwitch) switchServos(*mail.servoSwitch);
        if (_servoController->takeLoss()) {
            _inbox.takeOver(WalkTakeover::SERVOS);
            handleInputMode({MOTION_STATE::DEACTIVATED});
        }
        // Accepted in IDLE with no mode queued (MotionInbox::postCentreServos): before every mode taken with it.
        if (mail.centreServos) centreServos();
        _modesTaken = mail.modes;
        _gaitTaken = mail.gait;
        for (int i = 0; i < mail.modes.count; ++i) handleInputMode(mail.modes.items[i]);
        reportHandheldDriving(mail.handheldDriving);
        if (mail.gait) handleInputGait(*mail.gait);
        if (mail.stance) {
            const Stance before = _stance;
            handleInputStance(*mail.stance);
            // Said once the default stance posted for the calibration is taken, not when a client's crab replaced it.
            _crabLeftLogDue =
                std::exchange(_leavingCrab, false) && before == Stance::CRAB && _stance == Stance::DEFAULT;
        }
        leaveCrabBeyondTravel();
        // A client's gait refused on arrival is answered with the gait in force, the one this tick took included.
        if (mail.gaitRefused) EventBus<GaitMsg>::publish({_requestedGait}, _gaitSubHandle);
        if (mail.command) handleCommand(*mail.command, mail.commandMs);
        takeGoalMail(mail);
        resetCommandIfTimedOut();
        const float dt = getMotionDeltaSeconds();
        const MOTION_STATE state = motionState;
        if (mail.odometryReset) {
            _odometry.reset();
            _inbox.noteOdometry(_odometry.estimate());
            // The heading held was the old frame's.
            releaseHeading();
        }
        if (state != MOTION_STATE::WALK) releaseHeading();
        if (state != MOTION_STATE::STAND && state != MOTION_STATE::WALK) {
            _atRest = false;
            // The odometry holds its pose; whatever moves the feet meanwhile is no travel it can measure.
            _odometry.pause();
        }
        if constexpr (NEW_LEGS) {
            if (standUp(dt)) return true;
            centreInTurn(dt);
        }
        // Entering and leaving ANIMATE are handled here, once every mode the tick took is applied. An ANIMATE taken
        // out of IDLE-held angles in a tick that began in ANIMATE left it for that IDLE and enters it again: the IDLE
        // ended what ANIMATE ran, and the ease starts from the angles it holds.
        const bool animating = state == MOTION_STATE::ANIMATE;
        const bool fromHeld = animating && std::exchange(_enterFromHeld, false);
        if (_animating && (!animating || fromHeld)) _animation.reset();
        if (animating && (!_animating || fromHeld)) {
            if (fromHeld)
                _animation.enterFromJoints(msgAngles.angles, _servoController->driven(), target_body_state.zm);
            else
                _animation.enter(body_state, target_body_state.zm);
        }
        _animating = animating;
        const bool enteringIdle = state == MOTION_STATE::IDLE && !_idling;
        _idling = state == MOTION_STATE::IDLE;
        switch (state) {
            case MOTION_STATE::DEACTIVATED: return false;
            case MOTION_STATE::IDLE: driveIdleServos(mail, enteringIdle); return false;
            case MOTION_STATE::STAND: {
                body_state.xm = lerpf(body_state.xm, target_body_state.xm, smoothing_factor);
                body_state.ym = lerpf(body_state.ym, target_body_state.ym, smoothing_factor);
                approachHeight(dt);
                levelAttitude(body_state, target_body_state.phi, target_body_state.omega, _peripherals->angleX(),
                              _peripherals->angleY(), STAND_TILT_LIMIT_RAD);
                // A walk left for the stand ramps out at its own lift: another lift, a falling one above all, can leave
                // travel under the stroke still being stepped. The stand steps a stance change at its own lift.
                if (!gaitIsCommanded(gait_state)) target_gait_state.step_height = DEFAULT_STEP_HEIGHT_MM;
                takeStandPosture();
                // STAND is not stepping, so a gait selection handleInputGait deferred is taken here; leaving WALK would
                // otherwise strand it.
                updateAutoGait();
                _commandRamp.step(gait_state, target_gait_state, dt, GAIT_COMMAND_TAU_S);
                stepFeet(dt);
                noteFeetOffCrab();
                updateOdometry(dt, imuFresh);
                kinematics.inverseKinematics(body_state, msgAngles.angles);
                noteRestPosture();
                break;
            }
#if FT_ENABLED(USE_POLICY)
            case MOTION_STATE::WALK_NN: {
                // The policy owns stride, lift, cadence and ride height; it was trained with the
                // firmware's self-levelling active, so that term stays on here too.
                levelAttitude(body_state, 0.f, 0.f, _peripherals->angleX(), _peripherals->angleY());
                if (!_policy.update(_peripherals, gait, body_state, msgAngles.angles)) return false;
                kinematics.inverseKinematics(body_state, msgAngles.angles);
                break;
            }
#endif
            case MOTION_STATE::ANIMATE: {
                // tick writes the angles itself; body_state carries the absolute pose for telemetry.
                _animation.tick(dt, target_body_state.zm, body_state, msgAngles.angles);
                // Only asks: the hand-back queues behind every mode that arrived before it and is decided when
                // taken, so a mode taken first (a stop, a sticky ANIMATE) wins.
                if (_borrowedMode && !_handbackSent && !_animation.busy()) {
                    _handbackSent = true;
                    _inbox.postMode({_previousMode, ModeMsgKind::HANDBACK}, false);
                }
                break;
            }
            case MOTION_STATE::WALK: {
                body_state.xm = lerpf(body_state.xm, target_body_state.xm, smoothing_factor);
                body_state.ym = lerpf(body_state.ym, target_body_state.ym, smoothing_factor);
                approachHeight(dt);
                levelAttitude(body_state, target_body_state.phi, target_body_state.omega, _peripherals->angleX(),
                              _peripherals->angleY());
                // A walk that steps before its first classic command, TUNED's, leaves the stand's posture.
                if (gaitIsCommanded(gait_state)) _atRest = false;
                settleWalkPosture();
                slewStride(dt);
                // Before the ramp: it clears the 2 mm deadband in one tick, closing the window.
                updateAutoGait();
                if constexpr (NEW_LEGS) limitStepRate(dt);
                _commandRamp.step(gait_state, target_gait_state, dt, GAIT_COMMAND_TAU_S);
                if constexpr (NEW_LEGS) sendFeetToPosture();
                stepFeet(dt);
                noteFeetOffCrab();
                updateOdometry(dt, imuFresh);
                stepGoal(dt);
                holdHeading(dt);
                kinematics.inverseKinematics(body_state, msgAngles.angles);
                break;
            }
        }
        // TUNED's gait, walking or ramping out in a stand, and WALK_NN's policy keep the coxa travel they were searched
        // and trained in; every other pose takes the servo's own.
        const bool trained =
            state == MOTION_STATE::WALK_NN ||
            (gait_state.gait_type == GaitType::TUNED && (state == MOTION_STATE::WALK || state == MOTION_STATE::STAND));
        _coxaTravel = trained ? CoxaTravel::TRAINED : CoxaTravel::SERVO;
        return true;
    }

    // Control task, after the tick's servo write: the log lines of what the tick took from the inbox, so a slow console
    // never delays the write.
    void logMail() {
        if (_modesTaken.dropped)
            ESP_LOGW("MotionService", "%u modes dropped, the oldest, from a full queue", _modesTaken.dropped);
        for (int i = 0; i < _modesTaken.count; ++i) {
            const ModeMsg &m = _modesTaken.items[i];
            ESP_LOGI("MotionService", "Mode %d%s", (int)m.mode,
                     m.kind == ModeMsgKind::BORROW     ? " (borrow)"
                     : m.kind == ModeMsgKind::HANDBACK ? " (hand-back)"
                                                       : "");
        }
        if (_gaitTaken) ESP_LOGI("MotionService", "Gait %d", (int)*_gaitTaken);
        if (const std::optional<GaitType> refused = std::exchange(_gaitRefused, std::nullopt))
            ESP_LOGW("MotionService", "Gait %d refused: %s", (int)*refused, gaitRefusal(*refused));
        switch (std::exchange(_crabRefused, CrabRefusal::NONE)) {
            case CrabRefusal::NONE: break;
            case CrabRefusal::WALK_NN:
                ESP_LOGW("MotionService", "Crab refused: WALK_NN walks the stance it was trained on");
                break;
            case CrabRefusal::TRAVEL:
                ESP_LOGW("MotionService", "Crab refused: a corner coxa's calibration cannot turn it %.1f deg",
                         CRAB_COXA_MAX_DEG);
                break;
        }
        if (std::exchange(_crabLeftLogDue, false))
            ESP_LOGW("MotionService", "Crab left: a corner coxa's new calibration cannot turn it %.1f deg",
                     CRAB_COXA_MAX_DEG);
        if (std::exchange(_walkNnRefused, false))
            ESP_LOGW("MotionService", "WALK_NN refused: the policy walks the first robot's default stance alone");
        if (std::exchange(_predictionLogDue, false))
            ESP_LOGI("MotionService", "goal %u: rest prediction worst %lld us of %d", (unsigned)_predictionLog.id,
                     (long long)_predictionLog.worstUs, _predictionLog.count);
        if (std::exchange(_tunedLogDue, false)) logTunedCommand(_tunedVelocity, target_gait_state);
    }

    float *getAngles() { return msgAngles.angles; }
    // The servos the angles are for, a bit each; the others are not switched on yet.
    uint32_t posedServos() const { return _standUp.running() ? _standUp.servos() : ServoController::ALL_SERVOS; }
    // The coxa travel the servos hold the angles of the last pose within, and the angles IDLE then holds.
    CoxaTravel coxaTravel() const { return _coxaTravel; }

    // The locomotion command the gait eases toward, the command it walks now, the body pose the motion eases
    // toward, and the body pose and feet the last tick solved the legs for, for the virtual robot's tests.
    const gait_state_t &gaitCommand() const { return target_gait_state; }
    const gait_state_t &gaitState() const { return gait_state; }
    const BodyStateMsg &bodyCommand() const { return target_body_state; }
    const BodyStateMsg &bodyState() const { return body_state; }
    // The stance in force, and the one whose feet the gait stands on or steps to.
    Stance stance() const { return _stance; }
    Stance feetStance() const { return _feetStance; }
    // The goal the control task walks, as it last stepped it, and the stick the walk walks, a goal's included.
    const GoalController &goal() const { return _goal; }
    const CommandMsg &walkCommand() const { return lastWalkCommand_; }

    // Any task: the pose of the last tick, whole.
    OdometryEstimate odometry() const { return _inbox.odometry(); }
    // Power task: sits the robot down and switches its servos off (sitDown).
    void requestSitDown() { _inbox.postSitDown(); }

    // Any task: whether the ESP-NOW handheld drove at the start of the last tick, which the mode's report carries.
    bool handheldDriving() const { return _inbox.handheldDriving(); }
    // Any task. The control task zeroes the pose before its next update; the gyro bias stays. Refused, resetting
    // nothing, while a goal drives: the pose is its origin.
    bool resetOdometry() { return _inbox.requestOdometryReset(); }

    // Adapter task: the reply to a goal, 202 when the control task is to walk it from its next tick. A malformed goal
    // or style is 400, a robot that is neither standing nor walking 409, and so is a style judged in a stance another
    // client changed meanwhile; a style whose speed envelope is empty 422: TUNED, which has none, a gait of
    // other legs, one of the new robot's other than WALK, AUTO in the crab, or a posture none of whose cells walks the
    // goal's axes, and a goal while the handheld drives 423. The style's posture is clamped as the sliders' is, in the
    // stance selected, and its sticks are the goal's. A goal accepted while another runs replaces it. `move` is
    // MotionInbox::postGoal's, and refused with SCAN_TOO_OLD.
    static constexpr int SCAN_TOO_OLD = 408;
    int startGoal(const Goal &goal, const CommandMsg &style, GaitType gait, GoalOwner owner,
                  std::optional<RoomMove> move = std::nullopt) {
        CommandMsg s = style;
        if (!GoalController::valid(goal) || !s.sanitize() || (int)gait < 0 || gait > LAST_GAIT) return 400;
        if (!walksGoals(gait)) return 422;
        // The mode the robot reports: a script waits for the stand it asked for to be reported before it sends a goal.
        const MOTION_STATE mode = _inbox.appliedMode();
        if (mode != MOTION_STATE::STAND && mode != MOTION_STATE::WALK) return 409;
        // The goal walks the stance selected, a stance asked for before it included; postGoal refuses it if that has
        // changed by the time it is posted.
        const Stance stance = _inbox.stanceSelected();
        clampPosture(s.s1, s.h, s.fd, stance);
        if (!goalTops(goal.kind, gait, {s.s1, s.h, s.fd}, s.stride, stance).walkable()) return 422;
        // A full stick walks the gait's top speed, which the goal's speed is a share of.
        s.lx = s.ly = s.rx = s.ry = 0.f;
        s.s = 1.f;
        switch (_inbox.postGoal(goal, s, gait, stance, owner, millis(), move)) {
            case MotionInbox::GoalPost::ACCEPTED: return 202;
            case MotionInbox::GoalPost::NOT_OFFERED: return 422;
            case MotionInbox::GoalPost::STANCE_CHANGED:
            case MotionInbox::GoalPost::TAKEN_OVER: return 409;
            case MotionInbox::GoalPost::SCAN_TOO_OLD: return SCAN_TOO_OLD;
            case MotionInbox::GoalPost::HANDHELD_DRIVES: return 423;
        }
        return 423;
    }

    // Any task.
    void cancelGoal() { _inbox.cancelGoal(); }

    // Mapping task, for its walk over the map (mapping/room_walk.h): one move of it on the gait the robot starts
    // in, at the neutral posture, the end of that move, the whole walk's beginning and end, the end of the scan taken
    // in last, and what took the walk over.
    int startRoomMove(const Goal &goal, const RoomMove &move) {
        if (standingUp()) return 409;
        return startGoal(goal, {}, STARTING_GAIT, ROOM_WALK, move);
    }
    void endRoomMove() { _inbox.endRoomMove(); }
    // Any task: whether the new robot is on its way up, in a mode that says it stands or walks.
    bool standingUp() const { return _standUp.running(); }
    void beginRoomWalk(uint32_t takeovers) { _inbox.beginRoomWalk(takeovers); }
    void endRoomWalk() { _inbox.endRoomWalk(); }
    void scanTakenIn(unsigned long endedMs) { _inbox.ownerHeard(ROOM_WALK, endedMs); }
    WalkTakeovers takeovers() const { return _inbox.takeovers(); }
    // Any task: ends the walk over the map and its move.
    void takeRoomWalkOver(WalkTakeover by) { _inbox.takeOver(by); }

    // Control task, after the tick: how the body stands. None while the odometry rests, as the feet and the height are
    // then not the gait's.
    std::optional<mapping::MotionSample> bodyMotion(int64_t timeUs) const {
        const bool posed = motionState == MOTION_STATE::STAND || motionState == MOTION_STATE::WALK;
        if (!posed || _standUp.running()) return std::nullopt;
        const OdometryEstimate at = _odometry.estimate();
        float floor = body_state.feet[0][2];
        for (const auto &foot : body_state.feet) floor = std::min(floor, foot[2]);
        mapping::MotionSample sample;
        sample.timeUs = timeUs;
        sample.odometry = {at.x, at.y, at.yaw};
        _peripherals->gravityBody(sample.up);
        // zm counts downwards, and the feet are the middles of their balls.
        sample.height = (leg_clearance::RADIUS_MM[3] - body_state.zm - floor) / 1000;
        return sample;
    }

    // Adapter task: a client left. The goal it asked for ends; another client's does not.
    void clientGone(GoalOwner owner) { _inbox.clientGone(owner); }

    // Adapter task: a client sent something. A goal's owner that falls silent for OWNER_SILENCE_MS loses its goal,
    // since a closed USB serial port is not reported while the host still polls the bus.
    void ownerHeard(GoalOwner owner) { _inbox.ownerHeard(owner, millis()); }

    // Any task: the newest goal's status, one accepted but not yet taken as settling, with the pose of the last tick.
    socket_message_GoalStatus goalStatus() const { return _inbox.goalStatus(); }

    // The motion's half of a telemetry tick: what it produced and from which command and mode.
    void fillTelemetry(socket_message_TickSample &tick) const {
        std::copy(std::begin(msgAngles.angles), std::end(msgAngles.angles), tick.angles);
        const CommandMsg &c = lastCommand;
        const float command[9] = {c.lx, c.ly, c.rx, c.ry, c.h, c.s, c.s1, c.fd, c.stride};
        std::copy(std::begin(command), std::end(command), tick.command);
        tick.command_age_ms = lastCommandMillis == 0 ? 0 : millis() - lastCommandMillis;
        tick.link_lost = commandTimedOut;
        tick.mode = static_cast<uint32_t>(motionState);
        // The morph changes gait under the schedule loaded at the last stop, which says what it walked then.
        tick.gait = static_cast<uint32_t>(_morph.running() ? _morph.label() : gait_state.gait_type);
        const OdometryEstimate odometry = _odometry.estimate();
        tick.odom_x = odometry.x;
        tick.odom_y = odometry.y;
        tick.odom_yaw = odometry.yaw;
        tick.odom_kinematic_yaw = odometry.kinematicYaw;
        tick.odom_distance = odometry.distance;
    }

    // The angles with the servos the controller has driven by no pulse since the boards woke marked limp.
    void publishState() {
        msgAngles.limp = ~_servoController->driven() & ((1u << NUM_SERVO) - 1);
        EventBus<ServoAnglesMsg>::publish(msgAngles);
    }

  private:
    ServoController *_servoController;
    Peripherals *_peripherals;
    EventBus<CommandMsg>::Handle _cmdSubHandle;
    EventBus<ModeMsg>::Handle _modeSubHandle;
    EventBus<GaitMsg>::Handle _gaitSubHandle;
    EventBus<ServoStateMsg>::Handle _servoSwitchSubHandle;
    Kinematics kinematics;
    GaitController gait;
    // AUTO's walk, which changes gait while walking; it steps the feet from a standstill until the walk stops.
    GaitMorph _morph;
    auto_morph::Planner _autoPlanner;
#if FT_ENABLED(USE_POLICY)
    PolicyRunner _policy;
#endif
    AnimationRunner _animation;
    MOTION_STATE _previousMode = MOTION_STATE::STAND;
    bool _borrowedMode = false;
    // Control task: the stance in force, published, the stance whose feet the gait stands on or steps to
    // (updateFeetTarget), and whether the feet stand on the crab's or step from them.
    Stance _stance = Stance::DEFAULT;
    Stance _feetStance = Stance::DEFAULT;
    bool _crabFeet = false;
    bool _handbackSent = false; // a hand-back is queued; cleared by any mode taken
    bool _animating = false;    // control task only: whether the last tick ran ANIMATE
    bool _idling = false;       // control task only: whether the last tick ran IDLE
    bool _idleHeld = false; // control task only: IDLE holds servos at a pose no motion set, written there or ANIMATE's
    bool _enterFromHeld = false; // control task only: ANIMATE is entered from such an IDLE
    bool _sittingDown = false;
    unsigned long _sitDownSince = 0;
    StandUp _standUp;               // control task
    ServosInTurn _centring;         // control task
    bool _handheldReported = false; // control task only: whether the handheld drove, as last reported

    BodyStateMsg body_state = {0, 0, 0, 0, 0, 0};
    BodyStateMsg target_body_state = {0, 0, 0, 0, 0, 0};
    static constexpr float DEFAULT_STEP_HEIGHT_MM = 15.f;
    static constexpr float DEFAULT_STEP_DEPTH = 0.002f;
    gait_state_t gait_state = {
        DEFAULT_STEP_HEIGHT_MM,  0, 0, 0, 1, DEFAULT_STEP_DEPTH, default_stand_frac, STARTING_GAIT,
        {0, 0.5, 0, 0.5, 0, 0.5}};
    // The command gait_state eases toward every tick (_commandRamp).
    gait_state_t target_gait_state = gait_state;
    GaitCommandRamp _commandRamp; // control task
    FusedOdometry _odometry;      // control task
    HeadingHold _headingHold;     // control task
    float _headingTurn = 0;       // control task: the turn stick the hold adds to the client's walk

    // Control task: of WALK and each gait after it, each kept from one walk to the next.
    std::array<StepRateLimit, static_cast<size_t>(LAST_GAIT) - static_cast<size_t>(GaitType::WALK) + 1> _stepRates {};

    // What the other tasks post for the control task to take. A goal is asked for on an adapter task and walked by the
    // control task; whoever ends it early, on any task, asks the control task to through the inbox.
    MotionInbox _inbox;
    // Control task: the goal taken, and how far it got.
    MotionInbox::GoalRequest _goalTaken {};
    GoalController _goal;
    GoalState _goalState = GoalState::IDLE;
    bool _goalStyleTaken = false; // its posture and gait were handed to the walk
    bool _goalStarted = false;    // _goal walks it
    unsigned long _goalTakenMs = 0;
    socket_message_GoalStatus _goalReported = socket_message_GoalStatus_init_zero;
    static constexpr int GOAL_STATUS_STEPS = 20; // a push every 5 % of progress
    // A goal takes its posture and gait in a few seconds; one still waiting after this never will.
    static constexpr unsigned long GOAL_START_TIMEOUT_MS = 10000;
    // The period a stop is stepped ahead at to predict where it comes to rest, four control ticks, and the longest stop
    // it follows. Stepped at the control period, at four times the cost, the prediction made as the sticks centre lands
    // within 0.02 mm of where the virtual robot settles, and its fused heading within 0.5 deg, as it fuses no gyro (the
    // feet's own heading within 0.12 deg); at four ticks it is within 4.4 mm and 2.3 deg, and each of 21 forward goals
    // and 21 turns per classic gait at full and half speed still ends in one pass (2026-11-03). A prediction costs
    // 13-14 us on average on the host built with -O2, and 43 us in the native tests' unoptimised build; the ESP32-S3's
    // is logged as each goal ends.
    static constexpr float STOP_PREDICTION_DT_S = 0.02f;
    static constexpr int STOP_PREDICTION_STEPS = 100;
    // A goal predicts its rest and steers every GOAL_PERIOD_TICKS control ticks, the period the stop is stepped at. On
    // the virtual robot's 21+21 sweep every goal still ends in one pass, within 3.4 mm and 1.9 deg against 2.5 mm and
    // 1.2 deg steered every tick (2026-11-03); steered every tick on the last rest carried along by the odometry, two
    // turns took a second pass (2026-10-30), as each new prediction jumps the carried rest by its error.
    static constexpr int GOAL_PERIOD_TICKS = 4;
    int _goalTicks = 0;
    float _goalDt = 0;
    // The worst rest prediction of the goal in progress and how many it made, logged once after the servo write of
    // the tick it ends on. They are latched with the goal's id as it ends, since a goal that replaces it is taken on
    // the same tick, before the log.
    struct PredictionLog {
        uint32_t id = 0;
        int64_t worstUs = 0;
        int count = 0;
    };
    int64_t _predictionWorstUs = 0;
    int _predictions = 0;
    bool _predictionPending = false, _predictionLogDue = false;
    PredictionLog _predictionLog;

    static constexpr float smoothing_factor = BODY_SMOOTHING;
    // Ramp time constant for the locomotion command: ~0.45 s to settle. Slow enough that a slammed
    // stick does not jerk the stride, fast enough that the robot still feels directly driven.
    static constexpr float GAIT_COMMAND_TAU_S = 0.15f;
    static_assert(GoalController::RAMP_TAU_S == GAIT_COMMAND_TAU_S, "a goal predicts its stop from this ramp");
    static constexpr unsigned long COMMAND_TIMEOUT_MS = 2000;
    // A walking robot covers ~0.9 m in COMMAND_TIMEOUT_MS. While a stick drives locomotion the
    // senders repeat it (app heartbeat 200 ms, ESP-NOW controller 50 Hz), so silence for three
    // heartbeats means the link is gone and the robot must stop walking.
    static constexpr unsigned long STEERING_TIMEOUT_MS = 600;
    static constexpr unsigned long SIT_DOWN_MS = 4000;
    static_assert(MotionInbox::HANDHELD_PRIORITY_MS == STEERING_TIMEOUT_MS,
                  "the handheld drives for as long as the walk obeys its last stick");
    static_assert(MotionInbox::CLIENT_IN_FORCE_MS == COMMAND_TIMEOUT_MS,
                  "a client's command is in force for as long as the dead-man obeys any command");

    float default_feet_pos[6][4];

    GaitType _requestedGait = STARTING_GAIT;
    // The last WALK stick, posture clamped, its share of BI's top speed and the gait AUTO picks for it; all are
    // cleared when the locomotion command stops.
    CommandMsg lastWalkCommand_ {};
    float _walkSpeed01 = 0.f;
    // The stride the classic walk walks, slewed toward the commanded one (slewStride).
    float _stride = 0.f;
    static constexpr float STRIDE_SLEW_PER_S = 1.0f;
    GaitType _autoGait = GaitType::RIPPLE;
    struct Posture {
        float s1, h, fd;
        // The climb walk's one posture (gait_climb.h): its lift on its body over its stance, whatever s1, h and fd say.
        bool climb = false;
    };
    // The posture and stance the classic walk stands in, valid once it was taken between steps (settleWalkPosture) or
    // from the stand the walk was entered from (takeRestPosture).
    Posture _walkPosture {};
    Stance _walkStance = Stance::DEFAULT;
    bool _walkPostureValid = false;
    // The posture of a stand at rest, its lift as an s1, for a walk entered next: the targets the stand holds. Anything
    // that moves the robot in WALK before the first classic command takes it consumes it (clears _atRest).
    Posture _restPosture {};
    Stance _restStance = Stance::DEFAULT;
    bool _atRest = false;
    // A posture is waiting for the gait to stop, then for the robot to settle; the walk is held at zero meanwhile.
    bool _posturePending = false;
    bool _postureSettling = false;
    bool _feetWait = false; // the new robot's posture is taken and its feet not sent there yet
    // The stand posture last commanded, waiting until the feet are still (takeStandPosture).
    Posture _standPosture {};
    bool _standPosturePending = false;
    enum class SettleStage : uint8_t { LOWER_LIFT, MOVE, RAISE_LIFT };
    SettleStage _settleStage = SettleStage::LOWER_LIFT; // control task, while settling
    bool _heightAfterStance = false;                    // control task: the body height waits for the stance
    float _feetDistance = 0.f;                          // the stance last commanded, as its fd
    // A posture change below this, per slider, is not worth a stop and is not taken while walking.
    static constexpr float POSTURE_DEADBAND = 1.f / 32.f;
    static constexpr float POSTURE_SETTLED_MM = 0.5f;
    // Past the stance change's own end, which is anywhere within 0.5 mm of its target (hasPendingStanceChange).
    static constexpr float FEET_AT_REST_MM = 1.0f;
    MOTION_STATE motionState = MOTION_STATE::DEACTIVATED;
    unsigned long lastCommandMillis = 0;
    unsigned long lastMotionMicros = 0;
    unsigned long _lastTunedLog = 0;
    // The modes and the gait the tick took, and the velocity the last TUNED command asked for, logged after its servo
    // write.
    MotionInbox::Modes _modesTaken;
    std::optional<GaitType> _gaitTaken;
    // Refused this tick, logged after its servo write.
    std::optional<GaitType> _gaitRefused;
    enum class CrabRefusal : uint8_t { NONE, WALK_NN, TRAVEL };
    CrabRefusal _crabRefused = CrabRefusal::NONE;
    bool _leavingCrab = false; // the default stance is posted for a crab its calibration no longer reaches
    bool _crabLeftLogDue = false;
    float _crabRestCoxas[6] = {}; // crabRestCoxas'
    bool _walkNnRefused = false;
    float _tunedVelocity[3] = {0.f, 0.f, 0.f};
    bool _tunedLogDue = false;
    // The dead-man stop is in force: it fired, and no command or goal has come since.
    bool commandTimedOut = false;
    bool steering = false;
    // The last command taken, for the telemetry.
    CommandMsg lastCommand {};

    ServoAnglesMsg msgAngles = {.angles = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}, .limp = 0};
    CoxaTravel _coxaTravel = CoxaTravel::SERVO;

  public:
    // Any task: the mode the control task applied last, the one the robot reports.
    MOTION_STATE appliedMode() const { return _inbox.appliedMode(); }

    // Adapter task. Lying on its belly with the legs limp or folded, in the mode the control task applied last: still
    // enough to calibrate the IMU against.
    bool resting() const {
        const MOTION_STATE mode = _inbox.appliedMode();
        return mode == MOTION_STATE::DEACTIVATED || mode == MOTION_STATE::IDLE;
    }

  private:
    static bool isWalkingMode(MOTION_STATE mode) { return mode == MOTION_STATE::WALK || mode == MOTION_STATE::WALK_NN; }

    // Control task: AUTO walks on the morph from a standstill in the default stance, off the climb, until its walk
    // stops; every other walk, a stance change and the ease home after any walk step on the classic gait.
    void stepFeet(float dt) {
        if (!gaitIsCommanded(gait_state)) _morph.stop();
        const bool starts = !_morph.running() && gaitIsCommanded(gait_state) && motionState == MOTION_STATE::WALK &&
                            _requestedGait == GaitType::AUTO && _stance == Stance::DEFAULT &&
                            !walkPostureOf(lastWalkCommand_).climb && !gait.cycling() && !gait.hasPendingStanceChange();
        if (_morph.running() || starts)
            _morph.step(gait_state, body_state, default_feet_pos, dt);
        else
            gait.step(gait_state, body_state, dt);
    }

    // The curve pushes the foot down where the tuned dip draws it up.
    static float newLegStepDepth(GaitType gait) { return -newLegGait(gait).dip; }

    // Only safe while the gait is not stepping.
    void loadGait(GaitType next) {
        // The searched gait rides at its own height and lift, so the classic walk's posture is unknown either side.
        if ((next == GaitType::TUNED) != (gait_state.gait_type == GaitType::TUNED)) {
            forgetWalkPosture();
            _atRest = false;
        }
        gait_state.gait_type = next;
        gait.setGait(gait_state);
        // The schedule switches outright; only the command eases. Keep the target's identity fields
        // in step so a later ramp never reads a stale gait.
        target_gait_state.gait_type = gait_state.gait_type;
        target_gait_state.stand_frac = gait_state.stand_frac;
        for (int i = 0; i < 6; i++) target_gait_state.offset[i] = gait_state.offset[i];
        if (NEW_LEGS) target_gait_state.step_depth = newLegStepDepth(next);
        // Top speeds differ several times between gaits, so a held stick's stroke and cadence are the
        // new gait's from this tick on, not from the next command.
        applyWalkTarget();
    }

    // The classic gaits' stroke and cadence for the last stick, from the speed envelope at the posture in effect. A
    // posture further than POSTURE_DEADBAND from that one is never walked into: the parts of a posture arrive at their
    // own rates (the height in a tenth of a second, the stance only swing by swing), and the mixed postures between
    // can leave the joints' travel. So the walk stops, settleWalkPosture takes the new posture once the gait is still,
    // and the walk resumes once the robot has settled into it.
    void applyWalkTarget() {
        if (motionState != MOTION_STATE::WALK || gait_state.gait_type == GaitType::TUNED) return;
        const CommandMsg &c = lastWalkCommand_;
        if (!_walkPostureValid || postureOffset(c) > POSTURE_DEADBAND || _walkStance != _stance) _posturePending = true;
        // The new robot stops by itself for another gait, takes it standing (updateAutoGait) and walks on. The first
        // one walks on until its stick centres.
        const bool awaitsGait = NEW_LEGS && _requestedGait != gait_state.gait_type;
        const bool held = _posturePending || _postureSettling || awaitsGait;
        const Posture p = held ? walkPostureOf(c) : _walkPosture;
        // Not held, the walk stands in the stance in force (_walkStance is _stance).
        const Stance stance = _stance;
        // Held, the stick still tells AUTO how fast the walk will be, so the gait is chosen while the walk waits.
        const float stride = _stride;
        // A dead-man or a stop clears the command and with it the hold, before holdHeading lets its turn go.
        const float rx = c.holdHeading ? c.rx + _headingTurn : c.rx;
        WalkTarget w {};
        if (NEW_LEGS) {
            w = newLegWalkTarget(newLegGait(gait_state.gait_type), c.lx, c.ly, rx, slowing(c.s, stepRateShare()));
        } else if (p.climb) {
            // AUTO climbs on WAVE, the gait that stands on the most feet; no goal climbs (takeGoalStyle).
            _walkSpeed01 = 0.f;
            _autoGait = GaitType::WAVE;
            w = climbWalkTarget(gait_state.gait_type, c.lx, c.ly, rx, c.s, stride);
        } else {
            const AutoDemand demand = autoDemand(c.lx, c.ly, rx, c.s, p.s1, p.h, p.fd, stride);
            _walkSpeed01 = demand.speed01;
            // A goal walking its sticks strides no further than what remains of it; a client's walk keeps its stride.
            const bool capped = _goalStarted && goalActive() && _inbox.goalDrives();
            const StrokeCap cap = capped ? _goal.strokeCap() : StrokeCap {};
            // AUTO picked on a classic gait already stepping walks it on until it stops (stepFeet), and a classic gait
            // picked on the morph walks AUTO on until it stops: the classic stroke on the morph's last plan would walk
            // BI's two feet at any speed the stick asks. A centred stick stops the morph on the plan it walked: a plan
            // for no speed has no stroke for the feet still stepping.
            if (_morph.running() || (_requestedGait == GaitType::AUTO && !gait.cycling())) {
                if (demand.speed01 > 0.f) {
                    auto_morph::Plan plan = _autoPlanner.plan(demand, c.lx, c.ly, rx, p.s1, p.h, p.fd, stride);
                    if (capped) plan = auto_morph::withStrokeCap(plan, cap.axis, cap.limit, p.s1, p.h, p.fd);
                    _morph.setPlan(plan);
                    _autoGait = plan.label;
                    w = plan.walk;
                }
            } else {
                _autoGait = selectAutoGait(demand, gait_state.gait_type, p.s1, p.h, p.fd, stride);
                w = _requestedGait == GaitType::AUTO
                        ? autoWalkTarget(gait_state.gait_type, demand, c.lx, c.ly, rx, p.s1, p.h, p.fd, stride)
                        : classicWalkTarget(gait_state.gait_type, c.lx, c.ly, rx, c.s, p.s1, p.h, p.fd, stride, stance);
                if (capped) w = withStrokeCap(gait_state.gait_type, w, cap.axis, cap.limit, p.s1, p.h, p.fd, stance);
            }
        }
        target_gait_state.step_x = held ? 0.f : w.stepX;
        target_gait_state.step_y = held ? 0.f : w.stepY;
        target_gait_state.step_angle = held ? 0.f : w.stepAngle;
        target_gait_state.phase_rate = held ? 0.f : w.phaseRate;
    }

    // Control task: the share of its step rate the gait walked now may take, 1 where nothing measures the currents.
    float stepRateShare() const {
        return NEW_LEGS && _servoController->limitsLoad() ? _stepRates[stepRateOf(gait_state.gait_type)].share() : 1.f;
    }

    static size_t stepRateOf(GaitType gait) { return static_cast<size_t>(gait) - static_cast<size_t>(GaitType::WALK); }

    // Control task, WALK, on the new robot.
    void limitStepRate(float dt) {
        const std::optional<ServoLoad> load = _servoController->takeLoad();
        if (!_servoController->limitsLoad() || !gaitIsCommanded(gait_state)) return;
        const float before = stepRateShare();
        _stepRates[stepRateOf(gait_state.gait_type)].stepped(load, 2.f * gait_state.phase_rate * dt, dt);
        if (stepRateShare() != before) applyWalkTarget();
    }

    // Control task, IDLE, after the tick's modes and the centring before them: the joints dragged while the robot
    // idled. A joint writes its own servo alone, so every other servo holds the pulse it had when the motion stopped,
    // or stays limp; a joint posted before a mode leaving IDLE was applied never gets here. The angles the servos hold,
    // within travel as the controller held the motion's last pose, are published on entering IDLE and after each tick
    // that writes, as the app's 3D view draws them, and never on a timer. A joint that would bring two legs within
    // LEG_CLEARANCE_MM (leg_clearance.h), or a pair already within it any closer, pair by pair, judged
    // against the angles held with the joints written before it, is refused (keepsLegsApart): its servo keeps its
    // angle, and the angles held are published so a client that drew the drag sees it undone.
    void driveIdleServos(const MotionInbox::Mail &mail, bool entering) {
        if (entering)
            for (int servo = 0; servo < NUM_SERVO; ++servo)
                msgAngles.angles[servo] = _servoController->withinTravel(servo, msgAngles.angles[servo], _coxaTravel);
        bool written = false, refused = false;
        for (int servo = 0; servo < NUM_SERVO; ++servo) {
            if (!(mail.joints.servos & (1u << servo))) continue;
            float pose[NUM_SERVO];
            std::copy_n(msgAngles.angles, NUM_SERVO, pose);
            pose[servo] = _servoController->withinTravel(servo, mail.joints.degrees[servo]);
            if (!keepsLegsApart(msgAngles.angles, pose)) {
                refused = true;
                continue;
            }
            _servoController->setJointAngle(servo, mail.joints.degrees[servo]);
            msgAngles.angles[servo] = pose[servo];
            written = true;
        }
        if (written) {
            _coxaTravel = CoxaTravel::SERVO;
            holdIdle();
        }
        if (entering || written || refused) publishState();
    }

    // Control task, IDLE, before the tick's modes: every servo to its centre pulse, published as the centre pose; on
    // the new robot one after another, over the ticks that follow (centreInTurn).
    void centreServos() {
        if constexpr (NEW_LEGS) {
            _centring.begin();
            centre(_centring.started());
        } else {
            centre(ServoController::ALL_SERVOS);
        }
    }

    void centre(uint32_t servos) {
        _servoController->setCenterPwm(servos);
        for (int servo = 0; servo < NUM_SERVO; ++servo)
            if (servos & (1u << servo)) msgAngles.angles[servo] = _servoController->centreAngle(servo);
        holdIdle();
        publishState();
    }

    // Control task, the new robot, every tick: a centring goes on while the robot idles and no servo it has moved went
    // limp, and is over otherwise. A joint dragged meanwhile is centred when its turn comes.
    void centreInTurn(float dt) {
        if (!_centring.running()) return;
        const uint32_t before = _centring.started();
        if (motionState != MOTION_STATE::IDLE || (before & ~_servoController->driven())) {
            _centring.end();
            return;
        }
        _centring.step(dt);
        if (const uint32_t next = _centring.started() & ~before) centre(next);
        if (_centring.started() == ServoController::ALL_SERVOS) _centring.end();
    }

    // Control task, at the start of each tick from the power task's request until the servos are off: a stand is
    // lowered as far as the stance allows, then the servos go limp, and at the latest after SIT_DOWN_MS. A client's
    // stop is heard meanwhile, and the gait it asked for is kept, but nothing else. IDLE drives no pose to lower, so it
    // ends at once.
    void sitDown(MotionInbox::Mail &mail) {
        const bool stop = std::any_of(mail.modes.items, mail.modes.items + mail.modes.count, [](const ModeMsg &m) {
            return m.kind == ModeMsgKind::REQUEST && m.mode == MOTION_STATE::DEACTIVATED;
        });
        const bool handback = std::any_of(mail.modes.items, mail.modes.items + mail.modes.count,
                                          [](const ModeMsg &m) { return m.kind == ModeMsgKind::HANDBACK; });
        const bool begins = !std::exchange(_sittingDown, true);
        bool lying = false;
        if (begins) {
            _sitDownSince = millis();
            lying = _standUp.lying();
            if (_standUp.running()) target_body_state.zm = body_state.zm; // lowered from the height it reached
            _standUp.end();
        }
        const bool down = motionState == MOTION_STATE::STAND && !begins && !_standPosturePending &&
                          std::fabs(body_state.zm - target_body_state.zm) < 1.f;

        MotionInbox::Mail own;
        own.goal = mail.goal; // answered as cancelled
        own.goalCancelled = mail.goalCancelled || mail.goal;
        own.gait = mail.gait; // its request was published
        own.gaitRefused = mail.gaitRefused;
        own.handheldDriving = mail.handheldDriving;
        own.goalDriveEnded = mail.goalDriveEnded;
        const bool limp = NEW_LEGS && _servoController->driven() == 0;
        if (stop || down || limp || lying || !actuated(motionState) || millis() - _sitDownSince >= SIT_DOWN_MS) {
            own.modes.items[own.modes.count++] = {MOTION_STATE::DEACTIVATED};
            _sittingDown = false;
        } else {
            if (begins) own.modes.items[own.modes.count++] = {MOTION_STATE::STAND};
            if (handback) own.modes.items[own.modes.count++] = {_previousMode, ModeMsgKind::HANDBACK};
            CommandMsg low = {};
            low.h = 1.f; // moves the feet up to the body
            own.command = low;
            own.commandMs = millis();
        }
        mail = own;
    }

    // Control task, the new robot, in a mode that poses the legs: true while it stands up (stand_up.h), which it does
    // whenever a servo is limp. The mode takes over from the neutral stand once it is up, with what arrived meanwhile;
    // until then no gait, goal or animation is stepped. IDLE holds a rise whose servos are all driven, and the mode
    // after it goes on with it unless a joint was dragged, which ANIMATE eases home; before that the rise is over.
    bool standUp(float dt) {
        const uint32_t limp = ServoController::ALL_SERVOS & ~_servoController->driven();
        if (!actuated(motionState)) {
            if (limp) _standUp.end();
            return false;
        }
        if (limp && (!_standUp.running() || (limp & _standUp.servos())))
            beginStandUp();
        else if (!limp && _enterFromHeld)
            _standUp.end();
        else if (_standUp.running())
            _standUp.step(dt);
        if (!_standUp.running()) return false;
        _idling = false;
        _odometry.pause();
        body_state.zm = _standUp.below();
        kinematics.inverseKinematics(body_state, msgAngles.angles);
        for (int leg = 0; leg < 6; ++leg) msgAngles.angles[leg * 3 + 1] = _standUp.femur(msgAngles.angles[leg * 3 + 1]);
        _coxaTravel = CoxaTravel::SERVO;
        return true;
    }

    // Control task: every tick until the first servo is driven. Limp legs ended whatever they were doing: a goal under
    // way, which can no longer tell how far it got, a clip, and the stride they were in.
    void beginStandUp() {
        _standUp.begin();
        // After it, so a walk over the map asked for before it is over, and one asked for from here on is refused.
        _inbox.takeOver(WalkTakeover::SERVOS);
        _enterFromHeld = false; // from no pose the servos hold
        if (goalActive() && _goalStarted) {
            cancelGoalTaken();
            releaseGoalWalk();
        }
        if (std::exchange(_animating, false)) _animation.reset();
        gait_state.step_x = gait_state.step_y = gait_state.step_angle = gait_state.phase_rate = 0;
        updateFeetTarget(0, Stance::DEFAULT);
        gait.snapDefaultFootTarget(default_feet_pos);
        body_state = {};
        body_state.updateFeet(default_feet_pos);
        target_body_state.zm = 0;
        _atRest = false;
        forgetWalkPosture();
        applyWalkTarget();
    }

    // Control task, before the tick's modes: the servo page's switch, in any mode. The boards sleep, or wake with every
    // channel off, and the angles are published with the servos that leaves limp.
    void switchServos(bool on) {
        if (on)
            _servoController->activate();
        else
            _servoController->deactivate();
        publishState();
    }

    // Control task, IDLE: the servos hold a pose IDLE wrote, so a mode leaving it eases out of it.
    void holdIdle() {
        _idleHeld = true;
        noteModeState();
    }

    // Control task: the arbiter's state, for the decisions taken on arrival (MotionInbox::postMode).
    void noteModeState() { _inbox.noteMode({motionState, _borrowedMode, _previousMode, _idleHeld}); }

    // Control task, WALK. A stride change is a change of the walk, not of its posture, so it never pauses the walk; but
    // the command ramp alone eases a stroke change fast enough to move a joint up to 5.5 deg in a tick, past the
    // servo's 3.75. Slewed at STRIDE_SLEW_PER_S, the walk passes only through strides it could walk steadily, and peaks
    // as a steady walk does. A gait at rest takes the stride at once, since no foot moves with it.
    void slewStride(float dt) {
        const float commanded = lastWalkCommand_.stride;
        const float current = _stride;
        if (current == commanded) return;
        const float step = STRIDE_SLEW_PER_S * dt;
        _stride = gaitIsCommanded(gait_state) ? std::clamp(commanded, current - step, current + step) : commanded;
        applyWalkTarget();
    }

    float postureOffset(const CommandMsg &c) const {
        const Posture p = walkPostureOf(c);
        if (p.climb != _walkPosture.climb) return INFINITY;
        return std::max(
            {std::fabs(p.s1 - _walkPosture.s1), std::fabs(p.h - _walkPosture.h), std::fabs(p.fd - _walkPosture.fd)});
    }

    // The posture a classic walk on the command stands in: the climb's in the default stance, the sliders' otherwise.
    // The climb's s1 is the classic envelope's top lift, which no lookup reads (applyWalkTarget, walkLiftMm). A gait of
    // the new robot stands in its own, whatever the sliders say.
    Posture walkPostureOf(const CommandMsg &c) const {
        if constexpr (NEW_LEGS) {
            const new_leg_gaits::Gait &own = newLegGait(gait_state.gait_type);
            return {own.lift / 20.f - 1.f, newLegBodyHeight(own), newLegFeetDistance(own)};
        }
        if (c.climb && _stance == Stance::DEFAULT)
            return {1.f, gait_climb::BODY_HEIGHT, gait_climb::FEET_DISTANCE, true};
        return {c.s1, c.h, c.fd};
    }

    // The lift a classic walk steps at in the posture.
    static float walkLiftMm(const Posture &p) { return p.climb ? gait_climb::LIFT_MM : (p.s1 + 1.f) * 20.f; }

    // The new robot's gaits stand up to 37 mm above its stand. Approached by the smoothing alone, that starts at 440
    // mm/s and drives twelve loaded servos at their stall current at once, which trips the overload alarm at a stall
    // of 1.6 A.
    static constexpr float NEW_LEGS_LIFT_MM_S = 60;
    void approachHeight(float dt) {
        const float now = body_state.zm, most = NEW_LEGS_LIFT_MM_S * dt;
        body_state.zm = lerpf(now, target_body_state.zm, smoothing_factor);
        if constexpr (NEW_LEGS) body_state.zm = std::clamp(body_state.zm, now - most, now + most);
    }

    // Control task, WALK, the new robot. From rest a gait takes its feet, height and lift all at once and walks into
    // them: the swings of its first cycle bring the feet to their places while the body rises. With the stick centred
    // the robot steps to them on the spot, and a stick pushed meanwhile waits for that, since the walk's schedule is
    // another.
    void takeGaitPosture() {
        if (_posturePending && !gaitIsCommanded(gait_state) && feetAtRest()) {
            _posturePending = false;
            _walkPosture = walkPostureOf(lastWalkCommand_);
            _walkStance = _stance;
            _walkPostureValid = true;
            target_body_state.zm = bodyHeightMm(_walkPosture.h);
            target_gait_state.step_height = walkLiftMm(_walkPosture);
            _feetWait = true;
            applyWalkTarget();
        } else if (_postureSettling && feetAtRest()) {
            _postureSettling = false;
            applyWalkTarget();
        }
    }

    // Control task, WALK, the new robot, after the command ramp: the feet of the posture taken, once the walk steps.
    // The ramp takes a few ticks to the first step of a short stroke, and feet sent off before it would begin a step on
    // the spot, in another leg order than the walk's.
    void sendFeetToPosture() {
        const bool walks = gaitIsCommanded(gait_state);
        if (!_feetWait || (!walks && gaitIsCommanded(target_gait_state))) return;
        _feetWait = false;
        _postureSettling = !walks;
        updateFeetTarget(_walkPosture.fd, _walkStance);
    }

    // Control task, classic walk. Takes a pending posture once the gait has stopped stepping, as a stand takes one,
    // and releases the walk once the robot has settled into it. Each stage waits for the one before to arrive:
    // - the lift comes down to the stand's, since the walk's own, up to 40 mm or the climb's higher LIFT_MM, leaves
    //   the femur's travel when the stance is stepped into;
    // - the stance and the body height move, the stance stepped at the lower of the two heights, since a foot lifted
    //   under a raised body leaves it too: a body going up waits for the stance, one going down leads it, unless the
    //   legs could not stand through that order;
    // - the lift goes up to the walk's.
    void settleWalkPosture() {
        if constexpr (NEW_LEGS) return takeGaitPosture();
        if (gait_state.gait_type == GaitType::TUNED) return;
        if (_posturePending && !gaitIsCommanded(gait_state)) {
            // Settling holds the walk at zero throughout (applyWalkTarget).
            _postureSettling = true;
            _posturePending = false;
            _walkPosture = walkPostureOf(lastWalkCommand_);
            _walkStance = _stance;
            _walkPostureValid = true;
            _settleStage = SettleStage::LOWER_LIFT;
            target_gait_state.step_height = DEFAULT_STEP_HEIGHT_MM;
        }
        if (!_postureSettling) return;
        switch (_settleStage) {
            case SettleStage::LOWER_LIFT: {
                // A stance retargeted mid-swing moves the swinging foot's anchor in one tick.
                if (!liftArrived() || !feetAtRest()) return;
                const float heldHeight = target_body_state.zm / bodyHeightMm(1.f);
                _heightAfterStance = _walkPosture.h > heldHeight;
                if (!(_heightAfterStance ? standFeasible(kinematics, heldHeight, _walkPosture.fd, _walkStance)
                                         : standFeasible(kinematics, _walkPosture.h, _feetDistance, _feetStance)))
                    _heightAfterStance = !_heightAfterStance;
                if (!_heightAfterStance) target_body_state.zm = bodyHeightMm(_walkPosture.h);
                updateFeetTarget(_walkPosture.fd, _walkStance);
                _settleStage = SettleStage::MOVE;
                return;
            }
            case SettleStage::MOVE: {
                if (std::fabs(body_state.zm - target_body_state.zm) >= POSTURE_SETTLED_MM || !feetAtRest()) return;
                if (_heightAfterStance) {
                    _heightAfterStance = false;
                    target_body_state.zm = bodyHeightMm(_walkPosture.h);
                    return;
                }
                target_gait_state.step_height = walkLiftMm(_walkPosture);
                _settleStage = SettleStage::RAISE_LIFT;
                return;
            }
            case SettleStage::RAISE_LIFT: {
                if (!liftArrived()) return;
                _postureSettling = false;
                applyWalkTarget();
                return;
            }
        }
    }

    struct GoalTops {
        float speed, turn; // mm/s and rad/s: what a full stick walks at the posture
        bool walkable() const { return speed > 0.f && turn > 0.f; }
    };

    // AUTO's is the speed its stick scale's span takes to (auto_morph::StickScale), in the default stance, the one it
    // walks: a goal slows and stops on the stick's run below the gap, where it walks in proportion to the stick. A
    // sideways goal's stick is the lateral one. TUNED has no envelope.
    static GoalTops goalTops(GoalKind kind, GaitType gait, const Posture &p, float stride, Stance stance) {
        if constexpr (NEW_LEGS) {
            const new_leg_gaits::Gait &own = newLegGait(gait);
            return {own.stroke * own.cadence / own.duty, own.turnStroke * own.cadence / own.duty};
        }
        const auto top = [&](int axis) {
            const float v =
                envelopeAt(gait == GaitType::AUTO ? GaitType::BI_GATE : gait, axis, p.s1, p.h, p.fd, stride, stance)
                    .vMax;
            if (gait != GaitType::AUTO || v <= 0.f) return v;
            const float tri = envelopeAt(GaitType::TRI_GATE, axis, p.s1, p.h, p.fd, stride, stance).vMax;
            return auto_morph::StickScale(tri / v).span() * v;
        };
        return {top(kind == GoalKind::SIDEWAYS ? 1 : 0), top(2)};
    }

    static void setPose(socket_message_GoalStatus &s, const OdometryEstimate &pose) {
        s.x = pose.x;
        s.y = pose.y;
        s.yaw = pose.yaw;
    }

    // A walk over the map ends at a tilt beyond this. The simulated robot tilted itself by at most 5 deg, pushing
    // against glass and a box included, and by 10 where a person walked into its leg; a door's ramp may add 5 and the
    // IMU's error 1. Beyond it the lidar sees the floor nearer than the longest move is long.
    static constexpr float ROOM_WALK_COS_TILT = 0.9781f; // 12 deg

    // Control task, before the inbox is taken: ends a walk over the map, if there is one, on what only this task sees.
    void guardRoomWalk(bool imuFresh) {
        if (!_servoController->answering()) _inbox.takeOver(WalkTakeover::SERVOS);
        if (!imuFresh) return;
        float up[3];
        _peripherals->gravityBody(up);
        if (up[2] < ROOM_WALK_COS_TILT) _inbox.takeOver(WalkTakeover::TILT);
    }

    bool goalActive() const { return _goalState == GoalState::SETTLING || _goalState == GoalState::RUNNING; }

    // Control task, every tick: takes a goal accepted since the last, and ends one whose end was asked for. A goal
    // ended by anything but an operator's stick leaves the walk centred, so it stops through the stop ramp.
    void takeGoalMail(const MotionInbox::Mail &mail) {
        if (mail.goalDriveEnded) centreWalk();
        const bool cancelled = mail.goalCancelled;
        if (mail.goal) {
            cancelGoalTaken();
            _goalTaken = *mail.goal;
            _goalStyleTaken = _goalStarted = false;
            _goalTakenMs = millis();
            const MOTION_STATE mode = motionState;
            // The mode can have changed since the reply, on another task.
            // A gait the crab does not walk is refused here too, as handleInputGait refuses one: postGoal refuses it
            // against the crab it finds, and a crab posted after it ends it. A goal judged in a stance not in force,
            // a crab posted with it that this tick refused, is refused too: its style was judged on other feet.
            const bool offered = (!defaultStanceOnly(_goalTaken.gait) || !crab()) && _goalTaken.stance == _stance;
            _goalState = cancelled                                                                ? GoalState::CANCELLED
                         : offered && (mode == MOTION_STATE::STAND || mode == MOTION_STATE::WALK) ? GoalState::SETTLING
                                                                                                  : GoalState::REFUSED;
            if (_goalState == GoalState::SETTLING && mode == MOTION_STATE::STAND)
                EventBus<ModeMsg>::publish({MOTION_STATE::WALK});
            // The goal commands the walk from here on, so a dead-man stop is over, and the stop watches the link again
            // once the goal ends.
            if (goalActive()) commandTimedOut = false;
            if (!goalActive()) releaseGoalWalk();
            reportGoal();
        } else if (cancelled) {
            cancelGoalTaken();
        } else if (goalActive() && !_goalStarted && millis() - _goalTakenMs > GOAL_START_TIMEOUT_MS) {
            _goalState = GoalState::TIMED_OUT;
            releaseGoalWalk();
            reportGoal();
        }
    }

    // Control task: ends the goal in progress, if any, cancelled; whoever ended it has the walk's sticks.
    void cancelGoalTaken() {
        if (!goalActive()) return;
        if (_goalStarted) _goal.cancel();
        _goalState = GoalState::CANCELLED;
        reportGoal();
    }

    // Control task: the goal no longer drives the walk; its last sticks are centred unless an operator took them.
    void releaseGoalWalk() {
        if (_inbox.endGoalDrive()) centreWalk();
    }

    // Control task.
    void centreWalk() {
        lastWalkCommand_.lx = lastWalkCommand_.ly = lastWalkCommand_.rx = 0.f;
        applyWalkTarget();
    }

    // Control task, WALK, after the odometry. The goal hands its style to the walk, starts once the walk has taken its
    // posture and gait, and then every GOAL_PERIOD_TICKS predicts its rest and walks its sticks, judging rest as the
    // stop ramp leaves it: no stroke and the feet home.
    void stepGoal(float dt) {
        if (!goalActive()) return;
        if (!_goalStyleTaken) {
            takeGoalStyle();
            return;
        }
        if (!_goalStarted) {
            if (_posturePending || _postureSettling || !_walkPostureValid) return;
            // The schedule loaded can be the goal's gait already while AUTO's morph still walks another.
            if (_goalTaken.gait != GaitType::AUTO && (gait_state.gait_type != _goalTaken.gait || _morph.running()))
                return;
            const GoalTops tops =
                goalTops(_goalTaken.goal.kind, _goalTaken.gait, _walkPosture, _goalTaken.style.stride, _walkStance);
            _goal.start(_goalTaken.goal, restPose(), tops.speed, tops.turn);
            _goalStarted = true;
            _goalTicks = 0;
            _goalDt = 0;
            _predictionWorstUs = 0;
            _predictions = 0;
            _predictionPending = true;
        } else {
            // Walked at half the step rate a goal takes twice the time.
            _goalDt += dt * stepRateShare();
            if (++_goalTicks % GOAL_PERIOD_TICKS != 0) return;
            const int64_t startUs = esp_timer_get_time();
            const OdometryEstimate rest = restPose();
            _predictionWorstUs = std::max(_predictionWorstUs, esp_timer_get_time() - startUs);
            ++_predictions;
            const GoalSticks sticks =
                _goal.update(rest, !gaitIsCommanded(gait_state) && feetAtRest(), std::exchange(_goalDt, 0.f));
            if (_inbox.goalDrives()) {
                lastWalkCommand_.lx = sticks.lx;
                lastWalkCommand_.ly = sticks.ly;
                lastWalkCommand_.rx = sticks.rx;
                applyWalkTarget();
            }
        }
        _goalState = _goal.state();
        if (!goalActive()) releaseGoalWalk();
        reportGoal();
    }

    // Control task, WALK, after the odometry and the goal: the turn the heading hold adds to a client's classic walk
    // (HeadingHold). A goal holds its own heading, and TUNED takes its sticks as a velocity when they arrive, so
    // neither is held.
    void holdHeading(float dt) {
        const CommandMsg &c = lastWalkCommand_;
        const bool asked = c.holdHeading && !goalActive() && gait_state.gait_type != GaitType::TUNED;
        const float turn = _headingHold.update(c.lx, c.ly, c.rx, asked, _odometry.estimate().yaw, dt);
        if (turn == _headingTurn) return;
        _headingTurn = turn;
        applyWalkTarget();
    }

    // Control task.
    void releaseHeading() {
        _headingHold.release();
        _headingTurn = 0;
    }

    // Control task, the first WALK tick of a goal: its posture goes through the walk's posture paths (a walk from a
    // stand at rest in it starts at once, any other settles first) and its gait through the deferred swap. TUNED steps
    // on the stick it last had, which only a stop ends.
    void takeGoalStyle() {
        if (!_inbox.goalDrives()) return;
        if (gait_state.gait_type == GaitType::TUNED) stopLocomotionCommand(false);
        const bool newGait = _requestedGait != _goalTaken.gait;
        _requestedGait = _goalTaken.gait;
        lastWalkCommand_ = _goalTaken.style;
        walkClassic(_goalTaken.style);
        _goalStyleTaken = true;
        // A changed gait is published, for the app and the handheld to show.
        if (newGait)
            selectGait(_goalTaken.gait);
        else
            _inbox.selectGait(_goalTaken.gait);
    }

    // Control task: pushes the status on a change of goal or state, or a step of progress.
    void reportGoal() {
        if (_predictionPending && !goalActive()) {
            _predictionPending = false;
            _predictionLogDue = true;
            _predictionLog = {_goalTaken.id, _predictionWorstUs, _predictions};
        }
        socket_message_GoalStatus s =
            goalStatusOf(_goalTaken.id, _goalState, _goalTaken.goal, _goalStarted ? _goal.progress() : 0.f,
                         _goalStarted ? _goal.passes() : 0);
        const auto step = [](const socket_message_GoalStatus &status) {
            return static_cast<int>(std::floor(status.progress * GOAL_STATUS_STEPS));
        };
        if (s.id == _goalReported.id && s.state == _goalReported.state && step(s) == step(_goalReported)) return;
        _goalReported = s;
        setPose(s, _odometry.estimate());
        _inbox.report(s);
        GoalStatusBus::publish(s);
    }

    // Control task. The envelope measured a level, centred body: the tilt stick and the stand's
    // offsets ease out. The envelope sets the cadence; step_speed is left to pace a stance change.
    void walkClassic(const CommandMsg &c) {
        target_body_state.xm = target_body_state.ym = 0;
        target_body_state.phi = target_body_state.omega = 0;
        target_gait_state.step_depth = NEW_LEGS ? newLegStepDepth(gait_state.gait_type) : DEFAULT_STEP_DEPTH;
        target_gait_state.step_speed = 1.f;
        takeRestPosture(c);
        applyWalkTarget();
    }

    // Control task, after the gait stepped: the feet it left, the legs it has in stance and the DMP's yaw read on this
    // tick.
    void updateOdometry(float dt, bool imuFresh) {
        std::optional<ImuYaw> packet;
        if (imuFresh) packet = ImuYaw {imu_frame::YAW_SIGN * _peripherals->angleZ(), _peripherals->imuFifoResets()};
        _odometry.update(body_state, stanceFlags(), packet, dt);
        _inbox.noteOdometry(_odometry.estimate());
    }

    // Control task: which legs the gait has in stance after its last step.
    std::array<bool, 6> stanceFlags() const {
        std::array<bool, 6> stance;
        for (int leg = 0; leg < 6; ++leg) stance[leg] = _morph.running() ? _morph.inStance(leg) : gait.inStance(leg);
        return stance;
    }

    // Control task: where the robot comes to rest if its sticks centre now. The stop is walked ahead on copies of the
    // command ramp, the gait and the odometry, with the code the control task runs, until the gait stops cycling; the
    // ease home that follows moves the feet along one blend, which restStep fits. A stop already under way goes on
    // from where it is, and a gait that is not cycling has only its ease left. The copies walk what the robot walks:
    // the stance in force, whose feet the gait and the ease step to, and the stroke and cadence the goal's stroke cap
    // left the walk, from which the stop eases out.
    OdometryEstimate restPose() const {
        GaitCommandRamp ramp = _commandRamp;
        gait_state_t live = gait_state, stopped = target_gait_state;
        stopped.step_x = stopped.step_y = stopped.step_angle = stopped.phase_rate = 0;
        GaitController walk = gait;
        GaitMorph morph = _morph;
        BodyStateMsg body = body_state;
        FusedOdometry odometry = _odometry;
        const float a = easeShare(STOP_PREDICTION_DT_S, GAIT_COMMAND_TAU_S);
        for (int step = 0; step < STOP_PREDICTION_STEPS; ++step) {
            ramp.stepBy(live, stopped, a);
            if (!gaitIsCommanded(live)) break;
            std::array<bool, 6> stance;
            if (morph.running()) {
                morph.step(live, body, default_feet_pos, STOP_PREDICTION_DT_S);
                for (int leg = 0; leg < 6; ++leg) stance[leg] = morph.inStance(leg);
            } else {
                walk.step(live, body, STOP_PREDICTION_DT_S);
                for (int leg = 0; leg < 6; ++leg) stance[leg] = walk.inStance(leg);
            }
            odometry.update(body, stance, std::nullopt, STOP_PREDICTION_DT_S);
        }
        return KinematicOdometry::advance(odometry.estimate(), KinematicOdometry::restStep(body, default_feet_pos));
    }

    // Control task, at the end of a STAND tick. A stand that has taken its posture and holds still is one a walk can
    // start from. A stand posture still pending has not moved anything, and entering WALK drops it.
    void noteRestPosture() {
        const bool atRest = !gaitIsCommanded(gait_state) && feetAtRest() &&
                            std::fabs(body_state.zm - target_body_state.zm) < POSTURE_SETTLED_MM && liftArrived();
        if (atRest) {
            _restPosture = {target_gait_state.step_height / 20.f - 1.f, target_body_state.zm / bodyHeightMm(1.f),
                            _feetDistance};
            _restStance = _feetStance;
        }
        _atRest = atRest;
    }

    // Control task, the first classic walk command after a stand at rest. A command that keeps the stand's height
    // and stance walks at once in it: only the lift differs, and a lift that rises eases in alongside the stroke,
    // which keeps every state between inside the envelope (checked over its walkable grid). One that falls does not:
    // the stand's lift over the posture's stroke can leave travel, so that walk, like any other, settles first.
    void takeRestPosture(const CommandMsg &c) {
        if (_walkPostureValid || _postureSettling || !std::exchange(_atRest, false)) return;
        const Posture rest = _restPosture, asked = walkPostureOf(c);
        // A stand never rests in the climb's posture, whose lift is the walk's alone.
        if (asked.climb || std::fabs(asked.h - rest.h) > POSTURE_DEADBAND ||
            std::fabs(asked.fd - rest.fd) > POSTURE_DEADBAND || asked.s1 < rest.s1 - POSTURE_DEADBAND ||
            _restStance != _stance || !(NEW_LEGS || postureWalkable(asked.s1, rest.h, rest.fd, _stance)))
            return;
        _walkPosture = {asked.s1, rest.h, rest.fd};
        _walkStance = _stance;
        _walkPostureValid = true;
        _posturePending = false;
        target_gait_state.step_height = walkLiftMm(_walkPosture);
    }

    // Control task, STAND: a posture commanded, or the stance in force where the feet stand on another, once the feet
    // are still.
    void takeStandPosture() {
        if (!(_standPosturePending || _feetStance != _stance) || gaitIsCommanded(gait_state) || !feetAtRest() ||
            !liftArrived())
            return;
        if (!std::exchange(_standPosturePending, false)) {
            updateFeetTarget(_feetDistance, _stance);
            return;
        }
        const Posture p = _standPosture;
        updateFeetTarget(p.fd, _stance);
        target_body_state.zm = bodyHeightMm(p.h);
    }

    // Every foot stands where the stance puts it: no swing, no stance change and no ease home is under way. A stopped
    // walk leaves feet in the air, and BI, at a third stance, leaves most of them there.
    bool feetAtRest() const {
        if (gait.hasPendingStanceChange()) return false;
        for (int i = 0; i < 6; ++i)
            for (int j = 0; j < 3; ++j)
                if (std::fabs(body_state.feet[i][j] - default_feet_pos[i][j]) >= FEET_AT_REST_MM) return false;
        return true;
    }

    bool liftArrived() const {
        return std::fabs(gait_state.step_height - target_gait_state.step_height) < POSTURE_SETTLED_MM;
    }

    // The next classic walk takes its posture again, unless it starts from a stand at rest in it (takeRestPosture).
    void forgetWalkPosture() {
        _walkPostureValid = false;
        _posturePending = false;
        _postureSettling = false;
        _feetWait = false;
    }

    // Zeroes the locomotion command. `snap` collapses the live gait state onto it as well, for modes
    // that drive nothing: there is no output to jerk, and a half-stride left frozen in gait_state
    // would otherwise resume the moment the robot is put back into STAND. STAND itself only gets the
    // target, so the existing ramp walks the legs down instead of dropping them in one tick.
    void stopLocomotionCommand(bool snap) {
        target_gait_state.step_x = 0;
        target_gait_state.step_y = 0;
        target_gait_state.step_angle = 0;
        target_gait_state.step_speed = 1.f;
        target_gait_state.step_depth = DEFAULT_STEP_DEPTH;
        target_gait_state.phase_rate = 0.f;
        // Else a gait loaded later, AUTO's included, would walk the stick the dead-man stopped.
        lastWalkCommand_ = {};
        _walkSpeed01 = 0.f;
        _autoGait = GaitType::RIPPLE;
        forgetWalkPosture();
        // A stand posture waits only within the command stream it came in; the dead-man and a new mode end that.
        _standPosturePending = false;
        if (!snap) return;
        approachGaitCommand(gait_state, target_gait_state, 0.f, 0.f);
        gait.setPhase(0.f);
    }

    // The dead-man: the stick stops and the posture goes to neutral. A body height changed under stepping feet steps
    // through postures the legs cannot hold, so a classic walk settles into the neutral posture once it has stopped, as
    // into any other (settleWalkPosture), and a stand takes it once its feet are still (takeStandPosture). TUNED,
    // WALK_NN and the modes that drive no gait take the height at once.
    void applyZeroCommand() {
        target_body_state.xm = 0;
        target_body_state.ym = 0;
        target_body_state.phi = 0;
        target_body_state.omega = 0;
        if (motionState == MOTION_STATE::WALK && gait_state.gait_type != GaitType::TUNED) {
            lastWalkCommand_ = {};
            applyWalkTarget();
            return;
        }
        stopLocomotionCommand(false);
        if (motionState == MOTION_STATE::STAND) {
            _standPosture = {};
            _standPosturePending = true;
            return;
        }
        target_body_state.zm = 0;
    }

    // The feet the gait stands on, and steps to when they stand elsewhere: the stance's at the feet distance.
    void updateFeetTarget(float normalizedFeetDistance, Stance stance) {
        _feetDistance = normalizedFeetDistance;
        _feetStance = stance;
        stanceFeet(stance, feetScale(normalizedFeetDistance), default_feet_pos);
        _inbox.noteFeet(default_feet_pos);
        gait.setDefaultFootTarget(default_feet_pos);
        // The crab is in force whenever the feet are sent to it, so the inbox has it noted already.
        if (stance == Stance::CRAB) _crabFeet = true;
    }

    // Control task, after a step of the gait: feet that have stepped from the crab onto the default stance are off it.
    void noteFeetOffCrab() {
        if (!_crabFeet || _feetStance == Stance::CRAB || gait.hasPendingStanceChange()) return;
        _crabFeet = false;
        noteStance();
    }

    // Control task: the crab is in force, or the feet still stand on or step from it. TUNED, AUTO and WALK_NN walk the
    // default stance alone, and are refused meanwhile.
    bool crab() const { return _stance == Stance::CRAB || _crabFeet; }

    void noteStance() { _inbox.noteStance(_stance, crab()); }

    float getMotionDeltaSeconds() {
        const unsigned long now = micros();
        if (lastMotionMicros == 0) {
            lastMotionMicros = now;
            return 0.005f;
        }

        const unsigned long elapsedMicros = now - lastMotionMicros;
        lastMotionMicros = now;
        const float dt = elapsedMicros / 1000000.0f;
        return CLIP(dt, 0.001f, 0.05f);
    }

    void resetCommandIfTimedOut() {
        if (lastCommandMillis == 0) return;
        // The app sends no heartbeat in ANIMATE, and the animation base follows the height slider, so
        // zeroing it would drop the body mid-play. A goal is the robot's own walk and ends on its own terms. The
        // window restarts instead, so the app has a full window after a hand-back or a goal to resume its heartbeat.
        if (motionState == MOTION_STATE::ANIMATE || goalActive()) {
            lastCommandMillis = millis();
            return;
        }
        if (commandTimedOut) return;
        const unsigned long timeout = steering ? STEERING_TIMEOUT_MS : COMMAND_TIMEOUT_MS;
        if (millis() - lastCommandMillis < timeout) return;

        ESP_LOGW("MotionService", "No motion command for %lu ms, applying zero command", timeout);
        applyZeroCommand();
        commandTimedOut = true;
        steering = false;
    }
};

#endif
