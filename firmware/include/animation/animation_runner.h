#pragma once

// Owns the animation state the control task drives: two clip buffers (the player reads one while a
// request loads the other), a third for validation, the player, the puppeteer target and the status
// publisher. Requests arrive on the adapter tasks and the control task's mode decisions; they either load
// into the inactive buffer under the load lock and raise a flag the control task consumes under the same lock,
// or copy a pose under a critical section. The control task is the only reader of the active clip and
// the only caller of enter, reset and tick, so a clip is never replaced while it is being evaluated.
//
// Ride height: the evaluated body z is an offset, and the runner adds a base before IK. While a clip
// that sets ride_height plays, the base is that value; otherwise, including puppeteer poses and after
// Exit, it is the STAND ride-height slider, so a clip played on a tall-standing robot stays tall and
// Exit returns to the slider's height. The base eases toward its target with the STAND smoothing,
// and it is passed into every foot-to-joint conversion (the player, the evaluator and the puppet
// path), so a joint leg meets its foot endpoint at any base. During Entry the base instead follows
// the player's blend (Player::blendFraction, eased like the pose) from the base at play() to
// Player::entryBase, the base Entry converted its destination at, so it arrives exactly when Entry
// ends and the Entry-to-Playing seam is continuous however short the Entry.

#include <atomic>
#include <bit>
#include <cstdio>
#include <cstring>
#include <new>
#include <utility>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <animation/animation.h>
#include <animation/animation_store.h>
#include <event_bus.h>
#include <message_types.h>
#include <platform_shared/message.pb.h>
#include <utils/timing.h>

// publishStatus casts the player state straight onto the wire enum.
static_assert((int)anim::State::IDLE == socket_message_AnimationState_ANIM_IDLE, "state value mismatch");
static_assert((int)anim::State::ENTRY == socket_message_AnimationState_ANIM_ENTRY, "state value mismatch");
static_assert((int)anim::State::PLAYING == socket_message_AnimationState_ANIM_PLAYING, "state value mismatch");
static_assert((int)anim::State::HOLD == socket_message_AnimationState_ANIM_HOLD, "state value mismatch");
static_assert((int)anim::State::EXIT == socket_message_AnimationState_ANIM_EXIT, "state value mismatch");

class AnimationRunner {
  public:
    static constexpr uint32_t STATUS_PERIOD_MS = 200;

    bool begin(Kinematics &kin, const float (*stance)[4]) {
        kin_ = &kin;
        stance_ = stance;
        player_ = new anim::Player(kin);
        player_->setStance(stance);
        loadMutex_ = xSemaphoreCreateMutex();
        scratchMutex_ = xSemaphoreCreateMutex();
        clips_[0] = allocClip();
        clips_[1] = allocClip();
        scratch_ = allocClip();
        if (!clips_[0] || !clips_[1] || !scratch_) {
            ESP_LOGE(TAG, "no PSRAM for the clip buffers");
            return false;
        }
        buffersReady_ = store_.begin();
        return buffersReady_;
    }

    // Adapter task. Loads and checks the clip in the scratch buffer, then swaps that with the one the player is not
    // reading; the control task starts it on its next tick. A failed load leaves the player and a play that waits
    // untouched, is logged and returns false, so the caller never switches mode for it; the same file fails the same
    // way on a validate request, which is how the app learns why. The new robot also refuses a clip that these
    // parameters, on `feet`, the stance it stands on, take out of a joint's travel or bring two legs together with; the
    // first robot plays it, held at the travel and short of the touch.
    bool requestPlay(const AnimationCommandMsg &cmd, const float (&feet)[6][4]) {
        if (!buffersReady_) return false;
        xSemaphoreTake(scratchMutex_, portMAX_DELAY);
        const char *error = nullptr;
        bool ok = store_.load(cmd.name, *scratch_, error);
        char fault[FAULT_MAX] = "";
        if (NEW_LEGS && ok) {
            anim::ParamValue values[anim::PARAM_MAX];
            const int count = paramValues(cmd, values);
            ok = !describeFault(sweep(*scratch_, values, count, feet), fault);
            error = fault;
        }
        if (ok) {
            xSemaphoreTake(loadMutex_, portMAX_DELAY);
            std::swap(scratch_, clips_[1 - active_]);
            pendingParams_ = cmd;
            pendingPlay_.store(true, std::memory_order_release);
            xSemaphoreGive(loadMutex_);
        } else {
            ESP_LOGW(TAG, "play %s refused: %s", cmd.name, error);
        }
        xSemaphoreGive(scratchMutex_);
        logStackOnce(playStackLogged_, "load");
        return ok;
    }

    // A stop also cancels a loaded play the control task has not started yet.
    void requestStop() {
        pendingPlay_.store(false, std::memory_order_release);
        pendingStop_.store(true, std::memory_order_release);
    }

    // Control task, on a graceful leave: a play exits, and a pose held by an idle player eases home
    // through the puppet path, at the pace it eases at now, so no leg meets the next mode away from its stance. A
    // player the stop moves into Exit drops the stance target, as it drops any pose streamed during a play.
    void requestLeave() {
        requestStop();
        postPuppet(PoseMsg {}, false);
    }

    // The last client has gone: a running or held clip exits, and a borrowed mode then hands back.
    void controlLost() {
        ESP_LOGI(TAG, "control lost, stopping the animation");
        requestStop();
    }

    // Control task: a refused borrow or an explicit mode other than ANIMATE drops what is queued.
    void cancelPendingPlay() {
        pendingPlay_.store(false, std::memory_order_release);
        pendingStop_.store(false, std::memory_order_release);
    }

    // A puppeteer's pose, approached at the servo's top speed.
    void setPuppet(const PoseMsg &p) { postPuppet(p, true); }

    // Validate a file, played with `values`, for a request handler on `feet`, the stance the robot stands on, a copy
    // the caller owns. The scratch buffer has its own lock, so the control task never waits for a sweep to start a
    // play.
    void validate(const char *name, const anim::ParamValue *values, int count, socket_message_AnimationReport &report,
                  const float (&feet)[6][4]) {
        if (!buffersReady_) {
            report.ok = false;
            strncpy(report.error, "no PSRAM for the animation buffers", sizeof(report.error) - 1);
            return;
        }
        xSemaphoreTake(scratchMutex_, portMAX_DELAY);
        const char *error = nullptr;
        report.ok = store_.load(name, *scratch_, error);
        if (!report.ok) {
            strncpy(report.error, error, sizeof(report.error) - 1);
        } else {
            const Sweep swept = sweep(*scratch_, values, count, feet);
            report.clamped_mask = swept.mask;
            report.ok = !describeFault(swept, report.error);
        }
        xSemaphoreGive(scratchMutex_);
        logStackOnce(validateStackLogged_, "validate");
    }

    // Control task, on the first ANIMATE tick: the pose the robot holds now is where the first play's
    // entry blend starts. With no play waiting, the pose eases to stance as a puppet target would. The
    // base starts at the slider, and only the height beyond it is captured as an offset.
    void enter(const BodyStateMsg &live, float sliderZm) {
        baseZm_ = sliderZm;
        anim::capturePose(live, stance_, current_);
        current_.body[anim::Z] = live.zm - baseZm_;
        jointStepDeg_ = PUPPET_JOINT_STEP_DEG;
        busy_.store(!anim::atStance(current_), std::memory_order_release);
        havePuppet_ = !pendingPlay_.load(std::memory_order_acquire);
        if (havePuppet_) puppetTarget_ = anim::Pose {};
        startClearPose();
    }

    // Control task, on the first ANIMATE tick after an IDLE whose servos were written: the pose is the angles they
    // hold, every leg in joint angles, and it eases to stance as a puppet target would, at IDLE_EASE_JOINT_STEP_DEG
    // until a puppeteer's pose takes over; a play waits for it (consumeRequests). A servo no pulse drives
    // (`driven`, a bit per servo) holds no angle to ease from, so it starts at its stance angle and is stood up at
    // once, as a stand from DEACTIVATED stands it.
    void enterFromJoints(const float held[18], uint32_t driven, float sliderZm) {
        baseZm_ = sliderZm;
        current_ = anim::Pose {};
        current_.body[anim::Z] = baseZm_;
        float stance[18];
        anim::poseToAngles(current_, *kin_, stance_, stance);
        current_.body[anim::Z] = 0.0f;
        for (int leg = 0; leg < 6; ++leg) {
            current_.legs[leg].joints = true;
            for (int k = 0; k < 3; ++k) {
                const int servo = leg * 3 + k;
                current_.legs[leg].v[k] = driven & (1u << servo) ? held[servo] : stance[servo];
            }
        }
        jointStepDeg_ = IDLE_EASE_JOINT_STEP_DEG;
        busy_.store(true, std::memory_order_release);
        havePuppet_ = true;
        puppetTarget_ = anim::Pose {};
        startClearPose();
    }

    // Control task, on the first tick after ANIMATE: drop any play or pose and return the player to
    // idle at stance.
    void reset() {
        pendingPlay_.store(false, std::memory_order_release);
        pendingStop_.store(false, std::memory_order_release);
        portENTER_CRITICAL(&puppetMux_);
        puppetPending_ = false;
        portEXIT_CRITICAL(&puppetMux_);
        havePuppet_ = false;
        player_->~Player();
        new (player_) anim::Player(*kin_);
        player_->setStance(stance_);
        current_ = anim::Pose {};
        busy_.store(false, std::memory_order_release);
        publishStatus(true);
    }

    // Control task, every tick in ANIMATE. sliderZm is the STAND ride-height target. Fills body (the
    // offsets and the base applied to the stance) and the 18 angles; a pose that brings two legs within
    // LEG_CLEARANCE_MM is not driven: the angles step toward it at the servo's speed only while the legs stay apart
    // (anim::ClearPose), the status reports LEGS_TOUCH, and body's feet are those of the angles driven.
    void tick(float dt, float sliderZm, BodyStateMsg &body, float angles[18]) {
        const int64_t startUs = esp_timer_get_time();
        // Taken before the requests so a play or stop consumed this tick counts as a change.
        const anim::State before = player_->state();
        const anim::Clip *clipBefore = player_->clip();
        consumeRequests();
        const anim::State state = player_->state();
        if (state != anim::State::ENTRY) {
            // Exit holds the clip's height too: it converted both of its ends at the base of the stop.
            const bool fixedBase = state != anim::State::IDLE && player_->clip()->hasRideHeight;
            baseZm_ = lerpf(baseZm_, fixedBase ? player_->clip()->rideHeight : sliderZm, STAND_SMOOTHING);
        }
        if (state != anim::State::IDLE) {
            current_ = player_->update(dt, baseZm_);
            if (state == anim::State::ENTRY)
                baseZm_ = entryStartBase_ + (player_->entryBase() - entryStartBase_) *
                                                anim::easeValue(anim::EASE_IN_OUT, player_->blendFraction());
            // Exit ends at stance, but a leg that blended in joint space still holds it as joint
            // angles (solved at this base); restate it as zero offsets so the pose reads as at stance
            // and the feet follow later base changes.
            if (player_->state() == anim::State::IDLE) current_ = anim::Pose {};
        } else if (havePuppet_) {
            approachPuppet();
        }
        anim::Pose out = current_;
        out.body[anim::Z] += baseZm_;
        const uint32_t touchedBefore = clampMask_ & anim::LEGS_TOUCH;
        clampMask_ = anim::poseToAngles(out, *kin_, stance_, angles);
        clearPose_.hold(clampMask_, angles, PUPPET_JOINT_STEP_DEG);
        // Held short of a pose or catching up with it, the legs are still apart from where the pose has them: reported
        // as touching, and busy, so a borrowed mode is not handed back until the angles have caught up.
        if (clearPose_.holding()) clampMask_ |= anim::LEGS_TOUCH;
        busy_.store(player_->state() != anim::State::IDLE || !anim::atStance(current_) || clearPose_.holding(),
                    std::memory_order_release);
        anim::bodyState(out.body, stance_, body);
        // Held short of the pose, the feet are those of the angles driven, so a mode taken now starts from them.
        if (clearPose_.holding())
            anim::feetAt(body, angles);
        else
            for (int i = 0; i < 6; ++i)
                if (!out.legs[i].joints)
                    for (int k = 0; k < 3; ++k) body.feet[i][k] += out.legs[i].v[k];
        // A pose that starts or stops bringing two legs together is a change even to an idle player's puppet.
        publishStatus(before != player_->state() || clipBefore != player_->clip() ||
                      touchedBefore != (clampMask_ & anim::LEGS_TOUCH));
        recordTickCost(startUs);
    }

    // Whether leaving ANIMATE now would move a leg: the player is not idle, a play is loaded and
    // waiting, the pose is away from stance, or the angles are held apart from the pose. A borrowed mode is handed back
    // only once this clears, not on a finish edge, so a play cancelled before it started cannot strand the borrow; a
    // swap deferred by lock contention keeps pendingPlay_ set, so the first tick of a borrow does not misfire. The
    // player and pose part is computed by the control task each tick, so the mode worker never reads them across tasks.
    bool busy() const { return busy_.load(std::memory_order_acquire) || pendingPlay_.load(std::memory_order_acquire); }

  private:
    static constexpr const char *TAG = "AnimationRunner";
    static constexpr float STAND_SMOOTHING = 0.06f;
    static constexpr float PUPPET_SWITCH_DEG = 0.5f;
    // A joint the puppet path turns moves at most the servo's own speed in a tick, 13.1 rad/s over the 5 ms tick, so a
    // joint far from its target eases in at a pace the servo follows instead of being left behind by its command.
    static constexpr float PUPPET_JOINT_STEP_DEG = 3.75f;
    // The ease out of IDLE starts from joints a person may have folded far from the stand, a tibia up to 254 deg away:
    // at half the servo's top speed it swings them home with torque to spare.
    static constexpr float IDLE_EASE_JOINT_STEP_DEG = PUPPET_JOINT_STEP_DEG / 2.0f;
    static constexpr float SLIDER_RANGE_MM = 50.0f; // bodyHeightMm (gait_speed.h) maps the height slider to zm = h * 50
    static constexpr int64_t TICK_COST_WINDOW_US = 5000000;
    Kinematics *kin_ = nullptr;
    const float (*stance_)[4] = nullptr;
    AnimationStore store_;
    anim::Clip *clips_[2] = {nullptr, nullptr};
    anim::Clip *scratch_ = nullptr;
    bool buffersReady_ = false;
    int active_ = 0; // changes only under loadMutex_
    anim::Player *player_ = nullptr;
    SemaphoreHandle_t loadMutex_ = nullptr;
    SemaphoreHandle_t scratchMutex_ = nullptr; // over scratch_ and the store's load; taken before loadMutex_
    std::atomic<bool> pendingPlay_ {false};
    std::atomic<bool> pendingStop_ {false};
    std::atomic<bool> busy_ {false}; // player not idle or pose away from stance, as of the last tick
    AnimationCommandMsg pendingParams_ {};
    portMUX_TYPE puppetMux_ = portMUX_INITIALIZER_UNLOCKED;
    PoseMsg puppet_ {};
    bool puppetPending_ = false;
    bool puppetPaced_ = false; // the pending pose is a puppeteer's, approached at PUPPET_JOINT_STEP_DEG
    bool havePuppet_ = false;
    anim::Pose puppetTarget_;
    anim::Pose current_;                         // offsets; the base is added on output
    float jointStepDeg_ = PUPPET_JOINT_STEP_DEG; // the most a joint the puppet path turns moves in a tick
    float baseZm_ = 0.0f;
    float entryStartBase_ = 0.0f; // the base when the current Entry began
    uint32_t clampMask_ = 0;
    anim::ClearPose clearPose_; // keeps the driven angles from bringing two legs together
    unsigned long lastStatusMs_ = 0;
    std::atomic<bool> playStackLogged_ {false};
    std::atomic<bool> validateStackLogged_ {false};
    int64_t tickCostMaxUs_ = 0;
    int64_t tickCostWindowStartUs_ = 0;

    // A load runs on whichever transport task delivered the request; the first of each kind reports
    // its headroom.
    static void logStackOnce(std::atomic<bool> &logged, const char *what) {
        if (logged.exchange(true)) return;
        ESP_LOGI(TAG, "%s ran on %s, stack high water mark %u B", what, pcTaskGetName(nullptr),
                 (unsigned)uxTaskGetStackHighWaterMark(nullptr));
    }

    // The worst tick in each 5 s of playing, so the cost of evaluation, IK and status can be read on
    // hardware. An idle player restarts the window, so a play shorter than the window logs nothing.
    void recordTickCost(int64_t startUs) {
        const int64_t nowUs = esp_timer_get_time();
        if (player_->state() == anim::State::IDLE) {
            tickCostWindowStartUs_ = nowUs;
            tickCostMaxUs_ = 0;
            return;
        }
        if (nowUs - startUs > tickCostMaxUs_) tickCostMaxUs_ = nowUs - startUs;
        if (nowUs - tickCostWindowStartUs_ < TICK_COST_WINDOW_US) return;
        ESP_LOGI(TAG, "tick max %lld us over the last 5 s of playing", (long long)tickCostMaxUs_);
        tickCostWindowStartUs_ = nowUs;
        tickCostMaxUs_ = 0;
    }

    static anim::Clip *allocClip() {
        void *p = heap_caps_malloc(sizeof(anim::Clip), MALLOC_CAP_SPIRAM);
        return p ? new (p) anim::Clip() : nullptr;
    }

    // The ease out of IDLE-held angles is under way: the idle player's pose is still on its way to stance at the
    // ease's pace, which a puppeteer's pose alone changes.
    bool easingFromHeld() const {
        return player_->state() == anim::State::IDLE && jointStepDeg_ == IDLE_EASE_JOINT_STEP_DEG &&
               !anim::atStance(current_);
    }

    // Control task, entering ANIMATE: the pose the servos hold as the runner takes them over is the clear pose to hold
    // until a frame keeps the legs apart.
    void startClearPose() {
        anim::Pose out = current_;
        out.body[anim::Z] += baseZm_;
        float angles[18];
        anim::poseToAngles(out, *kin_, stance_, angles);
        clearPose_.start(angles);
    }

    void consumeRequests() {
        // Never block the control loop: if a request holds the lock, the swap waits a tick. A play waits for the ease
        // out of IDLE-held angles to reach stance and enters from there, as from a stand: its Entry covers the distance
        // from its start in the clip's entry time, whatever the distance, and from a joint folded far from the stand
        // that outruns the ease several times over.
        if (pendingPlay_.load(std::memory_order_acquire) && !easingFromHeld() &&
            xSemaphoreTake(loadMutex_, 0) == pdTRUE) {
            // Raised before the play is taken, so a hand-back decided meanwhile cannot see an idle runner.
            busy_.store(true, std::memory_order_release);
            if (pendingPlay_.exchange(false, std::memory_order_acq_rel)) {
                active_ = 1 - active_;
                anim::ParamValue values[anim::PARAM_MAX];
                const int count = paramValues(pendingParams_, values);
                entryStartBase_ = baseZm_;
                player_->play(clips_[active_], values, count, &current_, baseZm_);
                havePuppet_ = false;
            }
            xSemaphoreGive(loadMutex_);
        }
        if (pendingStop_.exchange(false, std::memory_order_acq_rel)) player_->stop(baseZm_);
        portENTER_CRITICAL(&puppetMux_);
        // A pose streamed during a play is stale by the time the play ends, so only an idle player
        // takes one.
        if (puppetPending_) {
            puppetPending_ = false;
            if (player_->state() == anim::State::IDLE) {
                for (int a = 0; a < 6; ++a) puppetTarget_.body[a] = puppet_.body[a];
                for (int i = 0; i < 6; ++i) {
                    puppetTarget_.legs[i].joints = puppet_.joints[i];
                    for (int k = 0; k < 3; ++k) puppetTarget_.legs[i].v[k] = puppet_.legs[i][k];
                }
                havePuppet_ = true;
                if (puppetPaced_) jointStepDeg_ = PUPPET_JOINT_STEP_DEG;
            }
        }
        portEXIT_CRITICAL(&puppetMux_);
    }

    void postPuppet(const PoseMsg &p, bool paced) {
        portENTER_CRITICAL(&puppetMux_);
        puppet_ = p;
        puppetPending_ = true;
        puppetPaced_ = paced;
        portEXIT_CRITICAL(&puppetMux_);
    }

    // Lerp toward the puppet target with the STAND smoothing. A leg whose representation changes eases
    // in joint space, as the spec blends a joint-angle leg: a foot leg becoming a joint leg is
    // converted to joints once and lerps toward the puppet joints; a joint leg becoming a foot leg lerps
    // toward the IK of the target foot and switches to the foot offset once every joint is within
    // PUPPET_SWITCH_DEG of it. The joints are solved at the base a foot leg is output with, so the
    // switch is continuous. A joint never turns more than jointStepDeg_ in a tick.
    void approachPuppet() {
        for (int a = 0; a < 6; ++a) current_.body[a] = lerpf(current_.body[a], puppetTarget_.body[a], STAND_SMOOTHING);
        for (int i = 0; i < 6; ++i) {
            anim::LegTarget &leg = current_.legs[i];
            const anim::LegTarget &target = puppetTarget_.legs[i];
            if (!leg.joints && target.joints) {
                float j[3];
                anim::legJointsDeg(*kin_, current_.body, leg.v, i, stance_, j, baseZm_);
                leg = {true, {j[0], j[1], j[2]}};
            }
            if (leg.joints && !target.joints) {
                float j[3];
                anim::legJointsDeg(*kin_, current_.body, target.v, i, stance_, j, baseZm_);
                bool arrived = true;
                for (int k = 0; k < 3; ++k) {
                    leg.v[k] = approachJoint(leg.v[k], j[k]);
                    arrived = arrived && fabsf(leg.v[k] - j[k]) <= PUPPET_SWITCH_DEG;
                }
                if (arrived) leg = target;
                continue;
            }
            for (int k = 0; k < 3; ++k)
                leg.v[k] =
                    leg.joints ? approachJoint(leg.v[k], target.v[k]) : lerpf(leg.v[k], target.v[k], STAND_SMOOTHING);
        }
    }

    float approachJoint(float from, float to) const {
        const float step = (to - from) * STAND_SMOOTHING;
        return from + fmaxf(-jointStepDeg_, fminf(jointStepDeg_, step));
    }

    static int paramValues(const AnimationCommandMsg &cmd, anim::ParamValue (&out)[anim::PARAM_MAX]) {
        for (int i = 0; i < cmd.paramCount; ++i) out[i] = {cmd.params[i].id, cmd.params[i].value};
        return cmd.paramCount;
    }

    struct Frame {
        bool found = false;
        float t = 0.0f;
        float baseZ = 0.0f;
        int at = 0;
    };

    // What a sweep over a clip's frames found: the union of their masks, the first frame that brings two legs together,
    // `at` their pair (leg_clearance::PAIRS), and the first that takes a joint out of its travel, `at` its servo.
    struct Sweep {
        uint32_t mask = 0;
        Frame touch, limited;
    };

    static constexpr size_t FAULT_MAX = sizeof(socket_message_AnimationReport::error);

    // Legs 0-5 as the app names them (docs/conventions.md), which a refusal names a pair by.
    static constexpr const char *LEG_NAMES[6] = {"RF", "RM", "RR", "LF", "LM", "LR"};
    static constexpr const char *JOINT_NAMES[3] = {"coxa", "femur", "tibia"};

    // Whether what the sweep found refuses the clip, and why: two legs together, as simulation's
    // animation.clearance_error refuses them, and on the new robot also a joint out of its travel.
    static bool describeFault(const Sweep &swept, char (&out)[FAULT_MAX]) {
        if (const Frame &f = swept.touch; f.found) {
            const int(&pair)[2] = leg_clearance::PAIRS[f.at];
            snprintf(out, sizeof(out), "legs %s and %s touch at t=%.3f s on a %+.0f mm base", LEG_NAMES[pair[0]],
                     LEG_NAMES[pair[1]], (double)f.t, (double)f.baseZ);
            return true;
        }
        if (const Frame &f = swept.limited; NEW_LEGS && f.found) {
            snprintf(out, sizeof(out), "%s %s out of its travel at t=%.3f s on a %+.0f mm base", LEG_NAMES[f.at / 3],
                     JOINT_NAMES[f.at % 3], (double)f.t, (double)f.baseZ);
            return true;
        }
        return false;
    }

    // The validator's sweep: every keyframe plus 32 evenly spaced times per segment, on every
    // base the runner may add: the clip's ride height, or both ends of the STAND slider for a clip
    // that follows it, as simulation/tests/test_animation_library.py checks.
    Sweep sweep(const anim::Clip &clip, const anim::ParamValue *values, int count, const float (*feet)[4]) {
        const float sliderEnds[2] = {-SLIDER_RANGE_MM, SLIDER_RANGE_MM};
        const float *bases = clip.hasRideHeight ? &clip.rideHeight : sliderEnds;
        const int baseCount = clip.hasRideHeight ? 1 : 2;
        float params[anim::PARAM_COUNT];
        anim::resolveParams(clip, values, count, params);
        Sweep swept;
        for (int b = 0; b < baseCount; ++b) {
            for (int i = 0; i < clip.keyframeCount; ++i) {
                const float t0 = clip.keyframes[i].time;
                const float t1 = i + 1 < clip.keyframeCount ? clip.keyframes[i + 1].time : t0;
                const int samples = i + 1 < clip.keyframeCount ? 32 : 1;
                for (int s = 0; s < samples; ++s)
                    sweepFrame(clip, params, t0 + (t1 - t0) * (float)s / 32.0f, bases[b], feet, swept);
            }
            sweepFrame(clip, params, clip.duration(), bases[b], feet, swept);
        }
        return swept;
    }

    void sweepFrame(const anim::Clip &clip, const float *params, float t, float baseZ, const float (*feet)[4],
                    Sweep &swept) {
        anim::Pose pose;
        anim::evaluate(clip, params, t, *kin_, feet, pose, baseZ);
        pose.body[anim::Z] += baseZ;
        float angles[18];
        const uint32_t mask = anim::poseToAngles(pose, *kin_, feet, angles);
        swept.mask |= mask;
        if (mask & anim::LEGS_TOUCH && !swept.touch.found)
            swept.touch = {true, t, baseZ, leg_clearance::closest(angles).pair};
        if (const uint32_t joints = mask & ~anim::LEGS_TOUCH; joints && !swept.limited.found)
            swept.limited = {true, t, baseZ, std::countr_zero(joints)};
    }

    void publishStatus(bool changed) {
        const unsigned long now = millis();
        if (!anim::statusDue(changed, player_->state() == anim::State::IDLE, now, lastStatusMs_, STATUS_PERIOD_MS))
            return;
        lastStatusMs_ = now;
        socket_message_AnimationStatus s = socket_message_AnimationStatus_init_zero;
        if (player_->clip()) strncpy(s.name, player_->clip()->name, sizeof(s.name) - 1);
        s.state = (socket_message_AnimationState)(int)player_->state();
        s.t = player_->t();
        s.clamped_mask = clampMask_;
        EventBus<socket_message_AnimationStatus>::publish(s);
    }
};
