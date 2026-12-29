#pragma once

// What the other tasks hand MotionService's control task, under one mutex: the modes in arrival order, the newest
// command, gait and stance, a goal asked for and its end, an odometry reset, the servo page's switch, and in IDLE the
// joints dragged and a centring of the servos; and back from the control task, the goal status, the mode, the stance
// and the pose the replies carry. The decisions a reply or a goal depends on are made as each arrives,
// in arrival order, against the mode the control task applied last; the control task takes what arrived at the start
// of its next tick, so nothing changes the motion in the middle of one, and no task ever waits for the control task.
// Ported in shape from SpotMicroESP32-Leika's esp32/include/motion_inbox.h.

#include <algorithm>
#include <cstdint>
#include <iterator>
#include <mutex>
#include <optional>
#include <utility>
#include <animation/mode_arbiter.h>
#include <goal_controller.h>
#include <odometry.h>
#include <message_types.h>
#include <robot_gaits.h>
#include <platform_shared/message.pb.h>

/** A transport's client, its adapter and its id there: ids repeat across transports. */
struct GoalOwner {
    const void *adapter = nullptr;
    int id = -1;
    bool leavingIsReported = false; // CommAdapterBase::reportsLeaving()
    bool operator==(const GoalOwner &other) const { return adapter == other.adapter && id == other.id; }
};

/** The owner of the goal moves that a walk over the map (mapping/room_walk.h) is made of: the robot itself. */
inline constexpr char ROOM_WALK_TAG = 0;
inline constexpr GoalOwner ROOM_WALK {&ROOM_WALK_TAG, 0};

/** What ends a walk over the map, whether one of its moves is under way or the robot stands between two. */
enum class WalkTakeover : uint8_t {
    NONE,
    HANDHELD,
    STICK,
    MODE,
    GAIT,
    OTHER_GOAL,
    STOP,
    TILT,
    SERVOS,
    NO_SCAN,
    MAPPING_OFF,
    MAP_CLEARED
};

/** How often the walk was taken over since boot, and by what last. */
struct WalkTakeovers {
    uint32_t count = 0;
    WalkTakeover last = WalkTakeover::NONE;
};

/** What a move of a walk over the map rests on. */
struct RoomMove {
    uint32_t takeovers;   // that its walk knows of
    unsigned long scanMs; // the end of the scan it was judged by
};

static_assert((int)GoalState::IDLE == socket_message_GoalState_GOAL_IDLE &&
                  (int)GoalState::SETTLING == socket_message_GoalState_GOAL_SETTLING &&
                  (int)GoalState::RUNNING == socket_message_GoalState_GOAL_RUNNING &&
                  (int)GoalState::REACHED == socket_message_GoalState_GOAL_REACHED &&
                  (int)GoalState::CANCELLED == socket_message_GoalState_GOAL_CANCELLED &&
                  (int)GoalState::TIMED_OUT == socket_message_GoalState_GOAL_TIMED_OUT &&
                  (int)GoalState::REFUSED == socket_message_GoalState_GOAL_REFUSED,
              "GoalStatus.state carries GoalState by value");
static_assert((int)GoalKind::FORWARD == socket_message_GoalKind_GOAL_FORWARD &&
                  (int)GoalKind::SIDEWAYS == socket_message_GoalKind_GOAL_SIDEWAYS &&
                  (int)GoalKind::TURN == socket_message_GoalKind_GOAL_TURN &&
                  (int)GoalKind::ARC == socket_message_GoalKind_GOAL_ARC,
              "GoalStatus.kind and GoalMove.kind carry GoalKind by value");
static_assert((int)Stance::DEFAULT == socket_message_StanceEnum_STANCE_DEFAULT &&
                  (int)Stance::CRAB == socket_message_StanceEnum_STANCE_CRAB,
              "StanceData.stance carries Stance by value");

inline socket_message_GoalStatus goalStatusOf(uint32_t id, GoalState state, const Goal &goal, float progress,
                                              int passes) {
    socket_message_GoalStatus s = socket_message_GoalStatus_init_zero;
    s.id = id;
    s.state = static_cast<socket_message_GoalState>(state);
    s.kind = static_cast<socket_message_GoalKind>(goal.kind);
    s.target = goal.kind == GoalKind::FORWARD || goal.kind == GoalKind::SIDEWAYS ? goal.distance : goal.angle;
    s.progress = progress;
    s.passes = passes;
    return s;
}

class MotionInbox {
  public:
    struct GoalRequest {
        Goal goal;
        CommandMsg style;
        GaitType gait;
        uint32_t id;
        Stance stance; // the stance the style was judged in
    };

    // The arbiter's state (animation/mode_arbiter.h): the mode, whether ANIMATE is borrowed, the mode a hand-back
    // returns to and whether IDLE holds servos at a pose no motion set. It starts as MotionService does.
    struct ModeState {
        MOTION_STATE mode = MOTION_STATE::DEACTIVATED;
        bool borrowed = false;
        MOTION_STATE previous = MOTION_STATE::STAND;
        bool idleHeld = false;
    };

    // Eight modes within one tick, or within an overrun of 20 ms per timed-out I2C transfer, against the ModeMsg bus
    // queue's ten upstream.
    static constexpr int MODE_DEPTH = 8;

    struct Modes {
        ModeMsg items[MODE_DEPTH]; // in arrival order
        int count = 0;
        unsigned dropped = 0; // the oldest, when a full queue took a newer one
    };

    // The newest angle of each joint dragged since the last take, in degrees; bit i of `servos` marks servo i's.
    struct Joints {
        float degrees[NUM_SERVO] = {};
        uint32_t servos = 0;
    };
    static_assert(NUM_SERVO <= 32, "a servo's mark is one bit of Joints::servos");

    struct Mail {
        Modes modes;
        std::optional<CommandMsg> command; // the newest since the last take
        unsigned long commandMs = 0;       // when it arrived
        std::optional<GaitType> gait;      // the newest since the last take
        std::optional<Stance> stance;      // the newest since the last take
        std::optional<GoalRequest> goal;   // accepted since the last take
        bool goalCancelled = false;  // the end of the goal driving the walk was asked for, or its owner fell silent
        bool goalDriveEnded = false; // so a goal no longer drives the walk, whose sticks are to be centred
        bool odometryReset = false;
        bool handheldDriving = false; // the handheld has moved a stick within HANDHELD_PRIORITY_MS
        Joints joints;                // dragged in IDLE
        bool centreServos = false;    // every servo to its centre pulse, asked for in IDLE
        bool gaitRefused = false; // a client's gait was refused (gaitOffered), to be answered with the gait in force
        // The servo page's switch, the newest since the last take.
        std::optional<bool> servoSwitch;
        bool sitDown = false; // the servos are about to lose their supply
    };

    // The facade and the app send every 0.2 s; an owner silent ten times as long has gone, whether or not its transport
    // has said so. A goal with no transport, the host's own, has no owner to fall silent.
    static constexpr unsigned long OWNER_SILENCE_MS = 2000;
    // A walk over the map is heard by its scans: this long after the end of the last scan taken in, the robot stops.
    static constexpr unsigned long SCAN_SILENCE_MS = 300;

    // The ESP-NOW handheld drives for this long after its last frame with a stick off centre: as long as the walk obeys
    // its last stick (MotionService's STEERING_TIMEOUT_MS), so a handheld whose link drops mid-stride is stopped by the
    // dead-man at the moment the other sources are heard again.
    static constexpr unsigned long HANDHELD_PRIORITY_MS = 600;

    // A client's command is in force, and an idle handheld's frame dropped, for this long after its arrival: the
    // dead-man's longest window (MotionService's COMMAND_TIMEOUT_MS), so a client's posture outlasts every stall the
    // dead-man forgives. A dropped frame is no command to the dead-man, so a lost client's stick still stops at the
    // steering timeout.
    static constexpr unsigned long CLIENT_IN_FORCE_MS = 2000;

    // What became of a goal posted: accepted, refused while the handheld drives, refused for a gait the crab does not
    // walk (gaitOffered), refused for a style judged in a stance other than the one selected since, or refused since
    // the walk over the map that it belongs to was taken over, or since its scan is older than SCAN_SILENCE_MS.
    enum class GoalPost { ACCEPTED, HANDHELD_DRIVES, NOT_OFFERED, STANCE_CHANGED, TAKEN_OVER, SCAN_TOO_OLD };

    // Adapter task: accepts a goal whose style was judged in `stance`, replacing one not yet taken, unless the handheld
    // drives, its gait walks only the default stance while in the crab, or the selected stance is no longer `stance`.
    // All three are decided under the lock that a stance posted meanwhile takes too. An accepted goal drives the walk's
    // sticks until it ends or an operator takes the walk back. A move of a walk over the map is refused if there was
    // another takeover than it names, and is heard from the end of its scan on, however long it took to plan.
    GoalPost postGoal(const Goal &goal, const CommandMsg &style, GaitType gait, Stance stance, GoalOwner owner,
                      unsigned long nowMs, std::optional<RoomMove> move = std::nullopt) {
        std::lock_guard<std::mutex> lock(_mutex);
        if (move && move->takeovers != _takeover.count) return GoalPost::TAKEN_OVER;
        if (move && static_cast<long>(nowMs - move->scanMs) > static_cast<long>(SCAN_SILENCE_MS))
            return GoalPost::SCAN_TOO_OLD;
        if (handheldDrivingLocked(nowMs)) return GoalPost::HANDHELD_DRIVES;
        if (!gaitOfferedLocked(gait)) return GoalPost::NOT_OFFERED;
        if (stance != _stanceRequest.value_or(_stance)) return GoalPost::STANCE_CHANGED;
        if (!(owner == ROOM_WALK)) takeOverLocked(WalkTakeover::OTHER_GOAL);
        _goal = GoalRequest {goal, style, gait, ++_goalCount, stance};
        _goalOwner = owner;
        _ownerHeardMs = move ? move->scanMs : nowMs;
        _goalDrives = true;
        // Whatever ended the goal before is done with: a cancel from now on is this goal's.
        _goalCancelRequested = false;
        return GoalPost::ACCEPTED;
    }

    // Any task: ends the goal driving the walk, if any, and a walk over the map.
    void cancelGoal() {
        std::lock_guard<std::mutex> lock(_mutex);
        cancelGoalLocked();
        takeOverLocked(WalkTakeover::STOP);
    }

    // Mapping task: ends the move of its own walk over the map, which goes on.
    void endRoomMove() {
        std::lock_guard<std::mutex> lock(_mutex);
        if (_goalOwner == ROOM_WALK) cancelGoalLocked();
    }

    // Mapping task: from here to the end of the walk over the map, or its takeover, centred commands are dropped
    // between two of its moves as they are during one, or the app's heartbeat would change the posture at every stop.
    void beginRoomWalk(uint32_t takeovers) {
        std::lock_guard<std::mutex> lock(_mutex);
        _roomWalks = takeovers == _takeover.count;
    }
    void endRoomWalk() {
        std::lock_guard<std::mutex> lock(_mutex);
        _roomWalks = false;
    }

    // Any task: ends a walk over the map and its move, and no other goal.
    void takeOver(WalkTakeover by) {
        std::lock_guard<std::mutex> lock(_mutex);
        takeOverLocked(by);
    }

    // Any task.
    WalkTakeovers takeovers() const {
        std::lock_guard<std::mutex> lock(_mutex);
        return _takeover;
    }

    // Adapter task: a client left. The goal it asked for ends; another client's does not.
    void clientGone(GoalOwner owner) {
        std::lock_guard<std::mutex> lock(_mutex);
        if (owner == _goalOwner) cancelGoalLocked();
    }

    // Adapter task: a client sent something, which keeps the goal it owns.
    void ownerHeard(GoalOwner owner, unsigned long nowMs) {
        std::lock_guard<std::mutex> lock(_mutex);
        if (_goalDrives && owner == _goalOwner) _ownerHeardMs = nowMs;
    }

    // Command worker. A command is a full snapshot of the sticks and sliders, so the newest replaces one not yet taken.
    //
    // While the handheld drives, a client's command is dropped, centred or not: the app's heartbeat would stop the
    // handheld's walk for a tick and move its posture. The handheld's own centred frame is its stop, and is walked.
    // After the window the robot stays stopped: a client's off-centre stick is dropped until a client has sent a
    // centred command, so neither a script's keep-alive nor a stick the app held through the drive restarts the walk
    // by itself while that client is the only one. Commands carry no client identity, so one centred command ends the
    // wait for every client; the app and the scripts are last-writer-wins between themselves anyway. A dropped command
    // is no command to the dead-man either. A stick dropped for that wait still ends a walk over the map.
    //
    // Outside the window, the handheld's centred frames, which it sends whenever it is switched on, are dropped whole
    // while a client's command that got past the handheld is in force (a heartbeat a goal swallowed included), so an
    // idle handheld neither stops that client's walk nor moves its posture. With no client command in force they are
    // the handheld's commands, so a handheld on its own holds its trim and the dead-man watches it.
    //
    // While a goal drives the walk, a centred command is dropped whole, posture included: these are the heartbeats of
    // the app, the facade and the ESP-NOW controller. An off-centre stick, or the handheld moving any of its own,
    // takes the walk back: the goal ends, never writes the sticks again, and the command is walked.
    void postCommand(const CommandMsg &c, unsigned long nowMs) {
        std::lock_guard<std::mutex> lock(_mutex);
        const bool handheldMoving = c.origin == CommandOrigin::HANDHELD_MOVING;
        const bool steers = c.lx != 0.f || c.ly != 0.f || c.rx != 0.f;
        if (handheldMoving) {
            _handheldMovedMs = nowMs;
            _handheldMoved = true;
            _clientsWaitForCentre = true;
            takeOverLocked(WalkTakeover::HANDHELD);
        } else if (c.origin == CommandOrigin::CLIENT) {
            if (handheldDrivingLocked(nowMs)) return;
            if (_clientsWaitForCentre) {
                if (steers) {
                    takeOverLocked(WalkTakeover::STICK);
                    return;
                }
                _clientsWaitForCentre = false;
            }
            _clientHeardMs = nowMs;
            _clientHeard = true;
            if (steers) takeOverLocked(WalkTakeover::STICK);
        } else if (!handheldDrivingLocked(nowMs) && clientInForceLocked(nowMs)) {
            return;
        }
        if ((_goalDrives || _roomWalks) && !handheldMoving && !steers) return;
        if (_goalDrives) {
            _goalDrives = false;
            _goalCancelRequested = true;
        }
        _command = c;
        _commandMs = nowMs;
    }

    // Mode worker, and the control task for its own hand-back, so the hand-back queues behind every mode that arrived
    // before it. Modes are never merged, since a borrow and a hand-back are decided against the mode they find. A mode
    // for which the arbiter, judging from the mode applied last and the runner's `busy` now, applies anything but WALK
    // ends the goal driving the walk on arrival, since a goal walks in WALK. An APPLIED is no request. A full queue
    // drops its oldest, so the newest intent, a DEACTIVATED above all, is kept.
    void postMode(const ModeMsg &m, bool busy) {
        if (m.kind == ModeMsgKind::APPLIED) return;
        std::lock_guard<std::mutex> lock(_mutex);
        if (_modes.count == MODE_DEPTH) {
            std::move(std::begin(_modes.items) + 1, std::end(_modes.items), std::begin(_modes.items));
            --_modes.count;
            ++_modes.dropped;
        }
        _modes.items[_modes.count++] = m;
        const ModeArbiterDecision d = decideMode({_applied.mode, _applied.borrowed, _applied.previous, m.mode, m.kind,
                                                  busy, _applied.idleHeld, _crab, WALKS_POLICY});
        if (d.action == ModeArbiterDecision::APPLY && d.mode != MOTION_STATE::WALK) {
            cancelGoalLocked();
            takeOverLocked(WalkTakeover::MODE);
        }
    }

    // Adapter task: a servo's joint angle, dragged on the app's 3D model. A joint moves the robot only in IDLE, so it
    // is dropped on arrival unless the mode applied last is IDLE, and the control task drops it again unless the modes
    // it takes before it leave the robot in IDLE. A drag is a stream of positions, so the newest per servo replaces one
    // not yet taken.
    void postJoint(int servo, float degrees) {
        std::lock_guard<std::mutex> lock(_mutex);
        if (_applied.mode != MOTION_STATE::IDLE) return;
        _joints.degrees[servo] = degrees;
        _joints.servos |= 1u << servo;
    }

    // Adapter task: every servo to its centre pulse, as the calibration page asks. False, nothing asked, unless the
    // mode applied last is IDLE and no mode is queued, since a queued mode is applied first and may leave IDLE; so a
    // centring taken comes before every mode taken with it. It moves every servo, so it replaces the joints posted
    // before it, and the joints posted after it are written after it.
    bool postCentreServos() {
        std::lock_guard<std::mutex> lock(_mutex);
        if (_applied.mode != MOTION_STATE::IDLE || _modes.count > 0) return false;
        _centreServos = true;
        _joints = {};
        return true;
    }

    // Adapter task: the servo page's switch, which wakes the boards or puts them to sleep whatever the mode. The
    // control task alone writes the pulses and the driven servos those change, so it applies the switch at its next
    // take, before the modes taken with it: a mode taken in the same tick, a DEACTIVATED above all, has the last word.
    void postServoSwitch(bool on) {
        std::lock_guard<std::mutex> lock(_mutex);
        _servoSwitch = on;
        takeOverLocked(WalkTakeover::SERVOS);
    }

    // Power task: the robot is to sit down and switch its servos off, whatever a client asks meanwhile.
    void postSitDown() {
        std::lock_guard<std::mutex> lock(_mutex);
        _sitDown = true;
        cancelGoalLocked();
        takeOverLocked(WalkTakeover::SERVOS);
    }

    // Any task: the mode the control task applied last, which is the mode the robot reports; a mode still queued is not
    // the robot's yet.
    MOTION_STATE appliedMode() const {
        std::lock_guard<std::mutex> lock(_mutex);
        return _applied.mode;
    }

    // Any task: whether the animation calls are to be honoured, the mode being ANIMATE or a play's borrow of it queued
    // and so to be applied at the next take. The play such a borrow follows is already loaded, so a stop, a pose or a
    // lost control that arrives before the borrow is applied still reaches it.
    bool animating() const {
        std::lock_guard<std::mutex> lock(_mutex);
        const ModeMsg *end = _modes.items + _modes.count;
        return _applied.mode == MOTION_STATE::ANIMATE ||
               std::any_of(_modes.items, end, [](const ModeMsg &m) { return m.kind == ModeMsgKind::BORROW; });
    }

    // Control task, as it applies or keeps each mode it took, before it reports it, and as IDLE writes a servo.
    void noteMode(const ModeState &applied) {
        std::lock_guard<std::mutex> lock(_mutex);
        _applied = applied;
    }

    // Gait worker. A goal's timeout was reckoned at its gait's pace, so a gait other than the one selected ends it, on
    // arrival: a newer gait replacing this one before the take ends nothing more.
    void postGait(GaitType gait) {
        std::lock_guard<std::mutex> lock(_mutex);
        if (gait != _selection) {
            cancelGoalLocked();
            takeOverLocked(WalkTakeover::GAIT);
        }
        _selection = gait;
        _gait = gait;
    }

    // Adapter task, before a gait is published or a goal accepted: whether the robot offers the gait. A gait that walks
    // only the default stance (defaultStanceOnly) is not offered while the crab is selected (a crab posted but not yet
    // taken included) or while the feet still stand on or step from it.
    bool gaitOffered(GaitType gait) const {
        std::lock_guard<std::mutex> lock(_mutex);
        return gaitOfferedLocked(gait);
    }

    // Adapter task: a client's gait refused (gaitOffered), which the control task answers with the gait in force.
    void postGaitRefused() {
        std::lock_guard<std::mutex> lock(_mutex);
        _gaitRefused = true;
    }

    // Adapter task: a stance asked for, the newest replacing one not yet taken. One other than the stance selected last
    // ends the goal driving the walk, on arrival, as a gait does: its pace was reckoned in the stance it started in.
    void postStance(Stance stance) {
        std::lock_guard<std::mutex> lock(_mutex);
        if (stance != _stanceRequest.value_or(_stance)) {
            cancelGoalLocked();
            takeOverLocked(WalkTakeover::GAIT);
        }
        _stanceRequest = stance;
    }

    // Any task: the stance selected last, a stance posted but not yet taken included, which a goal accepted now walks.
    Stance stanceSelected() const {
        std::lock_guard<std::mutex> lock(_mutex);
        return _stanceRequest.value_or(_stance);
    }

    // Control task, as it takes a stance and as the feet step onto or off the crab: the stance in force, and whether
    // the crab is in force or the feet still stand on or step from it, which a mode posted next is decided against.
    void noteStance(Stance stance, bool crab) {
        std::lock_guard<std::mutex> lock(_mutex);
        _stance = stance;
        _crab = crab;
    }

    // Control task, whenever it sends the gait's feet elsewhere: the feet the robot stands on, which an animation is
    // validated on (MotionService::validateAnimation), copied, so the adapter task never reads them as they change.
    void noteFeet(const float (&feet)[6][4]) {
        std::lock_guard<std::mutex> lock(_mutex);
        std::copy(&feet[0][0], &feet[0][0] + 6 * 4, &_feet[0][0]);
    }

    // Any task: the feet the control task noted last.
    void feet(float (&out)[6][4]) const {
        std::lock_guard<std::mutex> lock(_mutex);
        std::copy(&_feet[0][0], &_feet[0][0] + 6 * 4, &out[0][0]);
    }

    // Control task: a goal's own gait becomes the selection, which ends nothing; its publish is not delivered back. A
    // gait posted since the take is the one the next take puts in force, so it stays selected, and the goal, which
    // would wait for its own gait, ends unless that is the gait posted.
    void selectGait(GaitType gait) {
        std::lock_guard<std::mutex> lock(_mutex);
        if (!_gait)
            _selection = gait;
        else if (*_gait != gait)
            cancelGoalLocked();
    }

    // Any task: the control task zeroes the pose before its next update. Refused while a goal drives, whose origin the
    // pose is, and for the whole of a walk over the map.
    bool requestOdometryReset() {
        std::lock_guard<std::mutex> lock(_mutex);
        if (_goalDrives || _roomWalks) return false;
        _odometryReset = true;
        return true;
    }

    // Any task: the newest goal's status, one accepted but not yet taken as settling, with the pose of the last tick.
    socket_message_GoalStatus goalStatus() const {
        std::lock_guard<std::mutex> lock(_mutex);
        socket_message_GoalStatus s =
            _goal ? goalStatusOf(_goal->id, GoalState::SETTLING, _goal->goal, 0.f, 0) : _goalStatus;
        s.x = _odometry.x;
        s.y = _odometry.y;
        s.yaw = _odometry.yaw;
        return s;
    }

    // Any task: the pose of the last tick, whole.
    OdometryEstimate odometry() const {
        std::lock_guard<std::mutex> lock(_mutex);
        return _odometry;
    }

    // Control task: the pose the odometry moved to.
    void noteOdometry(const OdometryEstimate &pose) {
        std::lock_guard<std::mutex> lock(_mutex);
        _odometry = pose;
    }

    // Control task, at the start of every tick: what arrived since the last take. A goal whose end was asked for no
    // longer drives the walk from here on. Its clock is read before the lock, so an owner heard in between is heard
    // after it: the silence is a signed difference.
    Mail take(unsigned long nowMs) {
        std::lock_guard<std::mutex> lock(_mutex);
        const long ownerSilenceMs = static_cast<long>(nowMs - _ownerHeardMs);
        const bool roomWalks = _goalOwner == ROOM_WALK;
        const bool ownerSilent = _goalDrives && _goalOwner.adapter &&
                                 ownerSilenceMs > static_cast<long>(roomWalks ? SCAN_SILENCE_MS : OWNER_SILENCE_MS);
        if (ownerSilent && roomWalks) takeOverLocked(WalkTakeover::NO_SCAN);
        Mail mail;
        mail.modes = std::exchange(_modes, Modes {});
        mail.command = std::exchange(_command, std::nullopt);
        mail.commandMs = _commandMs;
        mail.gait = std::exchange(_gait, std::nullopt);
        mail.stance = std::exchange(_stanceRequest, std::nullopt);
        // A stance taken is noted at once, so a gait or a goal judged before the control task takes it in this tick
        // finds it; the control task notes the stance in force again as it takes or refuses it (noteStance).
        if (mail.stance) {
            _stance = *mail.stance;
            _crab = _crab || *mail.stance == Stance::CRAB;
        }
        mail.goal = std::exchange(_goal, std::nullopt);
        mail.goalCancelled = std::exchange(_goalCancelRequested, false) || ownerSilent;
        mail.goalDriveEnded = mail.goalCancelled && std::exchange(_goalDrives, false);
        mail.odometryReset = std::exchange(_odometryReset, false);
        mail.joints = std::exchange(_joints, Joints {});
        mail.centreServos = std::exchange(_centreServos, false);
        mail.gaitRefused = std::exchange(_gaitRefused, false);
        mail.servoSwitch = std::exchange(_servoSwitch, std::nullopt);
        mail.sitDown = std::exchange(_sitDown, false);
        mail.handheldDriving = _handheldDriving = handheldDrivingLocked(nowMs);
        // A lapsed window is forgotten, or the signed difference would reopen it half the clock's range later.
        if (!_handheldDriving) _handheldMoved = false;
        if (!clientInForceLocked(nowMs)) _clientHeard = false;
        return mail;
    }

    // Any task: whether the handheld drove at the last take, as the robot reports it.
    bool handheldDriving() const {
        std::lock_guard<std::mutex> lock(_mutex);
        return _handheldDriving;
    }

    // Control task: the goal no longer drives the walk. False when it did not, since an operator took the walk back.
    bool endGoalDrive() {
        std::lock_guard<std::mutex> lock(_mutex);
        return std::exchange(_goalDrives, false);
    }

    // Whether a goal drives the walk's sticks. A command posted after the read takes them back from the next tick.
    bool goalDrives() const {
        std::lock_guard<std::mutex> lock(_mutex);
        return _goalDrives;
    }

    // Control task: the status last pushed.
    void report(const socket_message_GoalStatus &status) {
        std::lock_guard<std::mutex> lock(_mutex);
        _goalStatus = status;
    }

  private:
    mutable std::mutex _mutex;
    Modes _modes;
    ModeState _applied; // as the control task noted it last
    std::optional<CommandMsg> _command;
    unsigned long _commandMs = 0;
    std::optional<GaitType> _gait;
    GaitType _selection = STARTING_GAIT; // the gait selected last, from the gait MotionService starts in
    std::optional<Stance> _stanceRequest;
    Stance _stance = Stance::DEFAULT; // the stance in force, as the control task noted it last
    bool _crab = false;               // the crab is in force, or the feet stand on or step from it
    float _feet[6][4] = {};           // the feet the robot stands on, as the control task noted them last
    std::optional<GoalRequest> _goal;
    uint32_t _goalCount = 0;
    GoalOwner _goalOwner {};
    unsigned long _ownerHeardMs = 0;
    // A goal drives the walk's sticks from its acceptance until it ends or an operator takes the walk back.
    bool _goalDrives = false;
    bool _goalCancelRequested = false;
    WalkTakeovers _takeover;
    bool _roomWalks = false;
    socket_message_GoalStatus _goalStatus = socket_message_GoalStatus_init_zero;
    bool _odometryReset = false;
    Joints _joints;
    bool _centreServos = false;
    bool _gaitRefused = false;
    std::optional<bool> _servoSwitch;
    bool _sitDown = false;
    OdometryEstimate _odometry {};
    // The arrival of the handheld's last frame with a stick off centre, until the first take past its window.
    unsigned long _handheldMovedMs = 0;
    bool _handheldMoved = false;
    // From the handheld's moving until a client's centred command after its window.
    bool _clientsWaitForCentre = false;
    bool _handheldDriving = false; // at the last take
    // The arrival of a client's last command that the handheld left through, until the first take past
    // CLIENT_IN_FORCE_MS.
    unsigned long _clientHeardMs = 0;
    bool _clientHeard = false;

    void cancelGoalLocked() {
        if (_goalDrives) _goalCancelRequested = true;
    }

    void takeOverLocked(WalkTakeover by) {
        _takeover = {_takeover.count + 1, by};
        _roomWalks = false;
        if (_goalOwner == ROOM_WALK) cancelGoalLocked();
    }

    bool gaitOfferedLocked(GaitType gait) const {
        return robotWalks(gait) && (!defaultStanceOnly(gait) || !(_crab || _stanceRequest == Stance::CRAB));
    }

    // A poster reads its clock before the lock, so a frame posted after that read carries a later time: the difference
    // is signed, as the owner's silence is.
    bool handheldDrivingLocked(unsigned long nowMs) const {
        return _handheldMoved && static_cast<long>(nowMs - _handheldMovedMs) < static_cast<long>(HANDHELD_PRIORITY_MS);
    }

    bool clientInForceLocked(unsigned long nowMs) const {
        return _clientHeard && static_cast<long>(nowMs - _clientHeardMs) < static_cast<long>(CLIENT_IN_FORCE_MS);
    }
};
