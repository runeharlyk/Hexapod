#pragma once

#include <esp_timer.h>
#include <event_bus.h>
#include <hexapod.h>
#include <mapping/map_tiles.h>
#include <mapping/room_navigation.h>
#include <platform_shared/message.pb.h>
#include <telemetry/spsc_ring.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <mutex>
#include <optional>
#include <utility>

namespace mapping {

using MappingStatusBus = EventBus<socket_message_MappingStatus, 4, 2, 1>;
using MapPoseBus = EventBus<socket_message_MapPose, 4, 2, 1>;

/**
 * The robot's mapping and its walks over the map: takes the lidar's packets and the control task's motion, runs
 * RoomNavigation on a task of its own, step by step, and hands its moves to the motion.
 *
 * Nothing but goTo() starts a walk. It ends for good on every takeover the motion's inbox counts, which the control
 * task stops the robot for by itself however long a step of this task takes: a stop, a stick, another mode or gait, a
 * tilt, the mapping switched off or its map cleared, a scan older than MotionInbox::SCAN_SILENCE_MS. A scan that shows
 * no more than what covers the lidar counts as none, and so does, for a straight walk, one that shows nothing where it
 * leads (Scan::shows). It ends as well on a place in doubt or unsure, a client that left or fell silent and, if the
 * ground sensor saw when it began, on that sensor's silence.
 */
class RoomWalk {
  public:
    static constexpr float SPEED =
        1.0f; // of its gait's top speed at the neutral posture, as simulated on the first robot
    // With a ground sensor, which knows an edge met at 45 deg only 0.37 m ahead of the body's middle: from this speed
    // the robot in use, then at 0.21 m/s, stops with its nearer foot before it (simulated: 0.35 m), from its top speed
    // 2 cm past it. The new robot's top speed is 0.20 m/s, and it stops in as short a way.
    static constexpr float WATCHING_SPEED = NEW_LEGS ? 1.0f : 0.6f;
    static constexpr int64_t LIDAR_SILENCE_US = 300000;
    static constexpr int64_t LINK_SILENCE_US = 2000000;
    static constexpr int64_t MOTION_SILENCE_US = 100000; // the IMU is read every 25 ms
    static constexpr int64_t GROUND_SILENCE_US = 500000; // 7 looks: some 5 cm of way
    // In a row, of moves whose scan was too old once they were planned: the robot is too slow to walk by its map.
    static constexpr int MOST_LATE_MOVES = 20;

    struct Answer {
        uint32_t status;
        const char* reason;
    };

    RoomWalk(
        Hexapod& robot, const RobotShape& shape, void (*rest)() = [] {})
        : _robot(robot),
          _looksAtGround(shape.ground.has_value()),
          _navigation(shape, shape.ground ? WATCHING_SPEED : SPEED, rest) {}

    /** Lidar task: a packet, and when its last byte arrived. One that finds the ring full is lost. */
    void addPacket(const ld500::Packet& packet, int64_t arrivalUs) {
        if (_on) _packets.push({packet, arrivalUs});
    }

    /** Ground sensor's task. One that finds the ring full is lost. */
    void addLook(const GroundLook& look) {
        if (_on) _looks.push(look);
    }

    /** Control task, after each tick. */
    void noteMotion(int64_t nowUs) {
        if (!_on) return;
        if (const std::optional<MotionSample> sample = _robot.bodyMotion(nowUs)) _samples.push(*sample);
    }

    // Any task from here on.

    /** Off, it ends the walk and a goal that waits, however soon it is switched on again. */
    void setMapping(bool on) {
        _on = on;
        if (!on) forgetMap(socket_message_MapState_MAP_OFF, WalkTakeover::MAPPING_OFF);
    }
    bool mapping() const { return _on; }
    void clearMap() {
        _clearAsked = true;
        forgetMap(socket_message_MapState_MAP_NO_SCANS, WalkTakeover::MAP_CLEARED);
    }
    /** Whether a walk goes on without the client that asked for it. */
    void setWalksWithoutApp(bool walks) { _walksWithoutApp = walks; }

    /** Whether the user vouches that the home has no drop. Then the robot does not look at every floor first. */
    void setNoOpenStairs(bool none) { _noOpenStairs = none; }

    Answer goTo(const Point& goal, GoalOwner client) {
        if (!std::isfinite(goal.x) || !std::isfinite(goal.y) || !Grid::contains(Grid::cellAt(goal)))
            return {400, "The goal is off the map"};
        if (!client.leavingIsReported) return {409, "Over USB a closed app goes unnoticed: use WiFi or Bluetooth"};
        // Before the checks, so that whatever comes after them ends the walk.
        const uint32_t takeovers = _robot.motion().takeovers().count;
        const MOTION_STATE mode = _robot.motion().appliedMode();
        if (mode != MOTION_STATE::STAND && mode != MOTION_STATE::WALK)
            return {409, "Only a standing or walking robot takes a goal"};
        if (_robot.motion().standingUp()) return {409, "The robot is still standing up"};
        if (!_robot.imuPresent()) return {409, "The robot has no IMU to watch its tilt with"};
        if (_robot.motion().handheldDriving()) return {409, "The handheld controller is driving"};
        std::lock_guard<std::mutex> lock(_mutex);
        if (_status.map == socket_message_MapState_MAP_UNSURE)
            return {409, "The robot is unsure of its place along the walls"};
        if (_status.map != socket_message_MapState_MAP_TRACKING)
            return {409, "The robot does not know its place on a map"};
        _asked = Journey {goal, client, takeovers, _status.walk_id + 1};
        _clientHeardUs = esp_timer_get_time();
        _status.walk = socket_message_RoomWalkState_ROOM_WALK_WAITING;
        _status.end = socket_message_RoomWalkEnd_ROOM_WALK_UNDER_WAY;
        _status.walk_id = _asked->id;
        _status.goal_x = goal.x;
        _status.goal_y = goal.y;
        _status.new_ways = _status.path_cm_count = 0;
        return {202, ""};
    }

    void clientHeard(GoalOwner client) {
        std::lock_guard<std::mutex> lock(_mutex);
        if (client == _client || (_asked && client == _asked->client)) _clientHeardUs = esp_timer_get_time();
    }

    /** The next client on its id is another one: from here on nobody can keep its walk going. */
    void clientGone(GoalOwner client) {
        std::lock_guard<std::mutex> lock(_mutex);
        if (client == _client) _client = {};
        if (_asked && client == _asked->client) _asked->client = {};
    }

    socket_message_MappingStatus status() const {
        std::lock_guard<std::mutex> lock(_mutex);
        return _status;
    }

    const MapTiles& tiles() const { return _tiles; }

    // The mapping's task.

    /** Takes in what has arrived. To be called every few milliseconds; a step with a scan takes its time. */
    void step() {
        const int64_t nowUs = esp_timer_get_time();
        const std::optional<Journey> asked = takeAsked();
        if (!_on)
            _running = false;
        else if (!std::exchange(_running, true))
            start(nowUs);
        if (_clearAsked.exchange(false)) {
            _navigation.restart();
            _tiles.clear();
        }
        const bool scanned = _on && drain(nowUs);
        if (asked) {
            _robot.endRoomMove();
            _journey = *asked;
            _journey.watched = groundSeen(nowUs);
            _lateMoves = 0;
            _navigation.goTo(asked->goal, nowUs, _journey.watched && !_noOpenStairs);
            _robot.beginRoomWalk(asked->takeovers);
        }
        // Also when no scan comes, and before a scan could ask for another move.
        guard(nowUs);
        if (scanned) takeIn(nowUs);
        publish(nowUs);
    }

    const RoomNavigation& navigation() const { return _navigation; }

  private:
    struct Journey {
        Point goal;
        GoalOwner client;
        uint32_t takeovers = 0; // counted when it was asked for
        uint32_t id = 0;
        bool watched = false; // the ground sensor saw as it began
    };
    struct TimedPacket {
        ld500::Packet packet;
        int64_t arrivalUs;
    };

    // The widest gaps that lasted three scans, as only those end a walk (LIDAR_SILENCE_US).
    class LastingGaps {
      public:
        void add(const Gaps& gaps) {
            _last[_next++ % _last.size()] = gaps;
            const auto [a, b, c] = _last;
            _widest.unseen = std::max(_widest.unseen, std::min({a.unseen, b.unseen, c.unseen}));
            _widest.selfFilled = std::max(_widest.selfFilled, std::min({a.selfFilled, b.selfFilled, c.selfFilled}));
        }
        const Gaps& widest() const { return _widest; }

      private:
        std::array<Gaps, 3> _last {};
        unsigned _next = 0;
        Gaps _widest;
    };

    static JourneyEnd endOf(WalkTakeover by) {
        switch (by) {
            case WalkTakeover::HANDHELD: return JourneyEnd::HANDHELD;
            case WalkTakeover::STICK: return JourneyEnd::STICK;
            case WalkTakeover::MODE: return JourneyEnd::MODE;
            case WalkTakeover::GAIT: return JourneyEnd::GAIT;
            case WalkTakeover::OTHER_GOAL: return JourneyEnd::OTHER_GOAL;
            case WalkTakeover::TILT: return JourneyEnd::TILTED;
            case WalkTakeover::SERVOS: return JourneyEnd::SERVOS;
            case WalkTakeover::NO_SCAN: return JourneyEnd::NO_SCAN;
            case WalkTakeover::MAPPING_OFF: return JourneyEnd::MAPPING_OFF;
            case WalkTakeover::MAP_CLEARED: return JourneyEnd::PLACE_LOST;
            case WalkTakeover::NONE:
            case WalkTakeover::STOP: break;
        }
        return JourneyEnd::STOPPED;
    }

    // The state comes first: a goal judged by the state before it has then counted its takeovers before this one.
    void forgetMap(socket_message_MapState now, WalkTakeover by) {
        {
            std::lock_guard<std::mutex> lock(_mutex);
            _status.map = now;
        }
        _robot.takeRoomWalkOver(by);
    }

    std::optional<Journey> takeAsked() {
        std::lock_guard<std::mutex> lock(_mutex);
        if (_asked) _client = _asked->client;
        return std::exchange(_asked, std::nullopt);
    }

    // What lies in the rings is from before the mapping was last switched off.
    void start(int64_t nowUs) {
        _packets.discard();
        _samples.discard();
        _looks.discard();
        _packetUs = _sampleUs = _sawUs = _sawAheadUs = _sawBehindUs = nowUs;
        _navigation.doubtPlace();
        _completed = _takenIn = 0;
        _pose = socket_message_MapPose_init_zero;
        _gapsAhead = _gapsBehind = {};
    }

    // True when at least one revolution was completed; only the newest is kept, so a slow task takes in fewer.
    bool drain(int64_t nowUs) {
        for (MotionSample sample; _samples.pop(sample);) {
            _navigation.addMotion(sample);
            _sampleUs = sample.timeUs;
        }
        for (GroundLook look; _looks.pop(look);) act(_navigation.addGround(look));
        const uint32_t before = _completed;
        for (TimedPacket p; _packets.pop(p);) {
            _packetUs = p.arrivalUs;
            if (!_navigation.addPacket(p.packet, p.arrivalUs)) continue;
            _completed++;
            const Scan& scan = _navigation.scan();
            if (!scan.covered()) _sawUs = scan.timeUs;
            const Gaps ahead = _navigation.navigator().gapsInWay(scan, false);
            const Gaps behind = _navigation.navigator().gapsInWay(scan, true);
            if (Scan::shows(ahead)) _sawAheadUs = scan.timeUs;
            if (Scan::shows(behind)) _sawBehindUs = scan.timeUs;
            _gapsAhead.add(ahead);
            _gapsBehind.add(behind);
        }
        // It may have been carried away unseen.
        if (nowUs - _packetUs > LIDAR_SILENCE_US || covered() || nowUs - _sampleUs > MOTION_SILENCE_US)
            _navigation.doubtPlace();
        return _completed != before;
    }

    // Of late, by the packets' own time: however long a step took, its scans came one after the other.
    bool covered() const { return _packetUs - _sawUs > LIDAR_SILENCE_US; }

    // The end of the last scan by which the move under way, or about to begin, may go on.
    int64_t sawWayUs() const {
        const std::optional<bool> backwards = _navigation.navigator().walksBackwards();
        if (!backwards) return _sawUs;
        return std::min(_sawUs, *backwards ? _sawBehindUs : _sawAheadUs);
    }
    bool wayCovered() const { return _packetUs - sawWayUs() > LIDAR_SILENCE_US; }

    void guard(int64_t nowUs) {
        if (!_navigation.navigator().active()) return;
        const WalkTakeovers now = _robot.motion().takeovers();
        const MOTION_STATE mode = _robot.motion().appliedMode();
        if (now.count != _journey.takeovers)
            endJourney(endOf(now.last));
        else if (mode != MOTION_STATE::STAND && mode != MOTION_STATE::WALK)
            endJourney(JourneyEnd::MODE);
        else if (nowUs - _packetUs > LIDAR_SILENCE_US || wayCovered())
            endJourney(JourneyEnd::NO_SCAN);
        else if (!_walksWithoutApp && clientSilentUs(nowUs) > LINK_SILENCE_US)
            endJourney(JourneyEnd::LINK_LOST);
        else if (_journey.watched && !groundSeen(nowUs))
            endJourney(JourneyEnd::GROUND_UNSEEN);
    }

    bool groundSeen(int64_t nowUs) const {
        const std::optional<int64_t> seen = _navigation.groundSeenUs();
        return seen && nowUs - *seen <= GROUND_SILENCE_US;
    }

    int64_t clientSilentUs(int64_t nowUs) const {
        std::lock_guard<std::mutex> lock(_mutex);
        return nowUs - _clientHeardUs;
    }

    void endJourney(JourneyEnd why) {
        if (!_navigation.navigator().active()) return;
        _navigation.stop(why);
        _robot.endRoomMove();
        _robot.endRoomWalk();
    }

    void takeIn(int64_t nowUs) {
        const auto state = static_cast<GoalState>(_robot.motion().goalStatus().state);
        const MotionRequest request = _navigation.update(nowUs, state);
        _robot.scanTakenIn(sawWayMs());
        act(request);
        if (!_navigation.navigator().active()) _robot.endRoomWalk();
        _tiles.update(_navigation.localizer().map(), _navigation.low());
        _takenIn++;
        const auto tookUs = static_cast<uint32_t>(esp_timer_get_time() - nowUs);
        _pose.scan_us = tookUs;
        switch (_navigation.lastWork()) {
            case RoomNavigation::Work::SCAN: _pose.worst_scan_us = std::max(_pose.worst_scan_us, tookUs); break;
            case RoomNavigation::Work::PLAN: _pose.plan_us = tookUs; break;
            case RoomNavigation::Work::SEARCH: _pose.search_us = tookUs; break;
        }
        const Localizer& localizer = _navigation.localizer();
        const Pose& at = localizer.atLastScan().pose;
        _pose.x = at.x;
        _pose.y = at.y;
        _pose.yaw = at.yaw;
        _pose.map_version = _tiles.version();
        _pose.fit_percent = static_cast<uint32_t>(std::lround(100 * localizer.fit().share()));
        _pose.scans_missed = _completed - _takenIn;
        _pose.gap_ahead_deg = Scan::SIGHT_DEG * _gapsAhead.widest().unseen;
        _pose.self_ahead_deg = Scan::SIGHT_DEG * _gapsAhead.widest().selfFilled;
        _pose.gap_behind_deg = Scan::SIGHT_DEG * _gapsBehind.widest().unseen;
        _pose.self_behind_deg = Scan::SIGHT_DEG * _gapsBehind.widest().selfFilled;
        MapPoseBus::publish(_pose);
    }

    unsigned long sawWayMs() const { return static_cast<unsigned long>(sawWayUs() / 1000); }

    void act(const MotionRequest& request) {
        if (request.cancel) _robot.endRoomMove();
        if (!request.start) return;
        if (wayCovered()) return endJourney(JourneyEnd::NO_SCAN);
        const int answer = _robot.startRoomMove(*request.start, {_journey.takeovers, sawWayMs()});
        if (answer == MotionService::SCAN_TOO_OLD && ++_lateMoves < MOST_LATE_MOVES) return _navigation.notBegun();
        if (answer == 202) {
            _lateMoves = 0;
            return;
        }
        const WalkTakeovers now = _robot.motion().takeovers();
        endJourney(now.count != _journey.takeovers ? endOf(now.last) : JourneyEnd::REFUSED);
    }

    socket_message_MapState mapState(int64_t nowUs) const {
        if (!_on) return socket_message_MapState_MAP_OFF;
        if (_clearAsked || nowUs - _packetUs > LIDAR_SILENCE_US) return socket_message_MapState_MAP_NO_SCANS;
        if (nowUs - _sampleUs > MOTION_SILENCE_US) return socket_message_MapState_MAP_PAUSED;
        if (covered()) return socket_message_MapState_MAP_NO_SCANS;
        const Localizer& localizer = _navigation.localizer();
        switch (localizer.tracking()) {
            case Tracking::STARTING: return socket_message_MapState_MAP_NO_SCANS;
            case Tracking::TRACKING:
                if (!localizer.sure()) return socket_message_MapState_MAP_PAUSED;
                return localizer.unsure() ? socket_message_MapState_MAP_UNSURE : socket_message_MapState_MAP_TRACKING;
            case Tracking::LOST: break;
        }
        return socket_message_MapState_MAP_LOST;
    }

    // The status goes out on a change alone, and with no lock held.
    void publish(int64_t nowUs) {
        const Navigator& navigator = _navigation.navigator();
        {
            std::lock_guard<std::mutex> lock(_mutex);
            _status.map = mapState(nowUs);
            _status.ground = !_looksAtGround     ? socket_message_GroundSensorState_GROUND_NO_SENSOR
                             : groundSeen(nowUs) ? socket_message_GroundSensorState_GROUND_SEEN
                                                 : socket_message_GroundSensorState_GROUND_UNSEEN;
            // A walk asked for since this step began has set the rest.
            if (!_asked && _journey.id != 0) {
                _status.walk = static_cast<socket_message_RoomWalkState>(navigator.state());
                _status.end = static_cast<socket_message_RoomWalkEnd>(navigator.ended());
                _status.new_ways = navigator.newWays();
                const Path& path = navigator.path();
                _status.path_cm_count = navigator.active() ? 2 * path.count : 0;
                for (size_t i = 0; 2 * i < _status.path_cm_count; i++) {
                    _status.path_cm[2 * i] = static_cast<int16_t>(std::lround(100 * path.corners[i].x));
                    _status.path_cm[2 * i + 1] = static_cast<int16_t>(std::lround(100 * path.corners[i].y));
                }
            }
            if (same(_status, _published)) return;
            _published = _status;
        }
        MappingStatusBus::publish(_published);
    }

    static bool same(const socket_message_MappingStatus& a, const socket_message_MappingStatus& b) {
        return a.map == b.map && a.walk == b.walk && a.end == b.end && a.walk_id == b.walk_id && a.goal_x == b.goal_x &&
               a.goal_y == b.goal_y && a.new_ways == b.new_ways && a.ground == b.ground &&
               a.path_cm_count == b.path_cm_count && std::equal(a.path_cm, a.path_cm + a.path_cm_count, b.path_cm);
    }

    Hexapod& _robot;
    const bool _looksAtGround;
    std::atomic<bool> _on {false}, _clearAsked {false}, _walksWithoutApp {false}, _noOpenStairs {false};
    SpscRing<TimedPacket, 256> _packets;  // 0.6 s
    SpscRing<MotionSample, 256> _samples; // 1.3 s
    SpscRing<GroundLook, 8> _looks;       // 0.5 s

    mutable std::mutex _mutex; // from here to _published
    std::optional<Journey> _asked;
    GoalOwner _client;
    int64_t _clientHeardUs = 0;
    socket_message_MappingStatus _status = socket_message_MappingStatus_init_zero;

    // The mapping's task alone.
    socket_message_MappingStatus _published = socket_message_MappingStatus_init_zero;
    RoomNavigation _navigation;
    MapTiles _tiles;
    Journey _journey;
    bool _running = false;
    int _lateMoves = 0;
    int64_t _packetUs = 0, _sampleUs = 0;
    // The end of the last scan that showed the room, and that showed what lies ahead of the robot and behind it.
    int64_t _sawUs = 0, _sawAheadUs = 0, _sawBehindUs = 0;
    LastingGaps _gapsAhead, _gapsBehind;
    uint32_t _completed = 0, _takenIn = 0; // revolutions since the mapping was switched on
    socket_message_MapPose _pose = socket_message_MapPose_init_zero;
};

static_assert(static_cast<int>(NavigationState::ENDED) == socket_message_RoomWalkState_ROOM_WALK_ENDED &&
                  static_cast<int>(NavigationState::WALKING) == socket_message_RoomWalkState_ROOM_WALK_WALKING &&
                  static_cast<int>(NavigationState::TURNING) == socket_message_RoomWalkState_ROOM_WALK_TURNING &&
                  static_cast<int>(NavigationState::WAITING) == socket_message_RoomWalkState_ROOM_WALK_WAITING,
              "MappingStatus.walk carries NavigationState by value");
static_assert(static_cast<int>(JourneyEnd::REACHED) == socket_message_RoomWalkEnd_ROOM_WALK_REACHED &&
                  static_cast<int>(JourneyEnd::STOPPED) == socket_message_RoomWalkEnd_ROOM_WALK_STOPPED &&
                  static_cast<int>(JourneyEnd::HANDHELD) == socket_message_RoomWalkEnd_ROOM_WALK_HANDHELD &&
                  static_cast<int>(JourneyEnd::STICK) == socket_message_RoomWalkEnd_ROOM_WALK_STICK &&
                  static_cast<int>(JourneyEnd::MODE) == socket_message_RoomWalkEnd_ROOM_WALK_MODE &&
                  static_cast<int>(JourneyEnd::GAIT) == socket_message_RoomWalkEnd_ROOM_WALK_GAIT &&
                  static_cast<int>(JourneyEnd::OTHER_GOAL) == socket_message_RoomWalkEnd_ROOM_WALK_OTHER_GOAL &&
                  static_cast<int>(JourneyEnd::TILTED) == socket_message_RoomWalkEnd_ROOM_WALK_TILTED &&
                  static_cast<int>(JourneyEnd::SERVOS) == socket_message_RoomWalkEnd_ROOM_WALK_SERVOS &&
                  static_cast<int>(JourneyEnd::NO_SCAN) == socket_message_RoomWalkEnd_ROOM_WALK_NO_SCAN &&
                  static_cast<int>(JourneyEnd::PLACE_LOST) == socket_message_RoomWalkEnd_ROOM_WALK_PLACE_LOST &&
                  static_cast<int>(JourneyEnd::LINK_LOST) == socket_message_RoomWalkEnd_ROOM_WALK_LINK_LOST &&
                  static_cast<int>(JourneyEnd::GOAL_CLOSED) == socket_message_RoomWalkEnd_ROOM_WALK_GOAL_CLOSED &&
                  static_cast<int>(JourneyEnd::NO_WAY) == socket_message_RoomWalkEnd_ROOM_WALK_NO_WAY &&
                  static_cast<int>(JourneyEnd::TOO_MANY_WAYS) == socket_message_RoomWalkEnd_ROOM_WALK_TOO_MANY_WAYS &&
                  static_cast<int>(JourneyEnd::REFUSED) == socket_message_RoomWalkEnd_ROOM_WALK_REFUSED &&
                  static_cast<int>(JourneyEnd::MAPPING_OFF) == socket_message_RoomWalkEnd_ROOM_WALK_MAPPING_OFF &&
                  static_cast<int>(JourneyEnd::GROUND_UNSEEN) == socket_message_RoomWalkEnd_ROOM_WALK_GROUND_UNSEEN &&
                  static_cast<int>(JourneyEnd::PLACE_UNSURE) == socket_message_RoomWalkEnd_ROOM_WALK_PLACE_UNSURE,
              "MappingStatus.end carries JourneyEnd by value");
static_assert(2 * Path::MAX_CORNERS == std::size(decltype(socket_message_MappingStatus::path_cm) {}));

} // namespace mapping
