#pragma once

#include <goal_controller.h>
#include <mapping/geometry.h>
#include <mapping/path_planner.h>
#include <mapping/scan.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <utility>

namespace mapping {

enum class NavigationState : uint8_t {
    IDLE,
    WAITING, // for the robot to come to rest, or before it looks for a way again
    TURNING,
    WALKING,
    ENDED, // at the goal or before it, as JourneyEnd says
};

/** Why the robot no longer walks to its goal. */
enum class JourneyEnd : uint8_t {
    NONE, // it does, or never had one
    REACHED,
    STOPPED, // asked for by a client
    HANDHELD,
    STICK,
    MODE,
    GAIT, // or the stance
    OTHER_GOAL,
    TILTED,
    SERVOS, // switched, or their boards do not answer
    NO_SCAN,
    PLACE_LOST,
    LINK_LOST,   // the client that asked for it is gone
    GOAL_CLOSED, // too near something, or never seen
    NO_WAY,
    TOO_MANY_WAYS, // one way after the other turned out not to lead there
    REFUSED,       // by the motion
    MAPPING_OFF,
    GROUND_UNSEEN, // the sensor that looked at the ground ahead fell silent
};

/** What the navigator asks of the motion: a goal move, or the end of the one under way. */
struct MotionRequest {
    std::optional<Goal> start;
    bool cancel = false;
    bool bumped = false; // the walk got nowhere: something no sensor shows stands right ahead
};

/** The body as an obstacle meets it, from its middle. */
struct Footprint {
    float halfWidth = 0.20f; // m, the outer feet walking forwards
    float front = 0.22f;     // m, the front feet at the end of their swing
};

/**
 * Walks to a place on the map with the robot's own goal moves, one turn or straight walk at a time: each starts from
 * where the map says the robot is, and a new way is planned before each, so neither the odometry's drift nor what has
 * changed in the room adds up. The robot walks forwards, into what its sensors look at, but for one short move back
 * over the floor it came by, after it has stopped before something on the ground.
 */
class Navigator {
  public:
    static constexpr float LONGEST_WALK_M = 1.0f;
    static constexpr float SHORTEST_WALK_M = 0.04f;
    static constexpr float REACHED_M = 0.08f;
    static constexpr float TURN_FIRST_RAD = 6 * PI / 180; // off its way by more, it turns before it walks
    static constexpr float OFF_LINE_M = 0.10f;            // off the line of its walk by more, it plans again
    // The way walked between a scan's first return and the robot at rest, and some to spare.
    static constexpr float STOP_AHEAD_M = 0.12f;
    static constexpr float SIDE_MARGIN_M = 0.03f;
    // More for what the ground sensor saw: near the feet it looks at half the body's width, and an edge of the floor
    // met askew is nearer beside that than in it, by this much at 45 deg.
    static constexpr float ASKEW_M = 0.10f;
    // Back from an edge or a low thing, so that the feet, which sweep a circle as the robot turns, are clear of it.
    static constexpr float BACK_OFF_M = 0.15f;
    static constexpr int HAZARD_RETURNS = 3;     // fewer in the strip are noise
    static constexpr int64_t REST_US = 1200000;  // after a stop, for the map to take in what stopped it
    static constexpr int64_t RETRY_US = 2000000; // between looks for a way while there is none
    static constexpr int64_t GIVE_UP_US = 30000000;
    static constexpr int64_t START_US = 100000; // the motion shows a goal it was given within this
    // A walk that gains no GAIN_M in STUCK_US is held by something. Its last LEFT_M are not judged: there it slows.
    static constexpr float GAIN_M = 0.03f, LEFT_M = 0.10f;
    static constexpr int64_t STUCK_US = 1500000;
    // A way is a new one after a walk that something stopped, when it is this much longer than what was left at best,
    // or when so many moves brought the goal no nearer. After too many the goal is given up, so that no obstacle that
    // shows from one side only keeps the robot walking to and fro.
    static constexpr float LONGER_M = 0.5f, NEARER_M = 0.05f;
    static constexpr int VAIN_MOVES = 4, MOST_NEW_WAYS = 10;

    Navigator(const Footprint& footprint, float speed) : _footprint(footprint), _speed(speed) {}

    /** Heads for a new goal. The move under way, if any, is the caller's to end; so it is when stop() is called. */
    void goTo(const Point& goal, int64_t nowUs) {
        _goal = goal;
        _since = nowUs;
        _waitUntil = nowUs;
        _state = NavigationState::WAITING;
        _end = JourneyEnd::NONE;
        _path.count = 0;
        _everFound = _stopped = false;
        _backOff = 0;
        _newWays = _vainMoves = 0;
    }

    void stop(JourneyEnd why) {
        if (active()) end(why);
    }

    bool active() const { return _state != NavigationState::IDLE && _state != NavigationState::ENDED; }
    NavigationState state() const { return _state; }
    JourneyEnd ended() const { return _end; }
    const Point& goal() const { return _goal; }
    int newWays() const { return _newWays; }
    const Path& path() const { return _path; }
    PlanResult lastPlan() const { return _lastPlan; }

    /**
     * One look, at least once a scan: the robot's place in the map, whether the map still knows it, and the state of
     * the motion's goal. `plan` is asked for a way as PlanResult(const Point& goal, Path&).
     */
    template <typename Plan>
    MotionRequest update(int64_t nowUs, const Pose& robot, bool placeKnown, GoalState motion, Plan plan) {
        const bool moving = motion == GoalState::RUNNING || motion == GoalState::SETTLING;
        if (!active()) return {};
        // It does not walk on by itself once the place is found again: someone has moved it.
        if (!placeKnown) {
            end(JourneyEnd::PLACE_LOST);
            return {.start = {}, .cancel = moving, .bumped = false};
        }
        if (_state != NavigationState::WAITING) return whileMoving(nowUs, robot, motion, moving);
        if (moving || nowUs < _waitUntil) return {};
        if (distance(Point {robot.x, robot.y}, _goal) <= REACHED_M) {
            end(JourneyEnd::REACHED);
            return {};
        }
        if (_backOff >= SHORTEST_WALK_M) return backOff(nowUs, robot);
        _lastPlan = plan(_goal, _path);
        if (_lastPlan != PlanResult::FOUND) {
            _waitUntil = nowUs + RETRY_US;
            if (!_everFound || nowUs - _since > GIVE_UP_US)
                end(_lastPlan == PlanResult::GOAL_CLOSED ? JourneyEnd::GOAL_CLOSED : JourneyEnd::NO_WAY);
            return {};
        }
        if (countWay() > MOST_NEW_WAYS) {
            end(JourneyEnd::TOO_MANY_WAYS);
            return {};
        }
        _since = nowUs;
        return nextMove(nowUs, robot);
    }

    /**
     * Whether the scan shows something in the way of the walk under way: in the strip the body sweeps before it could
     * stop. A turn sweeps nothing the way's clearance does not already keep free.
     */
    bool hazard(const Scan& scan) const {
        if (_state != NavigationState::WALKING) return false;
        int returns = 0;
        for (size_t i = 0; i < scan.count; i++)
            returns += scan.points[i].solid && inStrip(scan.points[i].at, STOP_AHEAD_M);
        return returns >= HAZARD_RETURNS;
    }

    /** Whether something the ground sensor saw, in the level frame under the body, is in the way of the walk. */
    bool inGroundStrip(const Point& p) const {
        return _state == NavigationState::WALKING && !_backwards && inStrip(p, STOP_AHEAD_M + ASKEW_M);
    }

    /** The same for what it saw before and `closed` remembers of a point in that frame. */
    template <typename Closed>
    bool groundHazard(Closed closed) const {
        if (_state != NavigationState::WALKING || _backwards) return false;
        const float side = _footprint.halfWidth + SIDE_MARGIN_M;
        const float ahead = _footprint.front + std::min(STOP_AHEAD_M + ASKEW_M, _remaining);
        for (float y = _footprint.front; y < ahead; y += Grid::CELL_M / 2)
            for (float x = -side; x < side; x += Grid::CELL_M / 2)
                if (closed(Point {x, y})) return true;
        return false;
    }

    /** Ends the walk under way for something in its way; the robot looks for another once it stands. */
    MotionRequest avoid(int64_t nowUs) {
        if (_state != NavigationState::WALKING && _state != NavigationState::TURNING) return {};
        wait(nowUs + REST_US);
        _stopped = true;
        return {.start = {}, .cancel = true, .bumped = false};
    }

    /** The same for something on the ground right ahead, from which it first backs off as far as it came. */
    MotionRequest avoidGround(int64_t nowUs) {
        if (_state == NavigationState::WALKING) _backOff = std::min(BACK_OFF_M, _walked);
        return avoid(nowUs);
    }

  private:
    bool inStrip(const Point& p, float stop) const {
        const float reach = _footprint.front + std::min(stop, _remaining), y = _backwards ? -p.y : p.y;
        return std::fabs(p.x) < _footprint.halfWidth + SIDE_MARGIN_M && y > 0 && y < reach;
    }

    void end(JourneyEnd why) {
        _state = NavigationState::ENDED;
        _end = why;
    }

    int countWay() {
        float left = 0;
        for (size_t i = 1; i < _path.count; i++) left += distance(_path.corners[i - 1], _path.corners[i]);
        const bool first = !std::exchange(_everFound, true);
        const bool nearer = first || left < _leastLeft - NEARER_M;
        _vainMoves = nearer ? 0 : _vainMoves + 1;
        const bool another =
            std::exchange(_stopped, false) || (!first && left > _leastLeft + LONGER_M) || _vainMoves > VAIN_MOVES;
        if (another) _newWays++, _vainMoves = 0;
        _leastLeft = first || another ? left : std::min(left, _leastLeft);
        return _newWays;
    }

    MotionRequest whileMoving(int64_t nowUs, const Pose& robot, GoalState motion, bool moving) {
        if (moving) {
            const Point along = inverse(_moveFrom) * Point {robot.x, robot.y};
            _walked = std::max(_backwards ? -along.y : along.y, 0.0f);
            _remaining = std::max(_moveLength - _walked, 0.0f);
            // A move first takes its posture and the feet of its gait, which gains nothing.
            if (motion == GoalState::SETTLING) _gainedUs = nowUs;
            if (_walked > _gained + GAIN_M) _gained = _walked, _gainedUs = nowUs;
            if (_state == NavigationState::WALKING && _remaining > LEFT_M && nowUs - _gainedUs > STUCK_US) {
                MotionRequest stop = avoid(nowUs);
                stop.bumped = !_backwards;
                return stop;
            }
            const bool offLine = _state == NavigationState::WALKING && std::fabs(along.x) > OFF_LINE_M;
            return offLine ? avoid(nowUs) : MotionRequest {};
        }
        // The motion takes a goal on its next tick; until then it still shows the end of the one before.
        if (nowUs < _startedBy) return {};
        if (motion == GoalState::CANCELLED || motion == GoalState::REFUSED) {
            end(JourneyEnd::REFUSED);
            return {};
        }
        wait(nowUs);
        return {};
    }

    void wait(int64_t until) {
        _state = NavigationState::WAITING;
        _waitUntil = until;
    }

    MotionRequest backOff(int64_t nowUs, const Pose& robot) {
        Goal goal;
        goal.kind = GoalKind::FORWARD;
        goal.speed = _speed;
        goal.distance = -std::exchange(_backOff, 0.0f);
        return begin(goal, nowUs, robot);
    }

    MotionRequest begin(const Goal& goal, int64_t nowUs, const Pose& robot) {
        const bool turns = goal.kind == GoalKind::TURN;
        _state = turns ? NavigationState::TURNING : NavigationState::WALKING;
        _backwards = !turns && goal.distance < 0;
        _moveFrom = robot;
        _moveLength = _remaining = turns ? 0 : std::fabs(goal.distance);
        _walked = _gained = 0;
        _gainedUs = nowUs;
        _startedBy = nowUs + START_US;
        return {.start = goal, .cancel = false, .bumped = false};
    }

    MotionRequest nextMove(int64_t nowUs, const Pose& robot) {
        size_t next = 1;
        while (next + 1 < _path.count && distance(Point {robot.x, robot.y}, _path.corners[next]) < SHORTEST_WALK_M)
            next++;
        const Point there = inverse(robot) * _path.corners[next];
        const float way = std::hypot(there.x, there.y);
        const float bearing = std::atan2(-there.x, there.y); // counter-clockwise from the front
        Goal goal;
        goal.speed = _speed;
        if (std::fabs(bearing) > TURN_FIRST_RAD) {
            goal.kind = GoalKind::TURN;
            goal.angle = bearing;
        } else {
            goal.kind = GoalKind::FORWARD;
            goal.distance = std::min(way, LONGEST_WALK_M);
        }
        return begin(goal, nowUs, robot);
    }

    const Footprint _footprint;
    const float _speed;
    NavigationState _state = NavigationState::IDLE;
    PlanResult _lastPlan = PlanResult::FOUND;
    Path _path;
    Point _goal;
    JourneyEnd _end = JourneyEnd::NONE;
    bool _everFound = false, _stopped = false; // a way to this goal; the last walk, by something in its way
    float _leastLeft = 0;                      // m to the goal, on the shortest way since the last new one
    int _newWays = 0, _vainMoves = 0;
    int64_t _since = 0; // when a way was last found, or the goal was set
    int64_t _waitUntil = 0;
    int64_t _startedBy = 0;
    Pose _moveFrom;
    bool _backwards = false;
    float _moveLength = 0, _walked = 0, _remaining = 0;
    float _backOff = 0; // m, to be walked before the next way is planned
    float _gained = 0;  // m of the walk, and when it last grew
    int64_t _gainedUs = 0;
};

} // namespace mapping
