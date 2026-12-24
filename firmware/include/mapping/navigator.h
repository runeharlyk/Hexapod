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
 * changed in the room adds up. The robot walks forwards only, into what its sensors look at.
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
        _startedBy = nowUs + START_US;
        _gained = 0;
        _gainedUs = nowUs;
        return nextMove(robot);
    }

    /**
     * Whether the scan shows something in the way of the walk under way: in the strip the body sweeps before it could
     * stop. A turn sweeps nothing the way's clearance does not already keep free.
     */
    bool hazard(const Scan& scan) const {
        if (_state != NavigationState::WALKING) return false;
        int returns = 0;
        for (size_t i = 0; i < scan.count; i++) returns += scan.points[i].solid && inStrip(scan.points[i].at);
        return returns >= HAZARD_RETURNS;
    }

    /** Whether a point in the level frame under the body lies in that strip. */
    bool inStrip(const Point& p) const {
        const float ahead = _footprint.front + std::min(STOP_AHEAD_M, _remaining);
        return std::fabs(p.x) < _footprint.halfWidth + SIDE_MARGIN_M && p.y > 0 && p.y < ahead;
    }

    /** Ends the walk under way for something in its way; the robot looks for another once it stands. */
    MotionRequest avoid(int64_t nowUs) {
        if (_state != NavigationState::WALKING && _state != NavigationState::TURNING) return {};
        wait(nowUs + REST_US);
        _stopped = true;
        return {.start = {}, .cancel = true, .bumped = false};
    }

  private:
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
            _remaining = std::max(_moveLength - along.y, 0.0f);
            if (along.y > _gained + GAIN_M) _gained = along.y, _gainedUs = nowUs;
            if (_state == NavigationState::WALKING && _remaining > LEFT_M && nowUs - _gainedUs > STUCK_US) {
                MotionRequest stop = avoid(nowUs);
                stop.bumped = true;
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

    MotionRequest nextMove(const Pose& robot) {
        size_t next = 1;
        while (next + 1 < _path.count && distance(Point {robot.x, robot.y}, _path.corners[next]) < SHORTEST_WALK_M)
            next++;
        const Point there = inverse(robot) * _path.corners[next];
        const float way = std::hypot(there.x, there.y);
        const float bearing = std::atan2(-there.x, there.y); // counter-clockwise from the front
        _moveFrom = robot;
        Goal goal;
        goal.speed = _speed;
        if (std::fabs(bearing) > TURN_FIRST_RAD) {
            goal.kind = GoalKind::TURN;
            goal.angle = bearing;
            _moveLength = 0;
            _state = NavigationState::TURNING;
        } else {
            goal.kind = GoalKind::FORWARD;
            goal.distance = std::min(way, LONGEST_WALK_M);
            _moveLength = goal.distance;
            _state = NavigationState::WALKING;
        }
        _remaining = _moveLength;
        return {.start = goal, .cancel = false, .bumped = false};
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
    float _moveLength = 0, _remaining = 0;
    float _gained = 0; // m of the walk, and when it last grew
    int64_t _gainedUs = 0;
};

} // namespace mapping
