#pragma once

#include <goal_controller.h>
#include <leg_design.h>
#include <mapping/geometry.h>
#include <mapping/localizer.h>
#include <mapping/path_planner.h>
#include <mapping/scan.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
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
    PLACE_UNSURE,  // the scans do not show how far along its way it is, as in a bare corridor
};

/** What the navigator asks of the motion: a goal move, or the end of the one under way. */
struct MotionRequest {
    std::optional<Goal> start;
    bool cancel = false;
    bool bumped = false; // the walk got nowhere: something no sensor shows stands right ahead
    bool unseen = false; // the floor right ahead cannot be seen, though it was looked for
};

/** What the ground sensor has seen of the floor along a straight walk, or all of it where nobody asks. */
struct FloorAhead {
    float clear = std::numeric_limits<float>::infinity(); // m the robot can walk with its feet on floor seen
    float open = std::numeric_limits<float>::infinity();  // m to where it ends or has something on it, as recorded
    // rad to the left and to the right of the way, to the outermost floor not seen that a look from here can show.
    float left = 0, right = 0;
    float aside = 0.10f;  // m off the line of its walk by more, it plans again
    bool edge = false;    // the floor is seen to end within the feet's reach: turning here would put one over it
    bool crowded = false; // something stands so near that a turn here would sweep a foot into it
    float away = 0;       // m to step ahead, or back if negative, to turn there instead
};

/**
 * The body as an obstacle or the end of the floor meets it, in m from its middle: the robot in use, or the new one. The
 * feet's reach is as simulation/tests/test_room_run.py measures it in MuJoCo, their own radius included.
 */
struct Footprint {
    float halfWidth = 0.20f;                  // the outer feet walking forwards: 0.183, or 0.184
    float front = NEW_LEGS ? 0.25f : 0.22f;   // the front feet at the end of their swing: 0.191, or 0.218
    float turning = NEW_LEGS ? 0.23f : 0.20f; // the circle the feet stay in as it turns or stands between two moves
    // The same with room for its place on the map: at full speed the feet reach 0.211, or 0.231. Nor does a foot reach
    // farther to the side of a walk.
    float circle = turning + 0.04f;
    float standing = 0.15f; // within the feet of a robot that stands
    // To the middle of a drop's cell: a drop is marked up to a cell before the edge, and judged by the whole of
    // `turning` the robot could not turn away where its walks may end, with its feet's circle on floor it has seen.
    float edge = turning - 0.02f;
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
    static constexpr float TURNING_SPEED = 1.0f; // of the gait's top: a turn stays on floor the robot knows
    static constexpr float REACHED_M = 0.08f;
    static constexpr float TURN_FIRST_RAD = 6 * PI / 180; // off its way by more, it turns before it walks
    // The way walked between a scan's first return and the robot at rest, and some to spare.
    static constexpr float STOP_AHEAD_M = 0.12f;
    static constexpr float SIDE_MARGIN_M = 0.03f;
    static constexpr float TURN_MARGIN_M = 0.02f; // round the circle the feet turn in
    static constexpr float STEP_AWAY_M = 0.15f;   // from someone who stands too near to turn beside
    // More for what the ground sensor saw: near the feet it looks at half the body's width, and an edge of the floor
    // met askew is nearer beside that than in it, by this much at 45 deg.
    static constexpr float ASKEW_M = 0.10f;
    // Back from an edge, a low thing or what it walked into, so that the feet, which sweep a circle as the robot turns,
    // are clear of it.
    static constexpr float BACK_OFF_M = 0.15f;
    static constexpr int HAZARD_RETURNS = 3;     // fewer in the strip are noise
    static constexpr int64_t REST_US = 1200000;  // after a stop, for the map to take in what stopped it
    static constexpr int64_t RETRY_US = 2000000; // between looks for a way while there is none
    static constexpr int64_t GIVE_UP_US = 30000000;
    static constexpr int64_t START_US = 100000; // the motion shows a goal it was given within this
    // After a move was last seen to run, for its stop to fade out: the robot then comes to rest within 1.2 deg and
    // 3 mm, and the next move starts from there. At a third of it the robot turned more and gave up a goal of 54.
    static constexpr int64_t FADED_US = 300000;
    // Of floor not seen yet: with less than WORTH_M ahead the robot stops and turns to look at the rest. Its sensor
    // sees HALF_VIEW_RAD to either side of where it points, from the body's middle, at the worst distance.
    static constexpr float WORTH_M = 0.10f;
    static constexpr float HALF_VIEW_RAD = 12 * PI / 180, LEAST_LOOK_RAD = 4 * PI / 180, MOST_LOOK_RAD = 80 * PI / 180;
    static constexpr int MOST_LOOKS = 2; // from one place
    // A walk that gains no GAIN_M in STUCK_US is held by something. Its last LEFT_M are not judged: there it slows.
    static constexpr float GAIN_M = 0.03f, LEFT_M = 0.10f;
    static constexpr int64_t STUCK_US = 1500000;
    // A way is a new one after a walk that something stopped, when it is this much longer than what was left at best,
    // or when so many moves brought the goal no nearer. After too many the goal is given up, so that no obstacle that
    // shows from one side only keeps the robot walking to and fro.
    static constexpr float LONGER_M = 0.5f, NEARER_M = 0.05f;
    static constexpr int VAIN_MOVES = 4, MOST_NEW_WAYS = 10;

    /** `speed` is that of its walks, as a share of the gait's top speed. */
    Navigator(const Footprint& footprint, float speed) : _footprint(footprint), _speed(speed) {}

    /** Heads for a new goal. The move under way, if any, is the caller's to end; so it is when stop() is called. */
    void goTo(const Point& goal, int64_t nowUs) {
        _goal = goal;
        _since = nowUs;
        _waitUntil = nowUs;
        _state = NavigationState::WAITING;
        _end = JourneyEnd::NONE;
        _path.count = 0;
        _everFound = _stopped = _faded = false;
        _backOff = _lookBack = _cameBy = 0;
        _looks = 0;
        _newWays = _vainMoves = 0;
    }

    void stop(JourneyEnd why) {
        if (active()) end(why);
    }

    bool active() const { return _state != NavigationState::IDLE && _state != NavigationState::ENDED; }
    NavigationState state() const { return _state; }
    JourneyEnd ended() const { return _end; }
    /** The straight walk under way, if any: backwards or not. */
    std::optional<bool> walksBackwards() const {
        return _state == NavigationState::WALKING ? std::optional(_backwards) : std::nullopt;
    }
    const Point& goal() const { return _goal; }
    int newWays() const { return _newWays; }
    const Path& path() const { return _path; }
    PlanResult lastPlan() const { return _lastPlan; }

    /**
     * One look, at least once a scan: the robot's place in the map, whether that is beyond doubt, and the state of the
     * motion's goal. `plan` is asked for a way as PlanResult(const Point& goal, Path&), and `floor` for the floor
     * along a straight walk, backwards if negative, as FloorAhead(float metres).
     */
    template <typename Plan, typename Floor>
    MotionRequest update(int64_t nowUs, const Pose& robot, bool placeSure, GoalState motion, Plan plan, Floor floor) {
        const bool moving = motion == GoalState::RUNNING || motion == GoalState::SETTLING;
        if (!active()) return {};
        // It does not walk on by itself once the place is found again: someone has moved it.
        if (!placeSure) {
            end(JourneyEnd::PLACE_LOST);
            return {.start = {}, .cancel = moving, .bumped = false, .unseen = false};
        }
        if (_state != NavigationState::WAITING) {
            if (!nearlyAtRest(nowUs, robot, motion)) return whileMoving(nowUs, robot, motion, moving);
            follow(robot);
            if (fellShort()) return heldUp(nowUs);
            wait(nowUs);
            _faded = true;
        }
        if ((moving && !_faded) || nowUs < _waitUntil) return {};
        if (distance(Point {robot.x, robot.y}, _goal) <= REACHED_M) {
            end(JourneyEnd::REACHED);
            return {};
        }
        if (_backOff >= SHORTEST_WALK_M) {
            _backOff = std::min(wayBack(robot), floor(-_backOff).open);
            if (_backOff >= SHORTEST_WALK_M) {
                const MotionRequest back = backOff(nowUs, robot);
                _retraces = true;
                return back;
            }
        }
        if (_lookBack != 0) {
            const FloorAhead here = floor(0);
            if (here.edge || here.crowded) lookAnew();
        }
        if (_lookBack != 0) return turn(std::exchange(_lookBack, 0.0f), nowUs, robot);
        _lastPlan = plan(_goal, _path);
        if (_lastPlan != PlanResult::FOUND) {
            _waitUntil = nowUs + RETRY_US;
            if (!_everFound || nowUs - _since > GIVE_UP_US)
                end(_lastPlan == PlanResult::GOAL_CLOSED ? JourneyEnd::GOAL_CLOSED : JourneyEnd::NO_WAY);
            return {};
        }
        Goal move = nextMove(robot);
        const FloorAhead ahead = floor(move.kind == GoalKind::FORWARD ? move.distance : 0);
        const bool looks = move.kind == GoalKind::FORWARD && ahead.clear < std::min(move.distance, WORTH_M);
        if ((ahead.edge || ahead.crowded) && (looks || move.kind == GoalKind::TURN)) {
            if (nowUs - _since > GIVE_UP_US) {
                end(JourneyEnd::NO_WAY);
                return {};
            }
            if (ahead.edge) {
                _backOff = std::min(BACK_OFF_M, floor(-BACK_OFF_M).clear);
                if (_backOff >= SHORTEST_WALK_M) return backOff(nowUs, robot);
            } else if (const float step = std::min(std::fabs(ahead.away), floor(ahead.away).clear);
                       step >= SHORTEST_WALK_M) {
                _since = nowUs;
                _aside = ahead.aside;
                Goal away;
                away.kind = GoalKind::FORWARD;
                away.speed = _speed;
                away.distance = std::copysign(step, ahead.away);
                return begin(away, nowUs, robot);
            }
            _waitUntil = nowUs + RETRY_US;
            return {};
        }
        _since = nowUs;
        _aside = ahead.aside;
        if (move.kind == GoalKind::FORWARD) {
            if (looks) {
                if (const std::optional<MotionRequest> look = lookAround(ahead, nowUs, robot)) return *look;
                if (ahead.clear < SHORTEST_WALK_M) {
                    _stopped = true;
                    _looks = 0;
                    if (countWay() > MOST_NEW_WAYS) end(JourneyEnd::TOO_MANY_WAYS);
                    return {.start = {}, .cancel = false, .bumped = false, .unseen = true};
                }
            }
            move.distance = std::min(move.distance, ahead.clear);
        }
        if (countWay() > MOST_NEW_WAYS) {
            end(JourneyEnd::TOO_MANY_WAYS);
            return {};
        }
        return begin(move, nowUs, robot);
    }

    /**
     * Whether something stands within the feet's reach as the robot turns. The way keeps it clear of what the map
     * shows; this is for someone who has stepped up to it since.
     */
    bool crowded(const Scan& scan) const {
        int returns = 0;
        for (size_t i = 0; i < scan.count; i++) {
            const ScanPoint& p = scan.points[i];
            returns += p.solid && std::hypot(p.at.x, p.at.y) < _footprint.turning + TURN_MARGIN_M;
        }
        return returns >= HAZARD_RETURNS;
    }

    /**
     * How far to step from what crowds the robot, to turn there: back the way it came from what stands before its
     * middle, else ahead. None where the scan shows no room for it.
     */
    float stepAway(const Scan& scan) const {
        float before = 0;
        int ahead = 0, behind = 0;
        for (size_t i = 0; i < scan.count; i++) {
            const Point& p = scan.points[i].at;
            if (!scan.points[i].solid) continue;
            if (std::hypot(p.x, p.y) < _footprint.turning + TURN_MARGIN_M) before += p.y;
            if (std::fabs(p.x) >= _footprint.halfWidth + SIDE_MARGIN_M) continue;
            if (std::fabs(p.y) >= _footprint.front + STEP_AWAY_M + STOP_AHEAD_M) continue;
            (p.y > 0 ? ahead : behind)++;
        }
        const float back = std::min(STEP_AWAY_M, _cameBy);
        if (before > 0 && back >= SHORTEST_WALK_M && behind < HAZARD_RETURNS) return -back;
        return ahead < HAZARD_RETURNS ? STEP_AWAY_M : 0;
    }

    /**
     * Whether the scan shows something in the way of the move under way: within the feet's circle of a turn, or in the
     * strip the body sweeps before it could stop.
     */
    bool hazard(const Scan& scan) const {
        if (_state == NavigationState::TURNING) return crowded(scan);
        if (_state != NavigationState::WALKING) return false;
        int returns = 0;
        for (size_t i = 0; i < scan.count; i++)
            returns += scan.points[i].solid && inStrip(scan.points[i].at, STOP_AHEAD_M);
        return returns >= HAZARD_RETURNS;
    }

    /** What the scan does not show of where a straight walk would have to stop, seen from the lidar. */
    Gaps gapsInWay(const Scan& scan, bool backwards) const {
        const float before = _footprint.front - (backwards ? -scan.lidar.y : scan.lidar.y);
        return scan.gaps(backwards ? PI : 0, std::atan2(_footprint.halfWidth + SIDE_MARGIN_M, before));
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

    /**
     * Whether the straight walk under way leads onto floor that `seen` does not know, as a point of the map, before it
     * could stop. A robot that gains no ground there is left to be stopped for what holds it.
     */
    template <typename Seen>
    bool leavesFloor(const Pose& robot, Seen seen) {
        if (_state != NavigationState::WALKING || _retraces) return false;
        if (staysOnFloor(robot, seen)) {
            _lostFloorAt.reset();
            return false;
        }
        const float walked = distance(Point {robot.x, robot.y}, Point {_moveFrom.x, _moveFrom.y});
        if (!_lostFloorAt) _lostFloorAt = walked;
        return walked > *_lostFloorAt + GAIN_M;
    }

    /** Ends the walk under way where the floor ahead is no longer known, which is nothing in its way. */
    MotionRequest lookAgain(int64_t nowUs) {
        wait(nowUs);
        return {.start = {}, .cancel = true, .bumped = false, .unseen = false};
    }

    /** Ends the walk under way for something in its way; the robot looks for another once it stands. */
    MotionRequest avoid(int64_t nowUs) {
        if (_state != NavigationState::WALKING && _state != NavigationState::TURNING) return {};
        if (_state == NavigationState::TURNING) lookAnew();
        wait(nowUs + REST_US);
        _stopped = true;
        return {.start = {}, .cancel = true, .bumped = false, .unseen = false};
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

    // All of the walk was judged as it began, by points half a cell apart: so near its end these ones may meet a cell
    // that those had missed.
    template <typename Seen>
    bool staysOnFloor(const Pose& robot, Seen seen) const {
        const float side = _footprint.turning, stop = std::min(STOP_AHEAD_M + GAIN_M, _remaining - Grid::CELL_M);
        for (float x = -side; x <= side; x += Grid::CELL_M / 2) {
            const float standing = std::sqrt(_footprint.circle * _footprint.circle - x * x);
            for (float y = standing; y <= standing + stop; y += Grid::CELL_M / 2)
                if (!seen(robot * Point {x, _backwards ? -y : y})) return false;
        }
        return true;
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
        const Point along = follow(robot);
        if (moving) {
            // A move first takes its posture and the feet of its gait, which gains nothing.
            if (motion == GoalState::SETTLING) _gainedUs = nowUs;
            if (_walked > _gained + GAIN_M) _gained = _walked, _gainedUs = nowUs;
            if (_state == NavigationState::WALKING && _remaining > LEFT_M && nowUs - _gainedUs > STUCK_US)
                return heldUp(nowUs);
            const bool offLine = _state == NavigationState::WALKING && std::fabs(along.x) > _aside;
            return offLine ? avoid(nowUs) : MotionRequest {};
        }
        // The motion takes a goal on its next tick; until then it still shows the end of the one before.
        if (nowUs < _startedBy) return {};
        if (motion == GoalState::CANCELLED || motion == GoalState::REFUSED) {
            end(JourneyEnd::REFUSED);
            return {};
        }
        if (fellShort()) return heldUp(nowUs);
        wait(nowUs);
        return {};
    }

    /** Where the robot is on the move under way, from where that began. */
    Point follow(const Pose& robot) {
        const Point along = inverse(_moveFrom) * Point {robot.x, robot.y};
        _walked = std::max(_backwards ? -along.y : along.y, 0.0f);
        _remaining = std::max(_moveLength - _walked, 0.0f);
        return along;
    }

    // The odometry counts the steps of a robot that is held, so that a walk may be over before STUCK_US.
    bool fellShort() const {
        return _state == NavigationState::WALKING && _remaining > LEFT_M + Localizer::WALK_SLIP * _moveLength;
    }

    MotionRequest heldUp(int64_t nowUs) {
        MotionRequest stop = avoid(nowUs);
        stop.bumped = !_backwards;
        if (stop.bumped) _backOff = std::min(BACK_OFF_M, _walked);
        return stop;
    }

    // At the end of the way it waits for the robot to be at rest, to judge whether it is there.
    bool nearlyAtRest(int64_t nowUs, const Pose& robot, GoalState motion) {
        if (motion == GoalState::RUNNING) _ranUs = nowUs;
        return motion == GoalState::SETTLING && _ranUs && nowUs - *_ranUs >= FADED_US &&
               distance(Point {robot.x, robot.y}, _goal) > REACHED_M;
    }

    void wait(int64_t until) {
        if (_state == NavigationState::WALKING) _cameBy = std::max(_cameBy + (_backwards ? -_walked : _walked), 0.0f);
        _state = NavigationState::WAITING;
        _waitUntil = until;
    }

    // A look that did not end where it was to: its other half would start from the wrong side.
    void lookAnew() { _lookBack = 0; }

    // Turns to the side with less to see and then to the other; the way itself brings it back.
    std::optional<MotionRequest> lookAround(const FloorAhead& ahead, int64_t nowUs, const Pose& robot) {
        if (_looks == MOST_LOOKS) return std::nullopt;
        _looks++;
        const auto to = [](float side) {
            const float angle = std::min(side - HALF_VIEW_RAD, MOST_LOOK_RAD);
            return angle < LEAST_LOOK_RAD ? 0 : angle;
        };
        const float left = to(ahead.left), right = to(ahead.right);
        if (left == 0 && right == 0) return std::nullopt;
        const bool leftFirst = right == 0 || (left != 0 && left < right);
        if (left != 0 && right != 0) _lookBack = leftFirst ? -left - right : left + right;
        return turn(leftFirst ? left : -right, nowUs, robot);
    }

    MotionRequest turn(float angle, int64_t nowUs, const Pose& robot) {
        Goal goal;
        goal.kind = GoalKind::TURN;
        goal.speed = TURNING_SPEED;
        goal.angle = angle;
        return begin(goal, nowUs, robot);
    }

    // Over the way it has just walked, which needs no seen floor: what held the robot there also makes it forget that.
    float wayBack(const Pose& robot) const {
        const Pose came = inverse(_moveFrom) * robot;
        const float back = std::min(_backOff, came.y), aside = (came * Point {0, -back}).x;
        return std::max(std::fabs(came.x), std::fabs(aside)) <= _aside ? back : 0;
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
        if (turns)
            _cameBy = 0;
        else
            _looks = 0;
        _state = turns ? NavigationState::TURNING : NavigationState::WALKING;
        _backwards = !turns && goal.distance < 0;
        _retraces = false;
        _moveFrom = robot;
        _moveLength = _remaining = turns ? 0 : std::fabs(goal.distance);
        _walked = _gained = 0;
        _gainedUs = nowUs;
        _startedBy = nowUs + START_US;
        _ranUs.reset();
        _lostFloorAt.reset();
        _faded = false;
        return {.start = goal, .cancel = false, .bumped = false, .unseen = false};
    }

    Goal nextMove(const Pose& robot) const {
        size_t next = 1;
        while (next + 1 < _path.count && distance(Point {robot.x, robot.y}, _path.corners[next]) < SHORTEST_WALK_M)
            next++;
        const Point there = inverse(robot) * _path.corners[next];
        const float way = std::hypot(there.x, there.y);
        const float bearing = std::atan2(-there.x, there.y); // counter-clockwise from the front
        Goal goal;
        if (std::fabs(bearing) > TURN_FIRST_RAD) {
            goal.kind = GoalKind::TURN;
            goal.speed = TURNING_SPEED;
            goal.angle = bearing;
        } else {
            goal.kind = GoalKind::FORWARD;
            goal.speed = _speed;
            goal.distance = std::min(way, LONGEST_WALK_M);
        }
        return goal;
    }

    Footprint _footprint;
    float _speed;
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
    std::optional<int64_t> _ranUs; // when the move under way was last seen to run
    bool _faded = false;           // it is over but for the last of its stop, which the next one may cut short
    Pose _moveFrom;
    bool _backwards = false, _retraces = false; // back over the way of the walk before
    float _moveLength = 0, _walked = 0, _remaining = 0, _aside = 0;
    std::optional<float> _lostFloorAt; // m of the walk, where the floor ahead was no longer known
    float _backOff = 0;                // m, to be walked before the next way is planned
    float _cameBy = 0;                 // m walked straight to here since the last turn
    float _lookBack = 0;               // rad, the second half of a look to both sides
    int _looks = 0;                    // since the last walk: what it touches as it turns may move it
    float _gained = 0;                 // m of the walk, and when it last grew
    int64_t _gainedUs = 0;
};

} // namespace mapping
