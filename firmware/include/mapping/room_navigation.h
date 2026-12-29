#pragma once

#include <mapping/distance_field.h>
#include <mapping/ground_watch.h>
#include <mapping/localizer.h>
#include <mapping/motion_history.h>
#include <mapping/navigator.h>
#include <mapping/obstacle_layer.h>
#include <mapping/path_planner.h>
#include <mapping/scan.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <utility>

namespace mapping {

struct RobotShape {
    LidarMount lidar;
    Clearance clearance;
    Footprint footprint;
    std::optional<GroundMount> ground; // none without the sensor
};

/**
 * Mapping, place and way together, as one task runs them: it is told the body's motion, the lidar's packets and the
 * ground sensor's looks, and asks for goal moves in return. About 1.7 MB, for PSRAM.
 */
class RoomNavigation {
  public:
    static constexpr int64_t SEARCH_US = 2000000; // between looks for a lost place

    /** What took most of the last update(). */
    enum class Work : uint8_t { SCAN, PLAN, SEARCH };

    /** `rest` is called every few ms of a search, which can last seconds, so that other tasks get their turn. */
    explicit RoomNavigation(
        const RobotShape& shape, float speed, void (*rest)() = [] {})
        : _clearance(shape.clearance),
          _footprint(shape.footprint),
          _rest(rest),
          _builder(shape.lidar),
          _watch(shape.ground.value_or(GroundMount {}), shape.footprint),
          _navigator(shape.footprint, speed),
          _before(_navigator) {
        restart();
    }

    void restart() {
        _localizer.restart();
        _low.clear();
    }

    /** `onSeenFloor`: the feet are to stay on floor that the ground sensor has seen, or the robot has stood on. */
    void goTo(const Point& goal, int64_t nowUs, bool onSeenFloor = false) {
        _navigator.goTo(goal, nowUs);
        _onSeenFloor = onSeenFloor;
        _placed = true;
    }
    void stop(JourneyEnd why) { _navigator.stop(why); }
    /** The move that update() asked for was not begun: the next scan is judged as if there had been none. */
    void notBegun() { _navigator = _before; }
    void doubtPlace() { _localizer.doubt(); }

    void addMotion(const MotionSample& sample) { _motion.add(sample); }

    /** Takes a packet read at `arrivalUs`. True when a scan is complete, which update() is then to be called for. */
    bool addPacket(const ld500::Packet& packet, int64_t arrivalUs) {
        return _builder.add(packet, arrivalUs, _motion, _scan);
    }

    /** One look of the ground sensor. What it asks for is to be done at once. */
    MotionRequest addGround(const GroundLook& look) {
        if (!_motion.covers(look.timeUs, ScanBuilder::MOTION_SLACK_US)) return {};
        const MotionSample then = _motion.interpolate(look.timeUs);
        std::optional<Pose> robot;
        if (_localizer.tracking() == Tracking::TRACKING) robot = _localizer.pose(then.odometry);
        return _watch.take(look, then, robot, _navigator, _low) ? _navigator.avoidGround(look.timeUs)
                                                                : MotionRequest {};
    }

    /** When the ground sensor last saw the floor right ahead of the robot. */
    std::optional<int64_t> groundSeenUs() const { return _watch.seenUs(); }

    /** Takes in the scan completed last, and says what the robot is to do. `motion` is the state of its goal moves. */
    MotionRequest update(int64_t nowUs, GoalState motion) {
        // Before the map, which is slower: what is in the way is in the scan itself.
        _work = Work::SCAN;
        _before = _navigator;
        const bool hazard = _navigator.hazard(_scan);
        const bool moving = motion == GoalState::RUNNING || motion == GoalState::SETTLING;
        _localizer.add(_scan, moving ? Localizer::WALK_SLIP : Localizer::SLIP);
        if (_localizer.tracking() == Tracking::LOST && !moving && nowUs - _searchedUs >= SEARCH_US) {
            _searchedUs = nowUs;
            _work = Work::SEARCH;
            _lastSearch = _localizer.findPlace(_scan, _field, _rest);
        }
        const Pose robot = _localizer.pose(_scan.odometry);
        // What it saw is only as good as its place on the map, and so is the move under way.
        const bool misplaced = _localizer.shifted();
        _low.correct(_localizer.correction());
        if (misplaced || !_localizer.sure()) _low.forgetFloor();
        if (!misplaced && _localizer.sure()) standOn(robot);
        // Its way led it along the direction in which nothing shows its place, or it would not have become unsure.
        if (_localizer.unsure() && _navigator.active()) {
            _navigator.stop(JourneyEnd::PLACE_UNSURE);
            return {.start = {}, .cancel = moving, .bumped = false, .unseen = false};
        }
        if (hazard || (misplaced && _onSeenFloor)) return _navigator.avoid(nowUs);
        if (_onSeenFloor &&
            _navigator.leavesFloor(robot, [&](const Point& p) { return _low.floorSeen(Grid::cellAt(p)); }))
            return _navigator.lookAgain(nowUs);
        const MotionRequest request = _navigator.update(
            nowUs, robot, _localizer.sure(), motion,
            [&](const Point& goal, Path& path) {
                _work = Work::PLAN;
                return _planner.plan(_localizer.map(), _low, _clearance, {robot.x, robot.y}, goal, _field, path);
            },
            [&](float metres) {
                FloorAhead ahead = _onSeenFloor ? floorAhead(robot, metres) : FloorAhead {};
                ahead.crowded = _navigator.crowded(_scan);
                if (ahead.crowded) ahead.away = _navigator.stepAway(_scan);
                return ahead;
            });
        if (request.unseen) closeUnseen(robot);
        if (request.bumped)
            for (float x = -_footprint.halfWidth; x <= _footprint.halfWidth; x += Grid::CELL_M / 2)
                _low.bump(robot * Point {x, _footprint.front});
        return request;
    }

    const Localizer& localizer() const { return _localizer; }
    const Navigator& navigator() const { return _navigator; }
    const ObstacleLayer& low() const { return _low; }
    const Scan& scan() const { return _scan; }
    PlaceSearch::Result lastSearch() const { return _lastSearch; }
    Work lastWork() const { return _work; }

  private:
    static constexpr float LOOK_M = 0.30f; // of a walk, for one look: the sensor sees the floor 0.45 m away and more

    /** Calls `see(cell, s, at)` for the cells the feet may touch on a straight walk; at `s` metres of it they do. */
    template <typename See>
    void alongWalk(const Pose& robot, float metres, See see) const {
        const float side = _footprint.circle;
        for (float x = -side; x <= side; x += Grid::CELL_M / 2) {
            const float standing = std::sqrt(std::max(side * side - x * x, 0.0f));
            for (float y = standing; y <= standing + metres; y += Grid::CELL_M / 2)
                see(Grid::cellAt(robot * Point {x, y}), y - standing, Point {x, y});
        }
    }

    FloorAhead floorAhead(const Pose& robot, float metres) const {
        FloorAhead ahead {.aside = _footprint.circle - _footprint.turning};
        const Pose facing {robot.x, robot.y, metres < 0 ? robot.yaw + PI : robot.yaw};
        alongWalk(facing, std::fabs(metres), [&](Cell c, float s, const Point& at) {
            if (_low.floorSeen(c)) return;
            if (_low.closed(c)) ahead.open = std::min(ahead.open, s);
            ahead.clear = std::min(ahead.clear, s);
            if (s > LOOK_M) return;
            const float bearing = std::atan2(-at.x, at.y);
            ahead.left = std::max(ahead.left, bearing);
            ahead.right = std::max(ahead.right, -bearing);
        });
        inCircle(robot, _footprint.turning, [&](Cell c) {
            ahead.edge |= _low.drop(c) && distance(Grid::centre(c), Point {robot.x, robot.y}) < _footprint.edge;
        });
        return ahead;
    }

    // It looked and saw no floor there: no way for the robot, until it does.
    void closeUnseen(const Pose& robot) {
        alongWalk(robot, Navigator::SHORTEST_WALK_M, [&](Cell c, float, const Point&) {
            if (!_low.floorSeen(c)) _low.observe(c, ObstacleLayer::CLOSED);
        });
    }

    // Under a robot that stands or walks there is floor. Where it is as it gets a goal, that is taken for granted of
    // all its feet reach: it cannot look there without turning.
    void standOn(const Pose& robot) {
        inCircle(robot, std::exchange(_placed, false) ? _footprint.circle : _footprint.standing,
                 [&](Cell c) { _low.seeFloor(c); });
    }

    template <typename See>
    static void inCircle(const Pose& robot, float reach, See see) {
        for (float y = -reach; y <= reach; y += Grid::CELL_M / 2)
            for (float x = -reach; x <= reach; x += Grid::CELL_M / 2)
                if (x * x + y * y <= reach * reach) see(Grid::cellAt(robot * Point {x, y}));
    }

    const Clearance _clearance;
    const Footprint _footprint;
    void (*const _rest)();
    Work _work = Work::SCAN;
    MotionHistory _motion;
    ScanBuilder _builder;
    Scan _scan;
    Localizer _localizer;
    GroundWatch _watch;
    ObstacleLayer _low;
    DistanceField _field; // of the planner and of the search for a lost place, never both at once
    PathPlanner _planner;
    Navigator _navigator, _before; // as the last update() found it
    PlaceSearch::Result _lastSearch = PlaceSearch::Result::NOWHERE;
    int64_t _searchedUs = 0;
    bool _onSeenFloor = false, _placed = false;
};

} // namespace mapping
