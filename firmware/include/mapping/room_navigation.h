#pragma once

#include <mapping/distance_field.h>
#include <mapping/level_frame.h>
#include <mapping/localizer.h>
#include <mapping/motion_history.h>
#include <mapping/navigator.h>
#include <mapping/obstacle_layer.h>
#include <mapping/path_planner.h>
#include <mapping/scan.h>
#include <cstddef>
#include <cstdint>

namespace mapping {

struct RobotShape {
    LidarMount lidar;
    Clearance clearance;
    Footprint footprint;
};

/** A point in the body frame, from a sensor that looks at the ground. */
struct BodyPoint {
    float x = 0, y = 0, z = 0;
};

/**
 * Mapping, place and way together, as one task runs them: it is told the body's motion, the lidar's packets and what
 * looks at the ground, and asks for goal moves in return. About 1.3 MB, for PSRAM.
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
          _navigator(shape.footprint, speed),
          _before(_navigator) {
        restart();
    }

    void restart() {
        _localizer.restart();
        _low.clear();
    }

    void goTo(const Point& goal, int64_t nowUs) { _navigator.goTo(goal, nowUs); }
    void stop(JourneyEnd why) { _navigator.stop(why); }
    /** The move that update() asked for was not begun: the next scan is judged as if there had been none. */
    void notBegun() { _navigator = _before; }
    void doubtPlace() { _localizer.doubt(); }

    void addMotion(const MotionSample& sample) { _motion.add(sample); }

    /** Takes a packet read at `arrivalUs`. True when a scan is complete, which update() is then to be called for. */
    bool addPacket(const ld500::Packet& packet, int64_t arrivalUs) {
        return _builder.add(packet, arrivalUs, _motion, _scan);
    }

    /** One look of a sensor at the ground ahead. What it asks for is to be done at once. */
    MotionRequest addGround(const BodyPoint* points, size_t count, int64_t timeUs) {
        if (_localizer.tracking() != Tracking::TRACKING || !_motion.covers(timeUs, ScanBuilder::MOTION_SLACK_US))
            return {};
        const MotionSample then = _motion.interpolate(timeUs);
        const LevelFrame level(then);
        const Pose robot = _localizer.pose(then.odometry);
        int inTheWay = 0;
        for (size_t i = 0; i < count; i++) {
            const Point at = level.horizontal(points[i].x, points[i].y, points[i].z);
            const float height = then.height + level.rise(points[i].x, points[i].y, points[i].z);
            _low.observe(robot * at, height);
            inTheWay += std::fabs(height) > ObstacleLayer::STEP_M && _navigator.inStrip(at);
        }
        const bool stop = _navigator.state() == NavigationState::WALKING && inTheWay >= GROUND_HAZARD;
        return stop ? _navigator.avoid(timeUs) : MotionRequest {};
    }

    /** Takes in the scan completed last, and says what the robot is to do. `motion` is the state of its goal moves. */
    MotionRequest update(int64_t nowUs, GoalState motion) {
        // Before the map, which is slower: what is in the way is in the scan itself.
        _work = Work::SCAN;
        _before = _navigator;
        const bool hazard = _navigator.hazard(_scan);
        _localizer.add(_scan);
        const bool moving = motion == GoalState::RUNNING || motion == GoalState::SETTLING;
        if (_localizer.tracking() == Tracking::LOST && !moving && nowUs - _searchedUs >= SEARCH_US) {
            _searchedUs = nowUs;
            _work = Work::SEARCH;
            _lastSearch = _localizer.findPlace(_scan, _field, _rest);
        }
        if (hazard) return _navigator.avoid(nowUs);
        const Pose robot = _localizer.pose(_scan.odometry);
        const MotionRequest request = _navigator.update(
            nowUs, robot, _localizer.tracking() == Tracking::TRACKING, motion, [&](const Point& goal, Path& path) {
                _work = Work::PLAN;
                return _planner.plan(_localizer.map(), _low, _clearance, {robot.x, robot.y}, goal, _field, path);
            });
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
    static constexpr int GROUND_HAZARD = 2; // points

    const Clearance _clearance;
    const Footprint _footprint;
    void (*const _rest)();
    Work _work = Work::SCAN;
    MotionHistory _motion;
    ScanBuilder _builder;
    Scan _scan;
    Localizer _localizer;
    ObstacleLayer _low;
    DistanceField _field; // of the planner and of the search for a lost place, never both at once
    PathPlanner _planner;
    Navigator _navigator, _before; // as the last update() found it
    PlaceSearch::Result _lastSearch = PlaceSearch::Result::NOWHERE;
    int64_t _searchedUs = 0;
};

} // namespace mapping
