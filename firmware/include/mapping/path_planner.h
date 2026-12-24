#pragma once

#include <mapping/distance_field.h>
#include <mapping/obstacle_layer.h>
#include <mapping/occupancy_map.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>

namespace mapping {

/** The room the robot needs, from its middle. */
struct Clearance {
    // The circle the new robot's feet turn in, 0.23 m, 4 cm for its place on the map and 3 cm for how well it keeps to
    // its way.
    float needed = 0.30f; // m; no way leads nearer to an obstacle
    float wished = 0.45f; // m; nearer than this the way costs more
    // The same as `needed`, to where the floor ends. The ground sensor knows a stretch of an edge at a time and sees an
    // edge that runs along the way too late. A way that keeps this far from the end of the known stretch meets the rest
    // at 45 deg or more.
    float fromDrop = 0.50f;
};

struct Path {
    static constexpr size_t MAX_CORNERS = 40;
    size_t count = 0;
    std::array<Point, MAX_CORNERS> corners {}; // from the robot to the goal, both included
};

enum class PlanResult : uint8_t {
    FOUND,
    GOAL_CLOSED, // the goal is in an obstacle, too near one, or was never seen
    NO_WAY,      // nothing leads there
    TOO_COMPLEX, // the search or the path outgrew its memory
};

/**
 * Finds the way to a goal over what is known to be free. A cell never seen is closed like an occupied one: what gives
 * the lidar no return must not be walked into for want of evidence. The search runs from the goal, so its costs also
 * give the way from wherever the robot stands.
 */
class PathPlanner {
  public:
    static constexpr size_t QUEUE = 16384;
    // A robot that stands nearer to something than it needs, since that came up to it, may leave: this far from where
    // it stands, cells count as open that are no nearer to an obstacle than it is.
    static constexpr float LEAVE_M = 0.40f;

    PlanResult plan(const OccupancyMap& map, const ObstacleLayer& low, const Clearance& clearance, const Point& robot,
                    const Point& goal, DistanceField& field, Path& path) {
        const Cell margin {map.low().column - 1, map.low().row - 1}, far {map.high().column + 1, map.high().row + 1};
        _anyDrop = false;
        field.compute(margin, far, [&](Cell c) {
            _anyDrop |= low.drop(c);
            return !map.free(c) || low.closed(c);
        });
        if (_anyDrop) _drops.compute(margin, far, [&](Cell c) { return low.drop(c); });
        _field = &field;
        _low = margin, _high = far;
        _needed = static_cast<int>(std::ceil(clearance.needed / DistanceField::STEP_M));
        _wished = static_cast<int>(std::ceil(clearance.wished / DistanceField::STEP_M));
        _dropNeeded = static_cast<int>(std::ceil(clearance.fromDrop / DistanceField::STEP_M));
        _cornered = (_needed + _wished) / 2;
        _start = Grid::cellAt(robot);
        const Cell target = Grid::cellAt(goal);
        path.count = 0;
        if (!within(target) || !within(_start) || steps(target) < _needed) return PlanResult::GOAL_CLOSED;
        _startSteps = std::max<int>(field.steps(_start), 1);
        _startDropSteps = _anyDrop ? std::max<int>(_drops.steps(_start), 1) : 0;
        const PlanResult searched = search(target);
        return searched == PlanResult::FOUND ? follow(robot, goal, target, path) : searched;
    }

  private:
    static constexpr uint32_t UNREACHED = std::numeric_limits<uint32_t>::max();
    static constexpr int SIDE = 10, CORNER = 14; // the cost of a step where there is room enough

    struct Entry {
        uint32_t total; // the cost so far and the least that can remain
        uint32_t cell;
        bool operator<(const Entry& o) const { return total > o.total; } // the cheapest on top
    };

    bool within(Cell c) const {
        return c.column >= std::max(_low.column, 1) && c.column <= std::min(_high.column, Grid::SIZE - 2) &&
               c.row >= std::max(_low.row, 1) && c.row <= std::min(_high.row, Grid::SIZE - 2);
    }

    bool open(Cell c) const {
        if (steps(c) >= _needed) return true;
        constexpr int LEAVE = static_cast<int>(LEAVE_M / Grid::CELL_M);
        const int dc = c.column - _start.column, dr = c.row - _start.row;
        return dc * dc + dr * dr <= LEAVE * LEAVE && _field->steps(c) >= std::min(_startSteps, _needed) &&
               (!_anyDrop || _drops.steps(c) >= std::min(_startDropSteps, _dropNeeded));
    }

    // To what the robot must keep `_needed` steps from, a drop being that much nearer than it is.
    int steps(Cell c) const {
        const int free = _field->steps(c);
        return _anyDrop ? std::min(free, std::max(_drops.steps(c) - (_dropNeeded - _needed), 0)) : free;
    }

    // A step's cost in tenths of its length: up to four times as much where the robot barely fits.
    int factor(Cell c) const {
        const int room = steps(c);
        if (room >= _wished) return 10;
        return 10 + 30 * (_wished - std::max(room, _needed)) / std::max(_wished - _needed, 1);
    }

    static uint32_t atLeast(Cell a, Cell b) {
        const int across = std::abs(a.column - b.column), up = std::abs(a.row - b.row);
        return 10 * (SIDE * std::max(across, up) + (CORNER - SIDE) * std::min(across, up));
    }

    PlanResult search(Cell target) {
        _cost.fill(UNREACHED);
        size_t queued = 0;
        const auto push = [&](Cell c, uint32_t cost) {
            _cost[Grid::index(c)] = cost;
            _queue[queued++] = {cost + atLeast(c, _start), static_cast<uint32_t>(Grid::index(c))};
            std::push_heap(_queue.begin(), _queue.begin() + queued);
        };
        push(target, 0);
        while (queued > 0) {
            std::pop_heap(_queue.begin(), _queue.begin() + queued);
            const Entry entry = _queue[--queued];
            const Cell c {static_cast<int>(entry.cell % Grid::SIZE), static_cast<int>(entry.cell / Grid::SIZE)};
            if (c == _start) return PlanResult::FOUND;
            const uint32_t cost = _cost[entry.cell];
            if (entry.total != cost + atLeast(c, _start)) continue; // a cheaper way to it was found since
            for (int row = -1; row <= 1; row++) {
                for (int column = -1; column <= 1; column++) {
                    const Cell next {c.column + column, c.row + row};
                    if (next == c || !within(next) || !open(next)) continue;
                    const uint32_t through = cost + (row != 0 && column != 0 ? CORNER : SIDE) * factor(next);
                    if (through >= _cost[Grid::index(next)]) continue;
                    if (queued == QUEUE) return PlanResult::TOO_COMPLEX;
                    push(next, through);
                }
            }
        }
        return PlanResult::NO_WAY;
    }

    // Walks the costs down from the robot and keeps only the corners the way needs: from each, the farthest cell that a
    // straight line reaches without coming nearer to anything than the way itself does or a corner may be cut.
    PlanResult follow(const Point& robot, const Point& goal, Cell target, Path& path) {
        path.corners[path.count++] = robot;
        Cell corner = _start, last = _start, at = _start;
        int least = _cornered;
        while (!(at == target)) {
            const Cell next = downhill(at);
            least = std::min(least, steps(next));
            if (!(corner == at) && !straight(corner, next, least)) {
                if (path.count == Path::MAX_CORNERS - 1) return PlanResult::TOO_COMPLEX;
                path.corners[path.count++] = Grid::centre(last);
                corner = last;
                least = std::min({_cornered, steps(corner), steps(next)});
            }
            last = at = next;
        }
        path.corners[path.count++] = goal;
        return PlanResult::FOUND;
    }

    Cell downhill(Cell c) const {
        Cell best = c;
        uint32_t least = UNREACHED;
        for (int row = -1; row <= 1; row++) {
            for (int column = -1; column <= 1; column++) {
                const Cell next {c.column + column, c.row + row};
                const uint32_t cost = _cost[Grid::index(next)];
                if (next == c || cost == UNREACHED) continue;
                // As the search counted it: a step costs by the cell nearer to the robot, here c for every neighbour.
                const uint32_t through = cost + (row != 0 && column != 0 ? CORNER : SIDE) * factor(c);
                if (through >= least) continue;
                least = through;
                best = next;
            }
        }
        return best;
    }

    bool straight(Cell from, Cell to, int least) const {
        bool clear = true;
        Grid::line(from, to, [&](Cell c) { return clear = steps(c) >= least || c == from; });
        return clear;
    }

    const DistanceField* _field = nullptr;
    Cell _low, _high, _start;
    DistanceField _drops; // of the drops alone, if there is any
    bool _anyDrop = false;
    int _needed = 0, _wished = 0, _dropNeeded = 0, _startSteps = 0, _startDropSteps = 0;
    int _cornered = 0; // how near a corner may be cut, to stop and turn less often
    std::array<uint32_t, Grid::CELLS> _cost {};
    std::array<Entry, QUEUE> _queue {};
};

} // namespace mapping
