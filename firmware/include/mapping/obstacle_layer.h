#pragma once

#include <mapping/grid.h>
#include <algorithm>
#include <array>
#include <bitset>
#include <cmath>
#include <cstdint>

namespace mapping {

/**
 * What another sensor sees of the floor: where it is, where it ends, and what stands on it too low for the lidar; and
 * where the robot met something that no sensor showed. Kept beside the lidar's map, whose beams pass over these cells
 * and would clear them.
 */
class ObstacleLayer {
  public:
    // A doubtful sight weighs half. Two looks at a hazard close its cell.
    static constexpr int HAZARD = 40, FLOOR = -20, LIMIT = 100, CLOSED = 60;

    void clear() {
        _cells.fill(0);
        _drops.reset();
        forgetFloor();
        _correction = {};
    }

    /** `drop` says that the floor ends there, which counts with evidence of a hazard. */
    void observe(Cell c, int evidence, bool drop = false) {
        if (!Grid::contains(c)) return;
        int8_t& cell = _cells[Grid::index(c)];
        if (cell == BUMPED) return;
        cell = static_cast<int8_t>(std::clamp(cell + evidence, 0, LIMIT));
        if (evidence > 0) _floor[c.row].reset(c.column);
        if (drop)
            _drops.set(Grid::index(c));
        else if (cell == 0)
            _drops.reset(Grid::index(c));
    }

    /** Something stands there that no sensor saw: the robot walked into it. A sensor that sees floor there is wrong. */
    void bump(const Point& at) {
        const Cell c = Grid::cellAt(at);
        if (Grid::contains(c)) _cells[Grid::index(c)] = BUMPED;
    }

    bool closed(Cell c) const { return _cells[Grid::index(c)] >= CLOSED; }
    /** Closed by what a sensor saw. */
    bool seen(Cell c) const { return closed(c) && _cells[Grid::index(c)] != BUMPED; }

    /** Closed as the floor ends there. */
    bool drop(Cell c) const { return closed(c) && _drops.test(Grid::index(c)); }

    /** The floor is there: seen, or stood on. */
    void seeFloor(Cell c) {
        if (!Grid::contains(c) || _cells[Grid::index(c)] != 0) return;
        _floor[c.row].set(c.column);
        _seenAt[Grid::index(c)] = stampOf(_correction);
    }
    bool floorSeen(Cell c) const { return Grid::contains(c) && _floor[c.row].test(c.column); }
    void forgetFloor() {
        for (auto& row : _floor) row.reset();
    }

    /**
     * The scans have moved the robot's place by `sum` so far, in m. Floor seen before the last MISPLACED_STEPS of that
     * is forgotten: it may lie on the map where there is none.
     */
    void correct(const Point& sum) {
        const Cell now {static_cast<int>(std::lround(sum.x / STEP_M)), static_cast<int>(std::lround(sum.y / STEP_M))};
        if (now == _correction) return;
        const bool leapt = misplaced(now.column - _correction.column, now.row - _correction.row);
        _correction = now;
        if (leapt) return forgetFloor();
        for (int row = 0; row < Grid::SIZE; row++) {
            if (_floor[row].none()) continue;
            for (int column = 0; column < Grid::SIZE; column++) {
                const Stamp seen = _seenAt[Grid::index({column, row})];
                if (misplaced(since(now.column, seen.column), since(now.row, seen.row))) _floor[row].reset(column);
            }
        }
    }

  private:
    static constexpr int8_t BUMPED = 127;
    static constexpr float STEP_M = 0.005f;
    static constexpr int MISPLACED_STEPS = 5; // with what the steps round off: 18 to 32 mm

    /** The sum of the corrections as a cell was seen, in steps and but for whole turns of 16. */
    struct Stamp {
        uint8_t column : 4, row : 4;
    };
    static Stamp stampOf(Cell c) { return {static_cast<uint8_t>(c.column & 15), static_cast<uint8_t>(c.row & 15)}; }
    static int since(int now, int seen) { return ((now - seen + 8) & 15) - 8; }
    static bool misplaced(int x, int y) { return x * x + y * y >= MISPLACED_STEPS * MISPLACED_STEPS; }

    std::array<int8_t, Grid::CELLS> _cells {};
    std::bitset<Grid::CELLS> _drops;
    std::array<std::bitset<Grid::SIZE>, Grid::SIZE> _floor {}; // by rows, most of which stay empty
    std::array<Stamp, Grid::CELLS> _seenAt {};
    Cell _correction; // so far, in steps
};

} // namespace mapping
