#pragma once

#include <mapping/grid.h>
#include <algorithm>
#include <array>
#include <bitset>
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
        _floor.reset();
    }

    /** `drop` says that the floor ends there, which counts with evidence of a hazard. */
    void observe(Cell c, int evidence, bool drop = false) {
        if (!Grid::contains(c)) return;
        int8_t& cell = _cells[Grid::index(c)];
        if (cell == BUMPED) return;
        cell = static_cast<int8_t>(std::clamp(cell + evidence, 0, LIMIT));
        if (evidence > 0) _floor.reset(Grid::index(c));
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
        if (Grid::contains(c) && _cells[Grid::index(c)] == 0) _floor.set(Grid::index(c));
    }
    bool floorSeen(Cell c) const { return Grid::contains(c) && _floor.test(Grid::index(c)); }
    void forgetFloor() { _floor.reset(); }

  private:
    static constexpr int8_t BUMPED = 127;

    std::array<int8_t, Grid::CELLS> _cells {};
    std::bitset<Grid::CELLS> _drops, _floor;
};

} // namespace mapping
