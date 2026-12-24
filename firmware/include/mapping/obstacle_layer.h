#pragma once

#include <mapping/grid.h>
#include <algorithm>
#include <array>
#include <cstdint>

namespace mapping {

/**
 * What stands too low for the lidar, or where the floor ends, seen by another sensor: points on the map with their
 * height above the floor, and where the robot met something that none showed. Kept beside the lidar's map, whose beams
 * pass over these cells and would clear them.
 */
class ObstacleLayer {
  public:
    static constexpr float STEP_M = 0.03f; // so far up or down from the floor the feet still walk
    static constexpr int HIT = 40, MISS = 20, LIMIT = 100, CLOSED = 60;

    void clear() { _cells.fill(0); }

    void observe(const Point& at, float height) {
        const Cell c = Grid::cellAt(at);
        if (!Grid::contains(c)) return;
        int8_t& cell = _cells[Grid::index(c)];
        cell = static_cast<int8_t>(std::clamp(cell + (std::fabs(height) > STEP_M ? HIT : -MISS), 0, LIMIT));
    }

    /** Something stands there that no sensor saw: the robot walked into it. */
    void bump(const Point& at) {
        const Cell c = Grid::cellAt(at);
        if (Grid::contains(c)) _cells[Grid::index(c)] = LIMIT;
    }

    bool closed(Cell c) const { return _cells[Grid::index(c)] >= CLOSED; }

  private:
    std::array<int8_t, Grid::CELLS> _cells {};
};

} // namespace mapping
