#pragma once

#include <mapping/grid.h>
#include <algorithm>
#include <array>
#include <cstdint>

namespace mapping {

/**
 * How far each cell lies from the nearest closed one, by steps of 3 to a side neighbour and 4 to a corner one: up to
 * 6 % less and 5 % more than the straight distance.
 */
class DistanceField {
  public:
    static constexpr float STEP_M = Grid::CELL_M / 3;
    static constexpr uint8_t FAR = 255; // 4.25 m and more

    float metres(Cell c) const { return _steps[Grid::index(c)] * STEP_M; }
    uint8_t steps(Cell c) const { return _steps[Grid::index(c)]; }

    /** Measures from the cells between `low` and `high`, both included, that `closed` names; elsewhere all is FAR. */
    template <typename Closed>
    void compute(Cell low, Cell high, Closed closed) {
        _steps.fill(FAR);
        low = {std::max(low.column, 1), std::max(low.row, 1)};
        high = {std::min(high.column, Grid::SIZE - 2), std::min(high.row, Grid::SIZE - 2)};
        for (int row = low.row; row <= high.row; row++) {
            for (int column = low.column; column <= high.column; column++) {
                uint8_t* at = &_steps[Grid::index({column, row})];
                *at = closed(Cell {column, row}) ? 0 : nearest(at, -1, -Grid::SIZE);
            }
        }
        for (int row = high.row; row >= low.row; row--) {
            for (int column = high.column; column >= low.column; column--) {
                uint8_t* at = &_steps[Grid::index({column, row})];
                *at = nearest(at, 1, Grid::SIZE);
            }
        }
    }

  private:
    // The distance through the neighbours already passed: the one beside, and the three in the row before.
    static uint8_t nearest(const uint8_t* at, int beside, int row) {
        const int side = std::min(at[beside], at[row]) + 3;
        const int corner = std::min(at[row - 1], at[row + 1]) + 4;
        return static_cast<uint8_t>(std::min({static_cast<int>(*at), side, corner}));
    }

    std::array<uint8_t, Grid::CELLS> _steps {};
};

} // namespace mapping
