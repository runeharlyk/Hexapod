#pragma once

#include <mapping/geometry.h>
#include <cstdlib>
#include <cstddef>
#include <cstdint>

namespace mapping {

/** A cell of the map: columns along x, rows along y. */
struct Cell {
    int column = 0, row = 0;
    bool operator==(const Cell&) const = default;
};

/** The squares the map is made of. The map's frame has its origin in the middle, where the robot started. */
struct Grid {
    static constexpr int SIZE = 400; // cells a side: 20 m
    static constexpr float CELL_M = 0.05f;
    static constexpr size_t CELLS = static_cast<size_t>(SIZE) * SIZE;

    static constexpr bool contains(Cell c) { return c.column >= 0 && c.column < SIZE && c.row >= 0 && c.row < SIZE; }
    static constexpr size_t index(Cell c) { return static_cast<size_t>(c.row) * SIZE + c.column; }
    static Cell cellAt(const Point& p) {
        return {static_cast<int>(std::floor(p.x / CELL_M)) + SIZE / 2,
                static_cast<int>(std::floor(p.y / CELL_M)) + SIZE / 2};
    }
    static constexpr Point centre(Cell c) {
        return {(c.column - SIZE / 2 + 0.5f) * CELL_M, (c.row - SIZE / 2 + 0.5f) * CELL_M};
    }

    /** Visits the cells of the line from `from` to `to`, both included, until `visit` returns false. */
    template <typename Visit>
    static void line(Cell from, Cell to, Visit visit) {
        const int across = std::abs(to.column - from.column), up = std::abs(to.row - from.row);
        const int columnStep = to.column > from.column ? 1 : -1, rowStep = to.row > from.row ? 1 : -1;
        int error = across - up;
        for (;;) {
            if (!visit(from) || from == to) return;
            const int twice = 2 * error;
            if (twice > -up) {
                error -= up;
                from.column += columnStep;
            }
            if (twice < across) {
                error += across;
                from.row += rowStep;
            }
        }
    }
};

} // namespace mapping
