#pragma once

#include <mapping/grid.h>
#include <mapping/scan.h>
#include <algorithm>
#include <array>
#include <bitset>
#include <cstdint>

namespace mapping {

/**
 * What the lidar has seen: a cell counts up when a beam ends in it and down when one passes through, so that what has
 * gone is forgotten. 0 is a cell never seen.
 */
class OccupancyMap {
  public:
    static constexpr int LIMIT = 100; // what a cell's value stops at when it counts up
    // And down: so near to 0 that something new is taken in within two or three scans, however long the cell was free.
    static constexpr int FREE_LIMIT = -50;
    static constexpr int HIT = 35;
    static constexpr int MISS = 12;
    static constexpr int OCCUPIED = 20; // from here up something stands in the cell
    static constexpr int FREE = -10;    // from here down it is known to be free; between the two nothing is known

    void clear() {
        _cells.fill(0);
        _low = {Grid::SIZE, Grid::SIZE};
        _high = {-1, -1};
        _writes = 0;
    }

    int value(Cell c) const { return _cells[Grid::index(c)]; }
    bool occupied(Cell c) const { return value(c) >= OCCUPIED; }
    bool free(Cell c) const { return value(c) <= FREE; }
    const int8_t* cells() const { return _cells.data(); }

    /** The corners of the part ever written; low is past high while the map is empty. */
    Cell low() const { return _low; }
    Cell high() const { return _high; }
    /** Scans written since clear(). */
    uint32_t writes() const { return _writes; }

    /** Writes a scan made with the robot at `robot`. Each cell changes once, however many beams cross it. */
    void write(const Scan& scan, const Pose& robot) {
        _written.reset();
        const Cell from = Grid::cellAt(robot * scan.lidar);
        if (!Grid::contains(from)) return;
        atReturns(scan, robot, [this](Cell c) { change(c, HIT); });
        alongBeams(scan, robot, from, [this](Cell c) { change(c, -MISS); });
        _writes++;
    }

    /**
     * Takes from a scan only what it shows of cells never seen. A return beside something known is most likely that
     * thing, seen a little off.
     */
    void fillIn(const Scan& scan, const Pose& robot) {
        _written.reset();
        const Cell from = Grid::cellAt(robot * scan.lidar);
        if (!Grid::contains(from)) return;
        atReturns(scan, robot, [this](Cell c) {
            if (value(c) == 0 && !besideKnown(c)) change(c, HIT);
        });
        alongBeams(scan, robot, from, [this](Cell c) {
            if (value(c) == 0) change(c, -MISS);
        });
    }

  private:
    template <typename Visit>
    static void atReturns(const Scan& scan, const Pose& robot, Visit visit) {
        for (size_t i = 0; i < scan.count; i++) {
            if (!scan.points[i].solid) continue;
            const Cell hit = Grid::cellAt(robot * scan.points[i].at);
            if (Grid::contains(hit)) visit(hit);
        }
    }

    // Whether a cell next to it was occupied before the scan being written.
    bool besideKnown(Cell c) const {
        for (int row = -1; row <= 1; row++) {
            for (int column = -1; column <= 1; column++) {
                const Cell next {c.column + column, c.row + row};
                if (Grid::contains(next) && occupied(next) && !_written[Grid::index(next)]) return true;
            }
        }
        return false;
    }

    // Every cell a beam passed through.
    template <typename Visit>
    static void alongBeams(const Scan& scan, const Pose& robot, Cell from, Visit visit) {
        const Point lidar = robot * scan.lidar;
        for (size_t i = 0; i < scan.count; i++) {
            const ScanPoint& point = scan.points[i];
            const Point end = robot * point.at;
            const Cell to =
                Grid::cellAt({lidar.x + point.free * (end.x - lidar.x), lidar.y + point.free * (end.y - lidar.y)});
            Grid::line(from, to, [&](Cell c) {
                // The cell it ends in may hold what the beam met.
                if (!Grid::contains(c) || c == to) return false;
                visit(c);
                return true;
            });
        }
    }

    void change(Cell c, int by) {
        const size_t i = Grid::index(c);
        if (_written[i]) return;
        _written[i] = true;
        _cells[i] = static_cast<int8_t>(std::clamp(_cells[i] + by, FREE_LIMIT, LIMIT));
        _low = {std::min(_low.column, c.column), std::min(_low.row, c.row)};
        _high = {std::max(_high.column, c.column), std::max(_high.row, c.row)};
    }

    std::array<int8_t, Grid::CELLS> _cells {};
    std::bitset<Grid::CELLS> _written; // by the scan being written
    Cell _low {Grid::SIZE, Grid::SIZE}, _high {-1, -1};
    uint32_t _writes = 0;
};

} // namespace mapping
