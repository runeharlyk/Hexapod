#pragma once

#include <mapping/occupancy_map.h>
#include <mapping/scan.h>
#include <algorithm>
#include <array>
#include <cmath>

namespace mapping {

/** A symmetric 3 x 3 matrix over x, y and yaw. */
struct Symmetric3 {
    float xx = 0, xy = 0, xt = 0, yy = 0, yt = 0, tt = 0;

    Symmetric3 operator+(const Symmetric3& o) const {
        return {xx + o.xx, xy + o.xy, xt + o.xt, yy + o.yy, yt + o.yt, tt + o.tt};
    }
    std::array<float, 3> operator*(const std::array<float, 3>& v) const {
        return {xx * v[0] + xy * v[1] + xt * v[2], xy * v[0] + yy * v[1] + yt * v[2],
                xt * v[0] + yt * v[1] + tt * v[2]};
    }
    /** For a positive definite matrix, in double: its entries lie many powers of ten apart. */
    Symmetric3 inverted() const {
        const double a = double(yy) * tt - double(yt) * yt, b = double(xt) * yt - double(xy) * tt,
                     c = double(xy) * yt - double(yy) * xt;
        const double scale = 1 / (xx * a + xy * b + xt * c);
        return {float(a * scale),
                float(b * scale),
                float(c * scale),
                float((double(xx) * tt - double(xt) * xt) * scale),
                float((double(xt) * xy - double(xx) * yt) * scale),
                float((double(xx) * yy - double(xy) * xy) * scale)};
    }
};

/** A pose and how far off it may be, as the variances and covariances of x, y and yaw. */
struct PoseEstimate {
    Pose pose;
    Symmetric3 covariance;
};

/** How a scan lies on the map: its solid returns on cells that hold something, and on cells known to be free. */
struct Fit {
    int onOccupied = 0, onFree = 0, onUnseen = 0;

    int known() const { return onOccupied + onFree; }
    /** The share of the returns from places the map knows that the map agrees with. */
    float share() const { return known() > 0 ? static_cast<float>(onOccupied) / known() : 0; }
};

/**
 * Finds the pose a scan was made from: the one that puts its returns on the map's occupied cells, weighed against the
 * pose the odometry predicts and how far off that may be. What the scan does not show, such as the way along a bare
 * corridor, stays as predicted.
 */
class ScanMatcher {
  public:
    static constexpr int MAX_ROUNDS = 10;
    // How much one return tells against the prediction: its own noise, the cells' coarseness, and that neighbouring
    // returns err alike. Fitted in the simulated rooms.
    static constexpr float WEIGHT = 0.5f;

    // The direction the scan shows least must show at least this share of what the clearest one does, or it counts as
    // not seen: the end of a corridor 1.2 m wide passes from some 6 m on.
    static constexpr float LEAST_SEEN = 0.02f;

    static PoseEstimate match(const OccupancyMap& map, const Scan& scan, const PoseEstimate& predicted) {
        const Symmetric3 prior = predicted.covariance.inverted();
        PoseEstimate best = predicted;
        for (int round = 0; round < MAX_ROUNDS; round++) {
            Symmetric3 seen;
            std::array<float, 3> pull = pullOf(map, scan, best.pose, seen);
            const std::array<float, 3> away =
                prior * std::array<float, 3> {best.pose.x - predicted.pose.x, best.pose.y - predicted.pose.y,
                                              wrapAngle(best.pose.yaw - predicted.pose.yaw)};
            for (int i = 0; i < 3; i++) pull[i] -= away[i];
            best.covariance = (prior + seen).inverted();
            const std::array<float, 3> step = best.covariance * pull;
            best.pose = {best.pose.x + step[0], best.pose.y + step[1], wrapAngle(best.pose.yaw + step[2])};
            if (std::fabs(step[0]) + std::fabs(step[1]) < 5e-4f && std::fabs(step[2]) < 2e-4f) break;
        }
        return best;
    }

    static Fit fit(const OccupancyMap& map, const Scan& scan, const Pose& pose) {
        Fit fit;
        for (size_t i = 0; i < scan.count; i++) {
            if (!scan.points[i].solid) continue;
            const Cell c = Grid::cellAt(pose * scan.points[i].at);
            if (!inside(c)) continue;
            if (onOccupied(map, c))
                fit.onOccupied++;
            else if (map.free(c))
                fit.onFree++;
            else
                fit.onUnseen++;
        }
        return fit;
    }

    /** Where along a line a scan fits the map, from where it was taken to be. */
    struct Slide {
        Point by;
        bool clear = false;     // it fits there and nowhere else
        bool elsewhere = false; // not clear, but something known stands where it would fit better than here
    };

    /** A direction of the map, of length 1, in the frame of a scan made at `pose`. */
    static Point inScan(const Pose& pose, const Point& direction) {
        const float c = std::cos(pose.yaw), s = std::sin(pose.yaw);
        return {c * direction.x + s * direction.y, c * direction.y - s * direction.x};
    }

    /** Whether a return lies on a surface across `along`, a direction in the scan's frame, to within 30 deg. */
    static bool across(const ScanPoint& p, const Point& along) {
        return std::fabs(p.across.x * along.x + p.across.y * along.y) >= 0.87f;
    }

    /**
     * Whether a return is above the floor however the beam is off, to 3 deg, which holds within some 3 m. Farther ahead
     * a beam that points a little down draws the floor as a wall across the way, which goes along with the robot.
     */
    static bool surelyAboveFloor(const Scan& scan, const ScanPoint& p) {
        constexpr float BEAM_OFF = 0.052f;
        return p.height - BEAM_OFF * distance(p.at, scan.lidar) >= ScanBuilder::FLOOR_MARGIN_M;
    }

    /**
     * Tells which returns of a scan lie on walls: those surely above the floor, and farther off those on a surface that
     * faces the robot with another as far on the opposite side. The plane of a beam that is off meets the floor on one
     * side only.
     */
    class Walls {
      public:
        explicit Walls(const Scan& scan) : _scan(scan) {
            for (size_t i = 0; i < scan.count; i++) {
                const ScanPoint& p = scan.points[i];
                if (p.solid && !surelyAboveFloor(scan, p) && faces(p))
                    _doubtful[sector(p)] += APART * distance(p.at, scan.lidar);
            }
        }

        bool operator()(const ScanPoint& p) const {
            if (!p.solid) return false;
            if (surelyAboveFloor(_scan, p)) return true;
            float opposite = 0; // m of surface
            for (int beside = -1; beside <= 1; beside++)
                opposite += _doubtful[(sector(p) + SECTORS / 2 + beside) % SECTORS];
            return faces(p) && opposite >= CLEARLY_M;
        }

      private:
        static constexpr int SECTORS = 12;

        // To within 60 deg, as a wall beside the way does not.
        bool faces(const ScanPoint& p) const {
            const Point beam {p.at.x - _scan.lidar.x, p.at.y - _scan.lidar.y};
            return std::fabs(p.across.x * beam.x + p.across.y * beam.y) >= 0.5f * std::hypot(beam.x, beam.y);
        }
        int sector(const ScanPoint& p) const {
            const float bearing = std::atan2(p.at.y - _scan.lidar.y, p.at.x - _scan.lidar.x);
            return std::clamp(static_cast<int>((bearing + PI) / (2 * PI) * SECTORS), 0, SECTORS - 1);
        }

        const Scan& _scan;
        std::array<float, SECTORS> _doubtful {}; // m of facing surface that may be the floor
    };

    /**
     * Whether surfaces that stand across `along`, or to within 60 deg of it, hold a scan made at `pose` in its place
     * along it. The walls beside that way seem to as well where they lie aslant on the grid, by the steps they are
     * drawn in. What may be the floor counts only where the map knows a wall.
     */
    static bool holds(const OccupancyMap& map, const Scan& scan, const Pose& pose, const Point& along) {
        const Point inScansFrame = inScan(pose, along);
        const Walls isWall(scan);
        float surface = 0; // m
        for (size_t i = 0; i < scan.count; i++) {
            const ScanPoint& p = scan.points[i];
            const float share = p.across.x * inScansFrame.x + p.across.y * inScansFrame.y;
            if (!p.solid || std::fabs(share) < 0.5f) continue;
            const Cell cell = Grid::cellAt(pose * p.at);
            const bool onWall = isWall(p);
            if (inside(cell) && besideAny(cell, [&](Cell c) { return map.occupied(c) && (onWall || map.isWall(c)); }))
                surface += share * share * APART * distance(p.at, scan.lidar);
        }
        return surface >= CLEARLY_M;
    }

    /**
     * Slides a scan made about `pose` by up to `reach` to either side. Only the surfaces across that way count, such as
     * the end of a corridor: its long walls would tell only how evenly they are drawn.
     */
    static Slide slide(const OccupancyMap& map, const Scan& scan, const Pose& pose, const Point& reach) {
        constexpr int MOST = 100; // cells to either side
        constexpr int BESIDE = 3; // a return agrees with the cells beside the occupied one too
        const float length = std::hypot(reach.x, reach.y);
        const Point along {reach.x / length, reach.y / length}, inScansFrame = inScan(pose, along);
        const int cells = std::min(static_cast<int>(std::ceil(length / Grid::CELL_M)), MOST);
        std::array<float, 2 * MOST + 1> agree {}; // m of surface
        const auto counts = [&](const ScanPoint& p) {
            return p.solid && across(p, inScansFrame) && surelyAboveFloor(scan, p);
        };
        for (size_t i = 0; i < scan.count; i++) {
            const ScanPoint& p = scan.points[i];
            if (!counts(p)) continue;
            const float surface = APART * distance(p.at, scan.lidar);
            const Point at = pose * p.at;
            for (int k = 0; k <= 2 * cells; k++) {
                const float by = (k - cells) * Grid::CELL_M;
                const Cell cell = Grid::cellAt({at.x + by * along.x, at.y + by * along.y});
                if (inside(cell)) agree[k] += onOccupied(map, cell) ? surface : map.free(cell) ? -surface : 0;
            }
        }
        int best = cells;
        for (int k = 0; k <= 2 * cells; k++)
            if (agree[k] > agree[best]) best = k;
        int last = best; // of several alike, of which the middle one counts
        if (best != cells)
            while (last < 2 * cells && agree[last + 1] == agree[best]) last++;
        float next = 0;
        for (int k = 0; k <= 2 * cells; k++)
            if (k < best - BESIDE || k > last + BESIDE) next = std::max(next, agree[k]);
        const float by = ((best + last) / 2 - cells) * Grid::CELL_M;
        bool clear = agree[best] - next >= CLEARLY_M;
        if (clear) {
            // Nor would it see there what stands behind something else, such as the like wall of another room.
            const Pose there {pose.x + by * along.x, pose.y + by * along.y, pose.yaw};
            float seen = 0;
            for (size_t i = 0; i < scan.count; i++) {
                const ScanPoint& p = scan.points[i];
                if (counts(p) && inSight(map, there * scan.lidar, there * p.at))
                    seen += APART * distance(p.at, scan.lidar);
            }
            clear = seen >= CLEARLY_M;
        }
        return {.by = {by * along.x, by * along.y},
                .clear = clear,
                .elsewhere = !clear && std::abs(best - cells) > BESIDE &&
                             agree[best] - std::max(agree[cells], 0.0f) >= HARDLY_M};
    }

    /** How well a scan shows the place: along the direction it shows most clearly, and across that. */
    struct Sight {
        float most = 0, least = 0;
        Point clearest;
    };
    static Sight sightOf(const Symmetric3& seen) {
        const float mean = (seen.xx + seen.yy) / 2, half = (seen.xx - seen.yy) / 2;
        const float radius = std::hypot(half, seen.xy), angle = std::atan2(seen.xy, half) / 2;
        return {mean + radius, mean - radius, {std::cos(angle), std::sin(angle)}};
    }

  private:
    static constexpr float APART = 0.0126f; // rad, of two returns
    // Of surface, by which a place fits better than any other to be clear, or than here to be a hint. A person's legs,
    // which may go along as well, show less.
    static constexpr float CLEARLY_M = 0.3f, HARDLY_M = 0.1f;

    // Whether something occupied stands between, but for what the beam ends at.
    static bool inSight(const OccupancyMap& map, const Point& from, const Point& to) {
        const float length = distance(from, to), share = std::max(1 - 3 * Grid::CELL_M / length, 0.0f);
        const Point before {from.x + share * (to.x - from.x), from.y + share * (to.y - from.y)};
        bool open = true;
        Grid::line(Grid::cellAt(from), Grid::cellAt(before), [&](Cell c) {
            open = !Grid::contains(c) || !map.occupied(c);
            return open;
        });
        return open;
    }

    // It, or a cell right beside it.
    template <typename Is>
    static bool besideAny(Cell c, Is is) {
        for (int row = -1; row <= 1; row++)
            for (int column = -1; column <= 1; column++)
                if (is(Cell {c.column + column, c.row + row})) return true;
        return false;
    }

    static bool onOccupied(const OccupancyMap& map, Cell c) {
        return besideAny(c, [&](Cell at) { return map.occupied(at); });
    }

    static bool inside(Cell c) {
        return c.column >= 1 && c.column < Grid::SIZE - 1 && c.row >= 1 && c.row < Grid::SIZE - 1;
    }

    // The returns' joint pull toward occupied cells, and what they show of the pose (`seen`, an information matrix):
    // Gauss-Newton on how far the map's value at a return, taken between the four nearest cells' centres, falls short
    // of the strongest of them; free and unseen cells count as 0.
    static std::array<float, 3> pullOf(const OccupancyMap& map, const Scan& scan, const Pose& pose, Symmetric3& seen) {
        const float c = std::cos(pose.yaw), s = std::sin(pose.yaw);
        const int8_t* cells = map.cells();
        float px = 0, py = 0, pt = 0;
        for (size_t i = 0; i < scan.count; i++) {
            if (scan.points[i].floor) continue;
            const Point& p = scan.points[i].at;
            const float rx = c * p.x - s * p.y, ry = s * p.x + c * p.y;
            const float column = (pose.x + rx) / Grid::CELL_M + (Grid::SIZE / 2 - 0.5f);
            const float row = (pose.y + ry) / Grid::CELL_M + (Grid::SIZE / 2 - 0.5f);
            const Cell cell {static_cast<int>(column), static_cast<int>(row)};
            if (!inside(cell)) continue;
            const float u = column - cell.column, v = row - cell.row;
            const int8_t* near = cells + Grid::index(cell);
            const float m00 = std::max<int>(near[0], 0), m10 = std::max<int>(near[1], 0);
            const float m01 = std::max<int>(near[Grid::SIZE], 0), m11 = std::max<int>(near[Grid::SIZE + 1], 0);
            const float below = m00 + u * (m10 - m00), above = m01 + u * (m11 - m01);
            // Short of the strongest cell around, not of a sure one: a wall drawn once is weak, and would push the pose
            // across itself for what its cells lack.
            const float missing = std::max({m00, m10, m01, m11}) - (below + v * (above - below));
            float gx = (m10 - m00) + v * ((m11 - m01) - (m10 - m00)), gy = above - below;
            // A return tells only how far off its surface is, not where along it: the cells of a wall differ among
            // themselves, and along a bare corridor that would hold the robot back.
            const Point& across = scan.points[i].across;
            if (across.x != 0 || across.y != 0) {
                const float nx = c * across.x - s * across.y, ny = s * across.x + c * across.y;
                const float slope = gx * nx + gy * ny;
                gx = slope * nx, gy = slope * ny;
            }
            const float gt = gy * rx - gx * ry;
            seen.xx += gx * gx;
            seen.xy += gx * gy;
            seen.xt += gx * gt;
            seen.yy += gy * gy;
            seen.yt += gy * gt;
            seen.tt += gt * gt;
            px += gx * missing;
            py += gy * missing;
            pt += gt * missing;
        }
        std::array<float, 3> pull {px, py, pt};
        dropUnseenDirection(seen, pull);
        constexpr float PER_M = 1.0f / (OccupancyMap::LIMIT * Grid::CELL_M);
        constexpr float SCALE = WEIGHT * PER_M * PER_M;
        seen = {seen.xx * SCALE, seen.xy * SCALE, seen.xt * SCALE, seen.yy * SCALE, seen.yt * SCALE, seen.tt * SCALE};
        constexpr float PULL = WEIGHT * PER_M / OccupancyMap::LIMIT;
        return {pull[0] * PULL, pull[1] * PULL, pull[2] * PULL};
    }

    // Where all surfaces run one way, what little the returns seem to tell along them is the noise in the surfaces'
    // directions, and always pulls the same way: over 5 m of bare corridor up to 0.4 m. It is dropped.
    static void dropUnseenDirection(Symmetric3& seen, std::array<float, 3>& pull) {
        const Sight sight = sightOf(seen);
        if (sight.least >= LEAST_SEEN * sight.most) return;
        const float x = sight.clearest.x, y = sight.clearest.y, most = sight.most;
        const float turning = x * seen.xt + y * seen.yt, along = x * pull[0] + y * pull[1];
        seen = {most * x * x, most * x * y, turning * x, most * y * y, turning * y, seen.tt};
        pull = {along * x, along * y, pull[2]};
    }
};

} // namespace mapping
