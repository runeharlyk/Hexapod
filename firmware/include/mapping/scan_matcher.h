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
            int most = OccupancyMap::FREE_LIMIT;
            for (int row = -1; row <= 1; row++)
                for (int column = -1; column <= 1; column++)
                    most = std::max(most, map.value({c.column + column, c.row + row}));
            if (most >= OccupancyMap::OCCUPIED)
                fit.onOccupied++;
            else if (map.free(c))
                fit.onFree++;
            else
                fit.onUnseen++;
        }
        return fit;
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
