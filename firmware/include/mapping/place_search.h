#pragma once

#include <mapping/distance_field.h>
#include <mapping/occupancy_map.h>
#include <mapping/scan_matcher.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <optional>

namespace mapping {

/**
 * Finds the robot on a map it was taken off, from one scan: every free place and heading is tried coarsely, the best
 * few distinct ones are refined and judged by how the scan fits the map. It takes seconds on an ESP32-S3 (estimated),
 * so the robot must stand still.
 */
class PlaceSearch {
  public:
    enum class Result { FOUND, NOWHERE, AMBIGUOUS };

    static constexpr int PLACE_STEP = 3;     // cells between the places tried
    static constexpr int HEADINGS = 72;      // tried at each
    static constexpr size_t RETURNS = 90;    // of the scan, spread evenly
    static constexpr float REACH_M = 0.30f;  // how far from a wall a return still counts, falling to 0
    static constexpr size_t CANDIDATES = 12; // refined
    static constexpr float APART_M = 0.5f, APART_RAD = PI / 6; // nearer than this two candidates are one place
    static constexpr float GOOD_FIT = 0.88f;
    static constexpr float SHORT_OF_M = 0.20f; // of its end a beam is not judged for what it went through
    static constexpr float CLEAR_LEAD = 0.08f; // of the best place's fit over the next one's
    static constexpr int MIN_KNOWN = 100;      // returns that fall on the known map, or the fit says nothing

    /**
     * `field` is a workspace. On FOUND `pose` is where the robot stood at the scan's end. `rest` is called between the
     * headings tried and between the candidates.
     */
    Result find(const OccupancyMap& map, const Scan& scan, DistanceField& field, Pose& pose, void (*rest)() = [] {}) {
        field.compute(map.low(), map.high(), [&](Cell c) { return map.occupied(c); });
        choose(map, scan, field, rest);
        std::optional<Pose> best;
        float bestShare = 0, nextShare = 0;
        for (size_t i = 0; i < _count; i++) {
            rest();
            const Pose refined = refine(map, scan, field, _candidates[i].pose);
            const Fit fit = ScanMatcher::fit(map, scan, refined);
            if (fit.known() < MIN_KNOWN) continue;
            const float share = fit.share() - blocked(map, scan, refined);
            if (best && samePlace(refined, *best)) {
                if (share > bestShare) best = refined, bestShare = share;
            } else if (!best || share > bestShare) {
                nextShare = best ? bestShare : 0;
                best = refined, bestShare = share;
            } else {
                nextShare = std::max(nextShare, share);
            }
        }
        if (!best || bestShare < GOOD_FIT) return Result::NOWHERE;
        if (bestShare - nextShare < CLEAR_LEAD) return Result::AMBIGUOUS;
        pose = *best;
        return Result::FOUND;
    }

  private:
    struct Candidate {
        Pose pose;
        int score = 0;
    };

    static bool samePlace(const Pose& a, const Pose& b) {
        return std::hypot(a.x - b.x, a.y - b.y) < APART_M && std::fabs(wrapAngle(a.yaw - b.yaw)) < APART_RAD;
    }

    static int closeness(const DistanceField& field, Cell c) {
        constexpr int REACH = static_cast<int>(REACH_M / DistanceField::STEP_M);
        return Grid::contains(c) ? std::max(REACH - field.steps(c), 0) : 0;
    }

    static int closeness(const DistanceField& field, const Scan& scan, const Pose& pose) {
        int sum = 0;
        for (size_t i = 0; i < scan.count; i++)
            if (scan.points[i].solid) sum += closeness(field, Grid::cellAt(pose * scan.points[i].at));
        return sum;
    }

    void choose(const OccupancyMap& map, const Scan& scan, const DistanceField& field, void (*rest)()) {
        _count = 0;
        size_t solid = 0;
        for (size_t i = 0; i < scan.count; i++) solid += scan.points[i].solid;
        const size_t every = std::max<size_t>(solid / RETURNS, 1);
        for (int heading = 0; heading < HEADINGS; heading++) {
            rest();
            const float yaw = heading * 2 * PI / HEADINGS;
            std::array<Cell, 2 * RETURNS> offsets;
            size_t offsetCount = 0, seen = 0;
            for (size_t i = 0; i < scan.count && offsetCount < offsets.size(); i++) {
                if (!scan.points[i].solid || seen++ % every != 0) continue;
                const Point turned = Pose {0, 0, yaw} * scan.points[i].at;
                offsets[offsetCount++] = {static_cast<int>(std::lround(turned.x / Grid::CELL_M)),
                                          static_cast<int>(std::lround(turned.y / Grid::CELL_M))};
            }
            for (int row = map.low().row; row <= map.high().row; row += PLACE_STEP) {
                for (int column = map.low().column; column <= map.high().column; column += PLACE_STEP) {
                    if (!map.free({column, row})) continue;
                    int score = 0;
                    for (size_t i = 0; i < offsetCount; i++)
                        score += closeness(field, {column + offsets[i].column, row + offsets[i].row});
                    const Point at = Grid::centre({column, row});
                    keep({{at.x, at.y, wrapAngle(yaw)}, score});
                }
            }
        }
    }

    // The best candidates so far, no two of them the same place.
    void keep(const Candidate& candidate) {
        if (_count == CANDIDATES && candidate.score <= _worst) return;
        size_t slot = _count;
        for (size_t i = 0; i < _count; i++) {
            if (!samePlace(_candidates[i].pose, candidate.pose)) continue;
            if (_candidates[i].score >= candidate.score) return;
            slot = i;
            break;
        }
        if (slot == CANDIDATES)
            slot = std::min_element(_candidates.begin(), _candidates.end(), byScore) - _candidates.begin();
        _candidates[slot] = candidate;
        if (slot == _count) _count++;
        _worst = std::min_element(_candidates.begin(), _candidates.begin() + _count, byScore)->score;
    }
    static bool byScore(const Candidate& a, const Candidate& b) { return a.score < b.score; }

    // The share of the beams that would have gone through something known to stand there. A room turned half round fits
    // its own walls; its furniture then stands in the beams' way.
    static float blocked(const OccupancyMap& map, const Scan& scan, const Pose& pose) {
        const Point lidar = pose * scan.lidar;
        int beams = 0, stopped = 0;
        for (size_t i = 0; i < scan.count; i++) {
            if (!scan.points[i].solid) continue;
            const Point end = pose * scan.points[i].at;
            const float length = distance(lidar, end);
            if (length <= SHORT_OF_M) continue;
            const float share = 1 - SHORT_OF_M / length;
            const Point before {lidar.x + share * (end.x - lidar.x), lidar.y + share * (end.y - lidar.y)};
            bool open = true;
            Grid::line(Grid::cellAt(lidar), Grid::cellAt(before),
                       [&](Cell c) { return open = !Grid::contains(c) || !map.occupied(c); });
            beams++;
            stopped += !open;
        }
        return beams > 0 ? static_cast<float>(stopped) / beams : 0;
    }

    // Climbs from the coarse place to the nearest best one, then lets the matcher finish on the map itself.
    static Pose refine(const OccupancyMap& map, const Scan& scan, const DistanceField& field, Pose pose) {
        int best = closeness(field, scan, pose);
        for (float move = 0.08f, turn = 0.04f; move > 0.01f; move /= 2, turn /= 2) {
            for (bool improved = true; improved;) {
                improved = false;
                const Pose centre = pose;
                for (const Pose& step : {Pose {move, 0, 0}, Pose {-move, 0, 0}, Pose {0, move, 0}, Pose {0, -move, 0},
                                         Pose {0, 0, turn}, Pose {0, 0, -turn}}) {
                    const Pose trial {centre.x + step.x, centre.y + step.y, centre.yaw + step.yaw};
                    const int score = closeness(field, scan, trial);
                    if (score <= best) continue;
                    best = score;
                    pose = trial;
                    improved = true;
                }
            }
        }
        constexpr Symmetric3 LOOSE {.xx = 0.01f, .yy = 0.01f, .tt = 0.01f};
        return ScanMatcher::match(map, scan, {pose, LOOSE}).pose;
    }

    std::array<Candidate, CANDIDATES> _candidates {};
    size_t _count = 0;
    int _worst = 0;
};

} // namespace mapping
