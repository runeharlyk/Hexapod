#pragma once

#include <mapping/ground_look.h>
#include <mapping/navigator.h>
#include <mapping/obstacle_layer.h>
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace mapping {

/** Takes the ground sensor's looks into the obstacle layer, and says when a walk must stop for what they show. */
class GroundWatch {
  public:
    GroundWatch(const GroundMount& mount, const Footprint& footprint) : _view(mount), _footprint(footprint) {}

    /**
     * `then` is how the body stood at the look, and `robot` its place on the map, none while that is not known. True
     * when the walk under way is to end: for a cell the layer has closed, and for hazards in this look and the ones
     * just before, which at a walk fall on another cell each time.
     */
    bool take(const GroundLook& look, const MotionSample& then, const std::optional<Pose>& robot,
              const Navigator& navigator, ObstacleLayer& layer) {
        _hazards *= KEPT;
        _verdicts = 0;
        size_t zone = 0;
        std::array<std::optional<Cell>, GroundLook::ZONES> floorAt; // from the top left, row by row
        const bool seeing = _view.sights(look, LevelFrame(then), then.height, [&](const GroundSight& sight) {
            std::optional<Cell>& here = floorAt[zone++];
            const bool ownLegs = sight.kind == GroundSight::Kind::RAISED && sight.at.y < _footprint.front;
            if (!robot || sight.kind == GroundSight::Kind::UNSURE || ownLegs) return;
            const bool floor = sight.kind == GroundSight::Kind::FLOOR;
            const int weight = floor ? ObstacleLayer::FLOOR : ObstacleLayer::HAZARD;
            if (floor) here = Grid::cellAt(*robot * sight.at);
            judge({.cell = Grid::cellAt(*robot * sight.at),
                   .evidence = sight.doubtful ? weight / 2 : weight,
                   .drop = sight.kind == GroundSight::Kind::DROP});
            _hazards += !floor && navigator.inGroundStrip(sight.at);
        });
        for (size_t i = 0; i < _verdicts; i++) layer.observe(_judged[i].cell, _judged[i].evidence, _judged[i].drop);
        noteFloor(floorAt, layer);
        if (seeing) _seenUs = look.timeUs;
        if (!robot) return false;
        return _hazards >= ENOUGH ||
               navigator.groundHazard([&](const Point& p) { return layer.seen(Grid::cellAt(*robot * p)); });
    }

    /** When the sensor last saw the floor right ahead of the robot. */
    std::optional<int64_t> seenUs() const { return _seenUs; }

  private:
    static constexpr float KEPT = 0.75f, ENOUGH = 1.5f; // zones: two in one look, or one in two on end

    struct Verdict {
        Cell cell;
        int evidence;
        bool drop;
    };

    // A cell counts once a look, whatever number of zones fall in it, and for a hazard if one of them shows one: right
    // before a box most of them see the floor in front of it.
    void judge(const Verdict& of) {
        for (size_t i = 0; i < _verdicts; i++) {
            Verdict& v = _judged[i];
            if (!(v.cell == of.cell)) continue;
            const bool hazard = v.evidence > 0 || of.evidence > 0;
            v.evidence = hazard ? std::max(v.evidence, of.evidence) : std::min(v.evidence, of.evidence);
            v.drop |= of.drop;
            return;
        }
        _judged[_verdicts++] = of;
    }

    // Between two zones side by side or one above the other that both see the floor, it is there as well.
    static void noteFloor(const std::array<std::optional<Cell>, GroundLook::ZONES>& at, ObstacleLayer& layer) {
        constexpr size_t SIDE = GroundLook::SIDE;
        const auto along = [&](size_t a, size_t b) {
            if (at[a] && at[b]) Grid::line(*at[a], *at[b], [&](Cell c) { return layer.seeFloor(c), true; });
        };
        for (size_t row = 0; row < SIDE; row++)
            for (size_t column = 0; column < SIDE; column++) {
                const size_t zone = row * SIDE + column;
                along(zone, column + 1 < SIDE ? zone + 1 : zone);
                if (row + 1 < SIDE) along(zone, zone + SIDE);
            }
    }

    GroundView _view;
    const Footprint _footprint;
    float _hazards = 0;
    std::array<Verdict, GroundLook::ZONES> _judged {};
    size_t _verdicts = 0;
    std::optional<int64_t> _seenUs;
};

} // namespace mapping
