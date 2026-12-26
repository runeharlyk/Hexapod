#pragma once

#include <mapping/geometry.h>
#include <mapping/level_frame.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace mapping {

/** One frame of the VL53L5CX, its zones row by row as the chip numbers them. */
struct GroundLook {
    static constexpr int SIDE = 8;
    static constexpr size_t ZONES = SIDE * SIDE;
    static constexpr uint8_t NO_TARGET = 255; // else the target's status by ST's UM2884, table 4

    int64_t timeUs = 0;
    std::array<uint16_t, ZONES> depthMm {}; // straight ahead of the sensor, not along the zone's beam
    std::array<uint8_t, ZONES> status {};
};

/** Where the sensor sits: its lens in the body frame, and how it looks. */
struct GroundMount {
    float x = 0, y = 0.117f, z = 0.002f; // m
    float down = 25 * PI / 180;          // rad below the body's front
    // By how many quarter turns, clockwise seen from behind it, the sensor is turned from lying with its receiving lens
    // on the robot's left. Lying so, zone 0 looks up to the left and zone 7 up to the right.
    int quarterTurns = 0;
};

/** What a look says about one place on the floor. */
struct GroundSight {
    enum class Kind : uint8_t {
        FLOOR,
        RAISED,
        DROP,
        UNSURE, // no measurement, or one that a flat floor explains as well as an obstacle does
    };
    Kind kind = Kind::UNSURE;
    bool doubtful = false; // by the sensor's own word, or as nothing at all came back
    Point at;              // in the level frame under the body
};

/**
 * Turns a look into sights by the tilt and height the body had. A zone is 5.6 deg high, and the upper ones look so
 * flatly that one covers more than a metre of floor. What it reports lies somewhere in there, so its middle alone would
 * make hazards out of a flat floor: a raised thing must also be nearer than the floor under the zone's lower edge, a
 * drop farther than the floor under its upper one.
 *
 * The next floor down a stair is often out of the sensor's reach, so a zone that sees nothing is a drop as well, where
 * a floor would be near and steep enough below it to return its light for sure.
 */
class GroundView {
  public:
    static constexpr float STEP_M = 0.03f;     // so far up or down from the floor the feet still walk
    static constexpr float TILT_ERROR = 0.02f; // m of height per m of depth: 1.1 deg of the IMU's and the mount's error
    static constexpr float RANGE_ERROR = 0.08f; // of the depth, for a grey target in light (datasheet, table 19)
    // The light a floor returns to be seen for sure, against a card of the same shade 1 m off and square on. By
    // estimate: the datasheet's ranges (table 18) are for such cards. Lower, and a dark floor passes for a drop;
    // higher, and an edge is known only right before the feet.
    static constexpr float SURE_LIGHT = 2.2f;

    explicit GroundView(const GroundMount& mount)
        : _mount(mount), _cos(std::cos(mount.down)), _sin(std::sin(mount.down)) {}

    /**
     * Calls `see(const GroundSight&)` for each zone. Returns false, and takes no missing return for a drop, when the
     * sensor sees nothing even where the robot stands: then it is the sensor that fails.
     */
    template <typename See>
    bool sights(const GroundLook& look, const LevelFrame& level, float height, See see) const {
        const float above = height + level.rise(_mount.x, _mount.y, _mount.z);
        const float edge = SPACING / 2 * level.rise(0, _sin, _cos);
        const bool seeing = seesNearby(look);
        for (int row = 0; row < GroundLook::SIDE; row++)
            for (int column = 0; column < GroundLook::SIDE; column++) {
                const size_t zone = zoneAt(row, column);
                const float across = (column - MIDDLE) * SPACING, up = (MIDDLE - row) * SPACING;
                const float dx = across, dy = _cos + up * _sin, dz = -_sin + up * _cos; // for 1 m of depth
                const float rise = level.rise(dx, dy, dz);
                const float nearestFloor = floorDepth(above, rise - edge);
                const float farthestFloor = floorDepth(above, rise + edge);
                const auto at = [&](float depth) {
                    return level.horizontal(_mount.x + depth * dx, _mount.y + depth * dy, _mount.z + depth * dz);
                };
                // The near edge of its floor returns the most light, so a zone that sees no floor sees none there.
                const Point drop =
                    level.horizontal(_mount.x + nearestFloor * dx, _mount.y + nearestFloor * (dy - SPACING / 2 * _sin),
                                     _mount.z + nearestFloor * (dz - SPACING / 2 * _cos));
                GroundSight sight;
                if (measured(look.status[zone])) {
                    const float depth = look.depthMm[zone] / 1000.0f;
                    const float rises = above + depth * rise, limit = STEP_M + TILT_ERROR * depth;
                    sight.doubtful = look.status[zone] != VALID;
                    if (rises > limit && depth < nearestFloor * (1 - RANGE_ERROR)) {
                        sight.kind = GroundSight::Kind::RAISED;
                        sight.at = at(depth);
                    } else if (rises < -limit && depth > farthestFloor * (1 + RANGE_ERROR)) {
                        sight.kind = GroundSight::Kind::DROP;
                        sight.at = drop;
                    } else if (std::fabs(rises) <= STEP_M) {
                        // No farther than the middle of the floor the zone looks at: the sensor's error in range would
                        // put it past an edge that the zone sees the floor before.
                        sight.kind = GroundSight::Kind::FLOOR;
                        sight.at = at(std::min(depth, floorDepth(above, rise)));
                    }
                } else if (seeing && floorLight(floorDepth(above, rise), dx, dy, dz, rise) > SURE_LIGHT) {
                    sight.kind = GroundSight::Kind::DROP;
                    sight.doubtful = true;
                    sight.at = drop;
                }
                see(sight);
            }
        return seeing;
    }

  private:
    static constexpr float SPACING = 2 * 0.41421356f / GroundLook::SIDE; // tan(45 deg / 2), datasheet, table 2
    static constexpr float MIDDLE = (GroundLook::SIDE - 1) / 2.0f;
    static constexpr int NEAR_ROWS = 3;
    static constexpr uint8_t VALID = 5, WRAP_UNCHECKED = 6, LARGE_PULSE = 9;

    // ST trusts the last two half as much; a floor seen at a slant gives a large pulse.
    static bool measured(uint8_t status) {
        return status == VALID || status == WRAP_UNCHECKED || status == LARGE_PULSE;
    }

    static float floorDepth(float above, float rise) {
        return rise < 0 ? above / -rise : std::numeric_limits<float>::infinity();
    }

    // By the square of the distance, and by the angle the beam meets the floor at, as a matt card scatters it.
    static float floorLight(float depth, float dx, float dy, float dz, float rise) {
        const float square = dx * dx + dy * dy + dz * dz;
        return std::max(-rise, 0.0f) / (std::sqrt(square) * square * depth * depth);
    }

    // The chip's number of the zone that looks at this row from the top and column from the left.
    size_t zoneAt(int row, int column) const {
        constexpr int LAST = GroundLook::SIDE - 1;
        switch (_mount.quarterTurns & 3) {
            case 1: return (LAST - column) * GroundLook::SIDE + row;
            case 2: return (LAST - row) * GroundLook::SIDE + LAST - column;
            case 3: return column * GroundLook::SIDE + LAST - row;
            default: return row * GroundLook::SIDE + column;
        }
    }

    bool seesNearby(const GroundLook& look) const {
        int seen = 0;
        for (int row = GroundLook::SIDE - NEAR_ROWS; row < GroundLook::SIDE; row++)
            for (int column = 0; column < GroundLook::SIDE; column++)
                seen += measured(look.status[zoneAt(row, column)]);
        return 2 * seen >= NEAR_ROWS * GroundLook::SIDE;
    }

    const GroundMount _mount;
    const float _cos, _sin;
};

} // namespace mapping
