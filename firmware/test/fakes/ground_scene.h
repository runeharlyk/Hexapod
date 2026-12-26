#pragma once

// A made-up floor for the ground sensor's tests, and a VL53L5CX that looks at it: each zone's beam as a bundle of rays,
// what comes back weighed by the light each returns, so that a zone over an edge or along a flat floor reports what is
// brightest in it, or nothing. The figures are the datasheet's (DS13754, 8x8 zones); that a floor scatters light as a
// matt card does is assumed. It places the sensor with a rotation matrix of its own, as lidar_room.h does the lidar.

#include <lidar_room.h>
#include <mapping/ground_look.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <random>

namespace ground_scene {

/** How high the ground stands at a place, in m; 0 is the floor under the robot. */
using Ground = std::function<float(float x, float y)>;

inline float flat(float, float) { return 0; }

struct Sensor {
    mapping::GroundMount mount;
    float grey = 0.5f;      // the floor's reflectance: 0.05 black, 0.17 grey, 0.5 pale wood, 0.88 white
    float cardRange = 0.6f; // m at which a card of 0.17 is just seen: 0.4 to 0.6 in daylight, 0.6 to 0.9 in the dark
    float downError = 0.0f; // rad that it looks lower than `mount` says
    float longer = 0.0f;    // share by which it measures too long
    bool blind = false;
    std::mt19937 random {7};

    mapping::GroundLook look(const Ground& ground, const lidar_room::Body& body, int64_t timeUs) {
        constexpr int SIDE = mapping::GroundLook::SIDE;
        mapping::GroundLook out;
        out.timeUs = timeUs;
        out.status.fill(mapping::GroundLook::NO_TARGET);
        if (blind) return out;
        const lidar_room::Rotation turn(body);
        const float lens[3] = {body.x + turn.row(0, mount.x, mount.y, mount.z),
                               body.y + turn.row(1, mount.x, mount.y, mount.z),
                               body.height + turn.row(2, mount.x, mount.y, mount.z)};
        for (int zone = 0; zone < SIDE * SIDE; zone++) {
            constexpr int RAYS = 5;
            Seen rays[RAYS * RAYS];
            for (int i = 0; i < RAYS * RAYS; i++) {
                // The chip numbers its zones row by row; the package is turned with the sensor.
                float right = zone % SIDE + (i % RAYS + 0.5f) / RAYS - SIDE / 2.0f;
                float up = SIDE / 2.0f - zone / SIDE - (i / RAYS + 0.5f) / RAYS;
                for (int quarter = 0; quarter < (mount.quarterTurns & 3); quarter++) {
                    const float was = right;
                    right = up, up = -was;
                }
                const float x = right * PITCH, z = up * PITCH;
                const float cosine = std::cos(mount.down + downError), sine = std::sin(mount.down + downError);
                const float y = cosine + z * sine, rise = -sine + z * cosine;
                const float along[3] = {turn.row(0, x, y, rise), turn.row(1, x, y, rise), turn.row(2, x, y, rise)};
                rays[i] = cast(ground, lens, along);
            }
            report(rays, out.depthMm[zone], out.status[zone]);
        }
        return out;
    }

  private:
    static constexpr float PITCH = 2 * 0.41421356f / 8;

    struct Seen {
        float depth = 0, light = 0;
    };

    Seen cast(const Ground& ground, const float lens[3], const float along[3]) const {
        const float length = std::sqrt(along[0] * along[0] + along[1] * along[1] + along[2] * along[2]);
        constexpr float STEP = 0.02f, FARTHEST = 2.5f;
        const auto heightAt = [&](float depth) {
            return lens[2] + depth * along[2] - ground(lens[0] + depth * along[0], lens[1] + depth * along[1]);
        };
        for (float far = STEP; far < FARTHEST; far += STEP) {
            if (heightAt(far) > 0) continue;
            float near = far - STEP;
            for (int halving = 0; halving < 6; halving++) {
                const float middle = (near + far) / 2;
                (heightAt(middle) > 0 ? near : far) = middle;
            }
            // More than the ray itself went down in so little: it met a wall, not a floor.
            const bool wall = heightAt(near) - heightAt(far) > (far - near) * std::fabs(along[2]) + 0.005f;
            const float square = (wall ? std::hypot(along[0], along[1]) : std::fabs(along[2])) / length;
            const float way = far * length;
            return {far, grey * square / (way * way)};
        }
        return {};
    }

    // Targets less than 0.6 m apart are one to the sensor (UM2884, 5.3), somewhere between them.
    template <size_t N>
    void report(const Seen (&rays)[N], uint16_t& depthMm, uint8_t& status) {
        const Seen brightest =
            *std::max_element(rays, rays + N, [](const Seen& a, const Seen& b) { return a.light < b.light; });
        float light = 0, sum = 0, nearest = brightest.depth, farthest = brightest.depth;
        for (const Seen& ray : rays) {
            if (ray.light == 0 || std::fabs(ray.depth - brightest.depth) > 0.6f) continue;
            light += ray.light, sum += ray.light * ray.depth;
            nearest = std::min(nearest, ray.depth), farthest = std::max(farthest, ray.depth);
        }
        const float needed =
            0.17f / (cardRange * cardRange) * std::exp(std::normal_distribution<float>(0, 0.1f)(random));
        if (light / N < needed) return;
        const float depth = sum / light;
        // 2.7 sigma: 15 mm up to 0.2 m, 8 % beyond (table 19, in daylight).
        const float noise = (depth < 0.2f ? 0.015f : 0.08f * depth) / 2.7f;
        const float measured = depth * (1 + longer) + std::normal_distribution<float>(0, noise)(random);
        depthMm = static_cast<uint16_t>(std::lround(1000 * std::max(measured, 0.0f)));
        status = farthest - nearest > 0.15f ? 9 : 5;
    }
};

} // namespace ground_scene
