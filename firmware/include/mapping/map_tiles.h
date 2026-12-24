#pragma once

#include <mapping/grid.h>
#include <mapping/obstacle_layer.h>
#include <mapping/occupancy_map.h>
#include <platform_shared/message.pb.h>
#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <iterator>
#include <mutex>

namespace mapping {

/**
 * The map as clients are shown it, 2 bits a cell in tiles that remember when they last changed, so that a client
 * fetches only those that did (socket_message.MapTilesGet). The mapping's task writes it, any task reads it.
 */
class MapTiles {
  public:
    enum class Shown : uint8_t { UNSEEN, FREE, OCCUPIED, LOW };

    static constexpr int TILE = 20; // cells along each side
    static constexpr int ACROSS = Grid::SIZE / TILE;
    static constexpr size_t TILES = ACROSS * ACROSS;
    static constexpr size_t BYTES = TILE * TILE / 4;
    static_assert(Grid::SIZE % TILE == 0 && sizeof(socket_message_MapTile::cells.bytes) == BYTES);

    void update(const OccupancyMap& map, const ObstacleLayer& low) {
        const int right = map.high().column / TILE, top = map.high().row / TILE;
        bool changed = false;
        for (int row = map.low().row / TILE; row <= top; row++) {
            for (int column = map.low().column / TILE; column <= right; column++) {
                Tile now {};
                for (int i = 0; i < TILE * TILE; i++) {
                    const Cell c {column * TILE + i % TILE, row * TILE + i / TILE};
                    now[i / 4] |= static_cast<uint8_t>(shown(map, low, c)) << (i % 4 * 2);
                }
                changed |= put(row * ACROSS + column, now);
            }
        }
        finish(changed);
    }

    void clear() {
        bool changed = false;
        for (size_t i = 0; i < TILES; i++) changed |= put(i, {});
        finish(changed);
    }

    uint32_t version() const {
        std::lock_guard<std::mutex> lock(_mutex);
        return _version;
    }

    void get(uint32_t since, uint32_t from, socket_message_MapTiles& out) const {
        std::lock_guard<std::mutex> lock(_mutex);
        out.version = _version;
        out.tiles_count = 0;
        out.next = 0;
        for (size_t i = from; i < TILES; i++) {
            if (_changed[i] <= since) continue;
            if (out.tiles_count == std::size(out.tiles)) {
                out.next = i;
                return;
            }
            socket_message_MapTile& tile = out.tiles[out.tiles_count++];
            tile.index = i;
            tile.cells.size = BYTES;
            std::copy(_tiles[i].begin(), _tiles[i].end(), tile.cells.bytes);
        }
    }

  private:
    using Tile = std::array<uint8_t, BYTES>;

    static Shown shown(const OccupancyMap& map, const ObstacleLayer& low, Cell c) {
        if (low.closed(c)) return Shown::LOW;
        return map.occupied(c) ? Shown::OCCUPIED : map.free(c) ? Shown::FREE : Shown::UNSEEN;
    }

    // A tile read before finish() carries the version to come, so its reader fetches it once more and misses nothing.
    bool put(size_t index, const Tile& now) {
        if (_tiles[index] == now) return false;
        std::lock_guard<std::mutex> lock(_mutex);
        _tiles[index] = now;
        _changed[index] = _version + 1;
        return true;
    }

    void finish(bool changed) {
        std::lock_guard<std::mutex> lock(_mutex);
        _version += changed;
    }

    mutable std::mutex _mutex;
    std::array<Tile, TILES> _tiles {};
    std::array<uint32_t, TILES> _changed {};
    uint32_t _version = 0;
};

} // namespace mapping
