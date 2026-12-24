// The map as clients fetch it (mapping/map_tiles.h), against the map it was made from.

#include <unity.h>
#include <lidar_room.h>
#include <mapping/map_tiles.h>
#include <memory>
#include <vector>

using namespace mapping;
using Shown = MapTiles::Shown;

namespace {

/** A map drawn from the furnished room, its tiles, and a client that fetches them as message.proto says. */
struct Fixture {
    lidar_room::Rig rig {lidar_room::furnished(), {.x = 0, .y = -0.05f, .z = 0.08f}, 0};
    std::unique_ptr<OccupancyMap> map = std::make_unique<OccupancyMap>();
    std::unique_ptr<ObstacleLayer> low = std::make_unique<ObstacleLayer>();
    std::unique_ptr<MapTiles> tiles = std::make_unique<MapTiles>();
    std::vector<Shown> client = std::vector<Shown>(Grid::CELLS, Shown::UNSEEN);
    uint32_t known = 0;
    std::unique_ptr<socket_message_MapTiles> reply = std::make_unique<socket_message_MapTiles>();

    Fixture() {
        map->clear();
        low->clear();
    }
    void draw(int scans) {
        for (int i = 0; i < scans; i++)
            map->write(rig.nextScan(), {}, [](const mapping::ScanPoint&) { return false; }, true);
        tiles->update(*map, *low);
    }
    /** One request of the client's; true when there is more to fetch. */
    bool ask(uint32_t& from, uint32_t& version) {
        tiles->get(known, from, *reply);
        if (from == 0) version = reply->version;
        for (size_t t = 0; t < reply->tiles_count; t++) {
            const socket_message_MapTile& tile = reply->tiles[t];
            for (int i = 0; i < MapTiles::TILE * MapTiles::TILE; i++) {
                const Cell c {int(tile.index % MapTiles::ACROSS) * MapTiles::TILE + i % MapTiles::TILE,
                              int(tile.index / MapTiles::ACROSS) * MapTiles::TILE + i / MapTiles::TILE};
                client[Grid::index(c)] = Shown(tile.cells.bytes[i / 4] >> (i % 4 * 2) & 3);
            }
        }
        from = reply->next;
        return from != 0;
    }
    int fetch() {
        uint32_t from = 0, version = 0;
        int asked = 1;
        while (ask(from, version)) asked++;
        known = version;
        return asked;
    }
    void assertClientHasTheMap() const {
        for (int row = 0; row < Grid::SIZE; row++)
            for (int column = 0; column < Grid::SIZE; column++) {
                const Cell c {column, row};
                const Shown expected = low->closed(c)     ? Shown::LOW
                                       : map->occupied(c) ? Shown::OCCUPIED
                                       : map->free(c)     ? Shown::FREE
                                                          : Shown::UNSEEN;
                TEST_ASSERT_EQUAL(int(expected), int(client[Grid::index(c)]));
            }
    }
};

} // namespace

void setUp() {}
void tearDown() {}

void test_a_client_that_fetches_the_tiles_has_the_map() {
    Fixture f;
    f.draw(5);
    f.low->bump({0.5f, 0.3f});
    f.tiles->update(*f.map, *f.low);
    TEST_ASSERT_GREATER_THAN(3, f.fetch()); // 8 x 6 m and more in pieces of 12 m2
    f.assertClientHasTheMap();
    TEST_ASSERT_EQUAL(int(Shown::LOW), int(f.client[Grid::index(Grid::cellAt({0.5f, 0.3f}))]));
    TEST_ASSERT_EQUAL(int(Shown::FREE), int(f.client[Grid::index(Grid::cellAt({1.0f, 0.0f}))]));
}

void test_only_what_changed_is_sent_again() {
    Fixture f;
    f.draw(5);
    f.fetch();
    const uint32_t version = f.tiles->version();
    f.tiles->update(*f.map, *f.low);
    TEST_ASSERT_EQUAL_UINT32(version, f.tiles->version());
    f.fetch();
    TEST_ASSERT_EQUAL(0, f.reply->tiles_count);
    f.low->bump({0.5f, 0.3f});
    f.tiles->update(*f.map, *f.low);
    f.fetch();
    TEST_ASSERT_EQUAL(1, f.reply->tiles_count);
    f.assertClientHasTheMap();
}

void test_a_change_between_two_requests_reaches_the_client() {
    Fixture f;
    f.draw(5);
    uint32_t from = 0, version = 0;
    TEST_ASSERT_TRUE(f.ask(from, version));
    f.low->bump({-3.9f, -2.9f}); // in a tile sent already
    f.tiles->update(*f.map, *f.low);
    while (f.ask(from, version)) {
    }
    f.known = version;
    f.fetch();
    f.assertClientHasTheMap();
}

void test_a_cleared_map_is_cleared_at_the_client() {
    Fixture f;
    f.draw(5);
    f.fetch();
    f.map->clear();
    f.tiles->clear();
    f.fetch();
    f.assertClientHasTheMap();
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_a_client_that_fetches_the_tiles_has_the_map);
    RUN_TEST(test_only_what_changed_is_sent_again);
    RUN_TEST(test_a_change_between_two_requests_reaches_the_client);
    RUN_TEST(test_a_cleared_map_is_cleared_at_the_client);
    return UNITY_END();
}
