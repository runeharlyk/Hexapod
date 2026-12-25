// The VL53L5CX driver (ground/vl53l5cx.h) with ST's own code beneath it, on a stand-in for the sensor that answers as
// that code expects: the program arrives whole though it goes in pieces, the sensor is set to the looks the mapping
// wants, a frame comes out zone by zone, and a sensor that falls silent at any moment is given up soon.

#include <unity.h>
#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <map>
#include <vector>

// The native env compiles only the test directory, so ST's sources are pulled in here.
extern "C" {
#include "../../vendor/vl53l5cx/platform.c"
#include "../../vendor/vl53l5cx/vl53l5cx_api.c"
}
#include <ground/look_stream.h>

namespace {

/** Registers in pages, and the block of commands in page 2 by which the driver reads and writes the settings. */
struct FakeSensor {
    int64_t waitedMs = 0;
    uint32_t transfers = 0, longest = 0, together = 0, mostTogether = 0; // bytes with no wait between them
    uint32_t dieAfter = UINT32_MAX;                                      // transfers
    std::vector<uint8_t> program;
    std::map<uint16_t, std::vector<uint8_t>> settings; // by ST's index, in its order of bytes
    std::vector<uint8_t> frame;

    bool write(uint16_t reg, const uint8_t *data, uint32_t size) {
        if (!alive(size)) return false;
        if (reg == 0x7fff) {
            _page = data[0];
        } else if (_page >= 9) {
            TEST_ASSERT_EQUAL((_page - 9) * 0x8000 + reg, program.size());
            program.insert(program.end(), data, data + size);
        } else if (_page == 2 && reg >= 0x2c04) {
            std::copy(data, data + size, &_commands[reg - 0x2c04]);
            if (reg + size == VL53L5CX_UI_CMD_END + 1) command();
        }
        return true;
    }

    bool read(uint16_t reg, uint8_t *data, uint32_t size) {
        if (!alive(size)) return false;
        const auto from = [&](const std::vector<uint8_t> &bytes, size_t at) {
            for (uint32_t i = 0; i < size; i++) data[i] = at + i < bytes.size() ? bytes[at + i] : 0;
        };
        if (_page == 0)
            data[0] = reg == 0 ? 0xf0 : reg == 1 ? 0x02 : 0x01; // its id and revision; booted
        else if (_page == 1)
            data[0] = 0x10; // its memory can be written
        else if (reg == VL53L5CX_UI_CMD_STATUS)
            from({2, 3, 0, 0}, 0);
        else if (reg >= VL53L5CX_UI_CMD_START)
            from(_answer, reg - VL53L5CX_UI_CMD_START);
        else
            from(frame, reg);
        return true;
    }

    void wait(uint32_t ms) {
        waitedMs += ms;
        together = 0;
    }

  private:
    bool alive(uint32_t size) {
        longest = std::max(longest, size);
        if (size > 4) mostTogether = std::max(mostTogether, together += size);
        return ++transfers <= dieAfter;
    }

    // A block ends with its footer, whose fifth byte says what it is: 5 a write, with its size, and else a read.
    void command() {
        const uint8_t *end = &_commands[VL53L5CX_UI_CMD_END + 1 - 0x2c04];
        if (end[-4] == 5) {
            const size_t size = end[-2] << 8 | end[-1];
            const uint8_t *header = end - size - 4;
            settings[header[0] << 8 | header[1]].assign(header + 4, end - 8);
        } else if (end[-4] == 0 && end[-3] == 2) {
            const uint8_t *header = end - 12;
            const size_t size = header[2] << 4 | header[3] >> 4;
            _answer.assign(size + 12, 0);
            // The place the driver looks up the size of a frame is not the one it wrote it to.
            const uint16_t index = header[0] << 8 | header[1];
            std::vector<uint8_t> value = settings[index];
            if (index == 0x5440) value = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, settings[0xd968][2], settings[0xd968][3]};
            value.resize(size);
            std::copy(value.begin(), value.end(), _answer.begin() + 4);
        }
    }

    int _page = 2;
    std::array<uint8_t, 0x400> _commands {};
    std::vector<uint8_t> _answer;
};

uint8_t setting(FakeSensor &sensor, uint16_t index, int byte) { return sensor.settings[index].at(byte ^ 3); }

/** A frame of the results the driver has asked for, with 100 + zone mm in each zone and nothing in the last. */
std::vector<uint8_t> frameOf(FakeSensor &sensor, uint8_t number) {
    const auto put = [](std::vector<uint8_t> &out, uint32_t word) {
        for (int shift = 24; shift >= 0; shift -= 8) out.push_back(word >> shift);
    };
    const auto wordOf = [&](const std::vector<uint8_t> &in, size_t i) {
        return uint32_t(in[4 * i]) << 24 | in[4 * i + 1] << 16 | in[4 * i + 2] << 8 | in[4 * i + 3];
    };
    std::vector<uint8_t> out = {number, 5, 5, 0x10, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    const std::vector<uint8_t> &list = sensor.settings[0xd980], &enabled = sensor.settings[0xd970];
    for (size_t i = 1; i < list.size() / 4; i++) {
        if (!(wordOf(enabled, 0) >> i & 1)) continue;
        const uint32_t header = wordOf(list, i);
        const uint32_t type = header & 15, count = header >> 4 & 0xfff;
        put(out, header);
        std::vector<uint8_t> values;
        for (uint32_t k = 0; k < (type ? type * count : count); k++) {
            const uint32_t zone = type == 2 ? k / 2 : k;
            uint8_t value = 0;
            if (header >> 16 == VL53L5CX_DISTANCE_IDX) value = uint16_t(4 * (100 + zone)) >> 8 * (k % 2);
            if (header >> 16 == VL53L5CX_NB_TARGET_DETECTED_IDX) value = zone != 63;
            if (header >> 16 == VL53L5CX_TARGET_STATUS_IDX) value = zone % 2 ? 9 : 5;
            values.push_back(value);
        }
        for (size_t k = 0; k < values.size(); k++) out.push_back(values[k ^ 3]);
    }
    put(out, 0);
    put(out, 0);
    return out;
}

/** A sensor by its behaviour alone, and a clock that each poll and each rest moves on. */
struct FakeChip {
    using Reading = Vl53l5cx<FakeSensor>::Reading;
    static constexpr int64_t PERIOD_US = 66667;

    bool answers = true, silent = false, broken = false;
    int starts = 0, stops = 0;
    int64_t nowUs = 5000000, readyUs = 0;

    bool start() {
        starts++;
        nowUs += 2500000;
        readyUs = nowUs + PERIOD_US;
        return answers;
    }
    void stop() { stops++; }
    Reading poll(mapping::GroundLook &) {
        if (broken) return Reading::BUS_ERROR;
        if (silent || nowUs < readyUs) return Reading::NOTHING;
        readyUs += PERIOD_US;
        return Reading::LOOK;
    }
};

struct Watcher {
    FakeChip chip;
    std::function<int64_t()> clock = [this] { return chip.nowUs; };
    LookStream<FakeChip, std::function<int64_t()>> stream {chip, clock};
    std::vector<int64_t> looks;

    void run(float seconds, bool wanted = true) {
        for (const int64_t end = chip.nowUs + int64_t(seconds * 1e6f); chip.nowUs < end;)
            chip.nowUs += 1000 * stream.step(wanted, [&](const mapping::GroundLook &l) { looks.push_back(l.timeUs); });
    }
};

} // namespace

void setUp() {}
void tearDown() {}

void test_a_start_loads_the_program_whole_and_sets_the_sensor_up() {
    FakeSensor sensor;
    Vl53l5cx<FakeSensor> driver(sensor);
    TEST_ASSERT_TRUE(driver.start());
    TEST_ASSERT_EQUAL(sizeof(VL53L5CX_FIRMWARE), sensor.program.size());
    TEST_ASSERT_EQUAL_MEMORY(VL53L5CX_FIRMWARE, sensor.program.data(), sensor.program.size());
    TEST_ASSERT_EQUAL(8, setting(sensor, VL53L5CX_DCI_ZONE_CONFIG, 0));
    TEST_ASSERT_EQUAL(8, setting(sensor, VL53L5CX_DCI_ZONE_CONFIG, 1));
    TEST_ASSERT_EQUAL(15, setting(sensor, VL53L5CX_DCI_FREQ_HZ, 1));
    TEST_ASSERT_EQUAL(1, setting(sensor, VL53L5CX_DCI_RANGING_MODE, 1));
}

void test_long_blocks_go_in_pieces_with_a_rest_between_them() {
    FakeSensor sensor;
    Vl53l5cx<FakeSensor> driver(sensor);
    TEST_ASSERT_TRUE(driver.start());
    TEST_ASSERT_EQUAL(256, sensor.longest);
    TEST_ASSERT_LESS_OR_EQUAL(256 + 32, sensor.mostTogether);
    TEST_ASSERT_LESS_THAN(3000, sensor.waitedMs);
}

void test_a_frame_comes_out_zone_by_zone_and_once() {
    FakeSensor sensor;
    Vl53l5cx<FakeSensor> driver(sensor);
    TEST_ASSERT_TRUE(driver.start());
    mapping::GroundLook look;
    TEST_ASSERT_EQUAL(int(Vl53l5cx<FakeSensor>::Reading::NOTHING), int(driver.poll(look)));
    sensor.frame = frameOf(sensor, 1);
    TEST_ASSERT_EQUAL(int(Vl53l5cx<FakeSensor>::Reading::LOOK), int(driver.poll(look)));
    for (int zone = 0; zone < 64; zone++) {
        TEST_ASSERT_EQUAL(100 + zone, look.depthMm[zone]);
        TEST_ASSERT_EQUAL(zone == 63 ? mapping::GroundLook::NO_TARGET : zone % 2 ? 9 : 5, look.status[zone]);
    }
    TEST_ASSERT_EQUAL(int(Vl53l5cx<FakeSensor>::Reading::NOTHING), int(driver.poll(look)));
    printf("a frame is %u bytes\n", unsigned(sensor.frame.size()));
}

void test_a_sensor_that_falls_silent_is_given_up_at_once() {
    FakeSensor whole;
    Vl53l5cx<FakeSensor> reference(whole);
    TEST_ASSERT_TRUE(reference.start());
    for (uint32_t after = 0; after < whole.transfers; after += 7) {
        FakeSensor sensor;
        sensor.dieAfter = after;
        Vl53l5cx<FakeSensor> driver(sensor);
        TEST_ASSERT_FALSE(driver.start());
        TEST_ASSERT_EQUAL(after + 1, sensor.transfers);
        TEST_ASSERT_LESS_OR_EQUAL(whole.waitedMs, sensor.waitedMs);
    }
}

void test_a_failed_poll_is_told_and_the_next_tries_again() {
    FakeSensor sensor;
    Vl53l5cx<FakeSensor> driver(sensor);
    TEST_ASSERT_TRUE(driver.start());
    sensor.frame = frameOf(sensor, 1);
    mapping::GroundLook look;
    for (const uint32_t more : {0, 1, 2}) { // before the question, before the frame, within it
        sensor.dieAfter = sensor.transfers + more;
        sensor.frame[0]++;
        TEST_ASSERT_EQUAL(int(Vl53l5cx<FakeSensor>::Reading::BUS_ERROR), int(driver.poll(look)));
    }
    sensor.dieAfter = UINT32_MAX;
    sensor.frame[0]++;
    TEST_ASSERT_EQUAL(int(Vl53l5cx<FakeSensor>::Reading::LOOK), int(driver.poll(look)));
}

void test_looks_are_timed_in_the_middle_of_their_period() {
    Watcher w;
    w.run(4);
    TEST_ASSERT_EQUAL(1, w.chip.starts);
    TEST_ASSERT_GREATER_THAN(15, w.looks.size());
    const int64_t first = 5000000 + 2500000; // its period begins as the sensor starts
    for (size_t i = 0; i < w.looks.size(); i++)
        TEST_ASSERT_INT64_WITHIN(5001, first + FakeChip::PERIOD_US * i + FakeChip::PERIOD_US / 2, w.looks[i]);
}

void test_a_sensor_that_is_not_there_is_asked_now_and_then() {
    Watcher w;
    w.chip.answers = false;
    w.run(30);
    TEST_ASSERT_TRUE(w.looks.empty());
    TEST_ASSERT_EQUAL(7, w.chip.starts); // 2.5 s for the start and 2 s to rest
}

void test_a_sensor_that_fails_or_falls_silent_is_started_again() {
    for (bool FakeChip::*fault : {&FakeChip::broken, &FakeChip::silent}) {
        Watcher w;
        w.run(4);
        w.chip.*fault = true;
        w.run(0.05f); // a transfer or two that failed do not cost the walk
        w.chip.*fault = false;
        w.run(1);
        TEST_ASSERT_EQUAL(1, w.chip.starts);
        w.chip.*fault = true;
        w.run(1.2f);
        w.chip.*fault = false;
        w.run(3);
        TEST_ASSERT_EQUAL(2, w.chip.starts);
        TEST_ASSERT_INT64_WITHIN(200000, w.chip.nowUs, w.looks.back());
    }
}

void test_a_sensor_no_longer_wanted_is_stopped_once() {
    Watcher w;
    w.run(4);
    w.run(1, false);
    TEST_ASSERT_EQUAL(1, w.chip.stops);
    const size_t before = w.looks.size();
    w.run(1, false);
    TEST_ASSERT_EQUAL(before, w.looks.size());
    w.run(4);
    TEST_ASSERT_EQUAL(2, w.chip.starts);
    TEST_ASSERT_GREATER_THAN(before, w.looks.size());
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_a_start_loads_the_program_whole_and_sets_the_sensor_up);
    RUN_TEST(test_long_blocks_go_in_pieces_with_a_rest_between_them);
    RUN_TEST(test_a_frame_comes_out_zone_by_zone_and_once);
    RUN_TEST(test_a_sensor_that_falls_silent_is_given_up_at_once);
    RUN_TEST(test_a_failed_poll_is_told_and_the_next_tries_again);
    RUN_TEST(test_looks_are_timed_in_the_middle_of_their_period);
    RUN_TEST(test_a_sensor_that_is_not_there_is_asked_now_and_then);
    RUN_TEST(test_a_sensor_that_fails_or_falls_silent_is_started_again);
    RUN_TEST(test_a_sensor_no_longer_wanted_is_stopped_once);
    return UNITY_END();
}
