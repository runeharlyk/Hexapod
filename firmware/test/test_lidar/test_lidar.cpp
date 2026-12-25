// Host tests of the lidar: the LD500's packets out of a byte stream, the scans made of them, and the scans being made
// only while someone listens. The streams and the frames expected of them are platform_shared/lidar_vectors.json's,
// which simulation/tests/test_lidar.py reads with the receiver's code.

#include <unity.h>

#include <pb_encode.h>
#include <algorithm>
#include <cstring>
#include <fstream>
#include <functional>
#include <iterator>
#include <sstream>
#include <string>
#include <vector>
#include <communication/proto_helpers.h>
#include <lidar/scan_stream.h>

namespace {

using Bytes = std::vector<uint8_t>;

struct Vector {
    std::string name;
    uint16_t mounting;
    Bytes stream;
    std::vector<std::string> scans;
};

std::string quoted(const std::string &json, size_t &at) {
    const size_t open = json.find('"', at);
    const size_t close = json.find('"', open + 1);
    at = close + 1;
    return json.substr(open + 1, close - open - 1);
}

int number(const std::string &json, const char *key, size_t &at) {
    at = json.find(key, at) + std::strlen(key);
    return std::stoi(json.substr(at));
}

Bytes fromHex(const std::string &hex) {
    Bytes bytes;
    for (size_t i = 0; i + 1 < hex.size(); i += 2) bytes.push_back(std::stoi(hex.substr(i, 2), nullptr, 16));
    return bytes;
}

std::string readFile() {
    std::ifstream file("platform_shared/lidar_vectors.json");
    std::stringstream text;
    text << file.rdbuf();
    return text.str();
}

// The file lists each vector's name, mounting, stream and scans in this order, with no escapes in the values.
std::vector<Vector> readVectors() {
    const std::string json = readFile();
    std::vector<Vector> vectors;
    for (size_t at = json.find("\"vectors\""); (at = json.find("\"name\":", at)) != std::string::npos;) {
        Vector v;
        at += 7;
        v.name = quoted(json, at);
        v.mounting = number(json, "\"mounting\":", at);
        at = json.find("\"stream\":", at) + 9;
        v.stream = fromHex(quoted(json, at));
        at = json.find('[', at);
        const size_t end = json.find(']', at);
        while (json.find('"', at) < end) v.scans.push_back(quoted(json, at));
        vectors.push_back(v);
    }
    return vectors;
}

const std::vector<Vector> &vectors() {
    static const std::vector<Vector> read = readVectors();
    return read;
}

std::string encoded(const socket_message_LidarScan &scan) {
    static socket_message_Message msg;
    msg = socket_message_Message_init_zero;
    msg.which_message = socket_message_Message_lidar_scan_tag;
    msg.message.lidar_scan = scan;
    static uint8_t buffer[PROTO_BUFFER_SIZE];
    pb_ostream_t stream = pb_ostream_from_buffer(buffer, sizeof(buffer));
    TEST_ASSERT_TRUE(pb_encode(&stream, socket_message_Message_fields, &msg));
    std::string hex;
    char digits[3];
    for (size_t i = 0; i < stream.bytes_written; i++) {
        snprintf(digits, sizeof(digits), "%02x", buffer[i]);
        hex += digits;
    }
    return hex;
}

// A UART that has `stream` waiting and hands out at most `chunk` bytes a read, once opened.
struct FakePort {
    Bytes stream;
    size_t chunk = 128;
    size_t at = 0;
    bool isOpen = false;
    int opens = 0;
    bool refuses = false;

    bool open() {
        opens++;
        return isOpen = !refuses;
    }
    void close() { isOpen = false; }
    size_t read(uint8_t *bytes, size_t capacity) {
        TEST_ASSERT_TRUE(isOpen);
        const size_t length = std::min({chunk, capacity, stream.size() - at});
        std::copy_n(stream.begin() + at, length, bytes);
        at += length;
        return length;
    }
    uint64_t nowUs() const { return 5000000; }
};

// With no taker of the packets.
template <typename Emit>
bool step(ScanStream<FakePort> &stream, bool listening, Emit emit) {
    return stream.step(listening, emit, [](const ld500::Packet &, int64_t) {});
}

std::vector<std::string> scansOf(const Vector &vector, size_t chunk) {
    FakePort port;
    port.stream = vector.stream;
    port.chunk = chunk;
    ScanStream<FakePort> stream(port, vector.mounting);
    std::vector<std::string> scans;
    while (port.at < port.stream.size())
        TEST_ASSERT_TRUE(
            step(stream, true, [&](const socket_message_LidarScan &scan) { scans.push_back(encoded(scan)); }));
    return scans;
}

const Vector &oneScanARevolution() { return vectors().at(0); }

} // namespace

void setUp() {}
void tearDown() {}

void test_every_vector_gives_its_frames_in_any_chunking() {
    TEST_ASSERT_EQUAL(6, vectors().size());
    for (const Vector &vector : vectors()) {
        TEST_ASSERT_FALSE_MESSAGE(vector.scans.empty(), vector.name.c_str());
        // A chunk of one byte splits every packet at every offset; 47 and 48 hold and break the packet's alignment.
        for (const size_t chunk : {1, 2, 46, 47, 48, 128}) {
            const std::vector<std::string> scans = scansOf(vector, chunk);
            TEST_ASSERT_EQUAL_MESSAGE(vector.scans.size(), scans.size(), vector.name.c_str());
            for (size_t i = 0; i < scans.size(); i++)
                TEST_ASSERT_EQUAL_STRING_MESSAGE(vector.scans[i].c_str(), scans[i].c_str(), vector.name.c_str());
        }
    }
}

// Where a box at the lidar's angle stands about the robot, stated by hand in the file: a mirrored or turned scan fails.
void test_the_lidars_angles_become_the_bodys() {
    const std::string json = readFile();
    const size_t end = json.find("\"vectors\"");
    int rows = 0;
    for (size_t at = json.find("\"directions\""); (at = json.find("\"side\":", at)) < end; rows++) {
        at += 7;
        const std::string side = quoted(json, at);
        const int mounting = number(json, "\"mounting\":", at);
        const int lidar = number(json, "\"lidar\":", at);
        const int body = number(json, "\"body\":", at);
        TEST_ASSERT_EQUAL_MESSAGE(body, ld500::bodyAngle(lidar, mounting), side.c_str());
    }
    TEST_ASSERT_EQUAL(7, rows);
}

// The stored streams carry the checksums of lidar_slam.py's table, which the real lidar's stream passed.
void test_the_checksum_matches_the_table_the_real_lidar_passed() {
    const Bytes &stream = oneScanARevolution().stream;
    for (size_t at = 0; at + ld500::PACKET_SIZE <= stream.size(); at += ld500::PACKET_SIZE)
        TEST_ASSERT_EQUAL_HEX8(stream[at + 46], ld500::crc8(&stream[at], 46));
}

// Any one damaged byte loses its own packet alone: the packets on both sides are read.
void test_one_damaged_byte_loses_one_packet() {
    const Bytes &stream = oneScanARevolution().stream;
    for (size_t damaged = 0; damaged < ld500::PACKET_SIZE; damaged++) {
        Bytes three(stream.begin(), stream.begin() + 3 * ld500::PACKET_SIZE);
        three[ld500::PACKET_SIZE + damaged] ^= 0x01;
        ld500::Parser parser;
        std::vector<uint16_t> starts;
        parser.feed(three.data(), three.size(),
                    [&](const ld500::Packet &packet) { starts.push_back(packet.startAngle); });
        TEST_ASSERT_EQUAL(2, starts.size());
        TEST_ASSERT_EQUAL_UINT16(40, starts[0]);
        TEST_ASSERT_EQUAL_UINT16(1840, starts[1]);
    }
}

// A header's two bytes inside a damaged packet's points are tried and given up without losing the next packet.
void test_a_false_header_in_a_damaged_packet_loses_nothing_after_it() {
    const Bytes &stream = oneScanARevolution().stream;
    Bytes two(stream.begin(), stream.begin() + 2 * ld500::PACKET_SIZE);
    two[20] = ld500::HEADER;
    two[21] = ld500::VERSION_AND_LENGTH;
    ld500::Parser parser;
    std::vector<uint16_t> starts;
    parser.feed(two.data(), two.size(), [&](const ld500::Packet &packet) { starts.push_back(packet.startAngle); });
    TEST_ASSERT_EQUAL(1, starts.size());
    TEST_ASSERT_EQUAL_UINT16(940, starts[0]);
}

void test_without_a_listener_the_port_stays_closed_and_nothing_is_sent() {
    FakePort port;
    port.stream = oneScanARevolution().stream;
    ScanStream<FakePort> stream(port, 0);
    for (int i = 0; i < 100; i++)
        TEST_ASSERT_TRUE(
            step(stream, false, [](const socket_message_LidarScan &) { TEST_FAIL_MESSAGE("sent a scan"); }));
    TEST_ASSERT_EQUAL(0, port.opens);
}

// The listener is away for 15 packets of a revolution, too short a time for the gap in the lidar's clock to tell: the
// two pieces must not go out as one scan. The next whole revolution does.
void test_a_new_listener_starts_with_a_whole_revolution() {
    const Bytes &stream = oneScanARevolution().stream; // three revolutions of 40 packets
    FakePort port;
    ScanStream<FakePort> scans(port, 0);
    std::vector<uint32_t> sent;
    const auto listenTo = [&](size_t firstPacket, size_t endPacket) {
        port.stream.assign(stream.begin() + firstPacket * ld500::PACKET_SIZE,
                           stream.begin() + endPacket * ld500::PACKET_SIZE);
        port.at = 0;
        while (port.at < port.stream.size())
            step(scans, true,
                 [&](const socket_message_LidarScan &scan) { sent.push_back(scan.packet_angles_count / 2); });
    };
    listenTo(0, 60);
    step(scans, false, [](const socket_message_LidarScan &) { TEST_FAIL_MESSAGE("sent a scan"); });
    TEST_ASSERT_FALSE(port.isOpen);
    listenTo(75, 120);
    TEST_ASSERT_EQUAL(2, port.opens);
    TEST_ASSERT_EQUAL(0, sent.size());
    listenTo(0, 120);
    TEST_ASSERT_EQUAL(1, sent.size());
    TEST_ASSERT_EQUAL_UINT32(40, sent[0]);
}

// The half packet a listener left behind must not meet the next one's bytes and count as damaged.
void test_a_listener_leaving_within_a_packet_damages_none() {
    const Bytes &stream = oneScanARevolution().stream;
    FakePort port;
    ScanStream<FakePort> scans(port, 0);
    std::vector<uint32_t> bad;
    const auto listen = [&] {
        port.at = 0;
        while (port.at < port.stream.size())
            step(scans, true, [&](const socket_message_LidarScan &scan) { bad.push_back(scan.bad_packets); });
    };
    port.stream.assign(stream.begin(), stream.begin() + ld500::PACKET_SIZE / 2);
    listen();
    step(scans, false, [](const socket_message_LidarScan &) {});
    port.stream = stream;
    listen();
    TEST_ASSERT_EQUAL(1, bad.size());
    TEST_ASSERT_EQUAL_UINT32(0, bad[0]);
}

void test_a_port_that_does_not_open_is_reported_and_tried_again() {
    FakePort port;
    port.refuses = true;
    ScanStream<FakePort> stream(port, 0);
    const auto ignore = [](const socket_message_LidarScan &) {};
    TEST_ASSERT_FALSE(step(stream, true, ignore));
    port.refuses = false;
    TEST_ASSERT_TRUE(step(stream, true, ignore));
}

// Read 6 ms late and in clumps, or half a second late after a send, a packet still counts as come when it came; a lidar
// switched off and on is followed anew.
void test_a_packets_arrival_does_not_hang_on_when_it_is_read() {
    LidarClock clock;
    int64_t worst = 0;
    for (int i = 0; i < 40000; i++) { // 96 s, over three turns of the lidar's own clock
        const int64_t came = 7000000 + i * 2400LL;
        const int64_t read = came + (i % 417 < 60 ? (60 - i % 417) * 2400 : (4 - i % 5) * 1200);
        const int64_t lidarMs = (came + came / 10000) / 1000; // it runs 100 ppm fast
        const int64_t said = clock.arrivedUs(lidarMs % ld500::TIMESTAMP_PERIOD_MS, read);
        TEST_ASSERT_LESS_OR_EQUAL_INT64(read, said);
        if (i > 100) worst = std::max<int64_t>(worst, std::llabs(said - came));
    }
    TEST_ASSERT_LESS_THAN_INT64(1700, worst);
    TEST_ASSERT_EQUAL_INT64(900000000, clock.arrivedUs(17, 900000000));
    TEST_ASSERT_EQUAL_INT64(900002000, clock.arrivedUs(19, 900004000));
}

// The largest scan the assembler makes goes out of the adapters' static encode buffer, not a heap one that can fail.
void test_the_largest_scan_fits_the_encode_buffer() {
    static socket_message_Message msg = socket_message_Message_init_zero;
    msg.which_message = socket_message_Message_lidar_scan_tag;
    socket_message_LidarScan &scan = msg.message.lidar_scan;
    scan.seq = scan.duration_ms = scan.bad_packets = UINT32_MAX;
    scan.t_us = UINT64_MAX >> 1;
    scan.continued = true;
    for (uint16_t &angle : scan.packet_angles) angle = 35999;
    for (uint16_t &distance : scan.distances) distance = ScanAssembler::MAX_DISTANCE_MM;
    scan.packet_angles_count = std::size(scan.packet_angles);
    scan.distances_count = std::size(scan.distances);
    scan.intensities.size = sizeof(scan.intensities.bytes);
    size_t size = 0;
    TEST_ASSERT_TRUE(pb_get_encoded_size(&size, socket_message_Message_fields, &msg));
    TEST_ASSERT_LESS_OR_EQUAL(PROTO_BUFFER_SIZE, size);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_every_vector_gives_its_frames_in_any_chunking);
    RUN_TEST(test_the_lidars_angles_become_the_bodys);
    RUN_TEST(test_the_checksum_matches_the_table_the_real_lidar_passed);
    RUN_TEST(test_one_damaged_byte_loses_one_packet);
    RUN_TEST(test_a_false_header_in_a_damaged_packet_loses_nothing_after_it);
    RUN_TEST(test_without_a_listener_the_port_stays_closed_and_nothing_is_sent);
    RUN_TEST(test_a_new_listener_starts_with_a_whole_revolution);
    RUN_TEST(test_a_listener_leaving_within_a_packet_damages_none);
    RUN_TEST(test_a_port_that_does_not_open_is_reported_and_tried_again);
    RUN_TEST(test_a_packets_arrival_does_not_hang_on_when_it_is_read);
    RUN_TEST(test_the_largest_scan_fits_the_encode_buffer);
    return UNITY_END();
}
