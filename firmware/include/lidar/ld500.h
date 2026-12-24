#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

// The LD500's one-way stream, that of the LDROBOT family (LD06, LD19, STL-19P): 47-byte packets of 12 points at 230400
// baud, 8N1, little-endian. simulation/lidar_slam.py reads the same stream from a COM port.
namespace ld500 {

inline constexpr int BAUD = 230400;
inline constexpr size_t PACKET_SIZE = 47;
inline constexpr size_t POINTS = 12;
inline constexpr uint8_t HEADER = 0x54;
inline constexpr uint8_t VERSION_AND_LENGTH = 0x2C;
inline constexpr uint16_t TIMESTAMP_PERIOD_MS = 30000; // the lidar's millisecond count starts again at this

// CRC-8, polynomial 0x4D, start 0, neither reflected nor inverted.
inline constexpr std::array<uint8_t, 256> CRC_TABLE = [] {
    std::array<uint8_t, 256> table {};
    for (int value = 0; value < 256; value++) {
        uint8_t crc = value;
        for (int bit = 0; bit < 8; bit++) crc = (crc << 1) ^ (crc & 0x80 ? 0x4D : 0);
        table[value] = crc;
    }
    return table;
}();

constexpr uint8_t crc8(const uint8_t *data, size_t length) {
    uint8_t crc = 0;
    for (size_t i = 0; i < length; i++) crc = CRC_TABLE[crc ^ data[i]];
    return crc;
}

struct Packet {
    uint16_t startAngle; // of the first point, in 0.01 deg, clockwise seen from above from the lidar's own zero
    uint16_t endAngle;   // of the last point; the points between are evenly spaced
    uint16_t timestampMs;
    uint16_t distanceMm[POINTS]; // 0 for no return
    uint8_t intensity[POINTS];
};

/**
 * The lidar's angle in the body frame of docs/conventions.md: counter-clockwise seen from above, zero along +X, the
 * robot's right. `mounting` is the body angle that the lidar's zero points to. All in 0.01 deg.
 */
constexpr uint16_t bodyAngle(uint16_t lidarAngle, uint16_t mounting) {
    return (mounting + 36000u - lidarAngle % 36000u) % 36000u;
}

/** Finds the packets in the byte stream, whatever pieces it arrives in, and drops those whose checksum fails. */
class Parser {
  public:
    template <typename OnPacket>
    void feed(const uint8_t *data, size_t length, OnPacket onPacket) {
        for (size_t i = 0; i < length; i++) {
            _buffer[_count++] = data[i];
            skipToHeader(0);
            if (_count < PACKET_SIZE) continue;
            if (crc8(_buffer, PACKET_SIZE - 1) == _buffer[PACKET_SIZE - 1]) {
                onPacket(parse());
                _count = 0;
            } else {
                _badPackets++;
                skipToHeader(1); // the next packet may begin inside this one
            }
        }
    }

    void reset() { _count = 0; }

    // Packets whose checksum failed since boot.
    uint32_t badPackets() const { return _badPackets; }

  private:
    void skipToHeader(size_t from) {
        while (from < _count && !headerAt(from)) from++;
        std::copy(_buffer + from, _buffer + _count, _buffer);
        _count -= from;
    }

    // Also true for a header cut off by the end of the buffer.
    bool headerAt(size_t at) const {
        return _buffer[at] == HEADER && (at + 1 == _count || _buffer[at + 1] == VERSION_AND_LENGTH);
    }

    uint16_t word(size_t at) const { return _buffer[at] | _buffer[at + 1] << 8; }

    Packet parse() const {
        Packet packet;
        packet.startAngle = word(4);
        for (size_t i = 0; i < POINTS; i++) {
            packet.distanceMm[i] = word(6 + 3 * i);
            packet.intensity[i] = _buffer[8 + 3 * i];
        }
        packet.endAngle = word(42);
        packet.timestampMs = word(44);
        return packet;
    }

    uint8_t _buffer[PACKET_SIZE];
    size_t _count = 0;
    uint32_t _badPackets = 0;
};

} // namespace ld500
