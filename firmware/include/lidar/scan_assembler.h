#pragma once

#include <algorithm>
#include <cstdint>
#include <iterator>

#include <lidar/ld500.h>
#include <platform_shared/message.pb.h>

/**
 * Gathers packets into scans of one revolution, each made of whole packets: a scan begins with the packet whose last
 * point is the first past the lidar's own zero. Its angles leave in the body frame (ld500::bodyAngle). A revolution
 * slower than the message holds goes out in parts, all but the last marked `continued`. The revolution under way at the
 * start, or when packets went missing for so long that the angles no longer tell which revolution they belong to, is
 * dropped.
 */
class ScanAssembler {
  public:
    static constexpr size_t MAX_PACKETS = std::size(decltype(socket_message_LidarScan::packet_angles) {}) / 2;
    static_assert(std::size(decltype(socket_message_LidarScan::distances) {}) == MAX_PACKETS * ld500::POINTS);
    static_assert(sizeof(socket_message_LidarScan::intensities.bytes) == MAX_PACKETS * ld500::POINTS);

    // Half a revolution at 10 Hz.
    static constexpr uint32_t MAX_GAP_MS = 50;
    // The largest a varint of two bytes holds, some 4 m past the lidar's range: farther reads as no return, which
    // keeps the largest scan within the encode buffer (test/test_lidar).
    static constexpr uint16_t MAX_DISTANCE_MM = 16383;

    // `mounting` is ld500::bodyAngle's.
    explicit ScanAssembler(uint16_t mounting) : _mounting(mounting) {}

    template <typename Emit>
    void add(const ld500::Packet &packet, uint64_t nowUs, uint32_t badPackets, Emit emit) {
        if (_started && elapsedMs(_lastMs, packet.timestampMs) > MAX_GAP_MS) reset();
        const bool newRevolution = _started && packet.endAngle < _lastEnd;
        if (newRevolution && _wholeRevolution) finish(false, badPackets, emit);
        if (packets() == MAX_PACKETS) finish(true, badPackets, emit);
        _wholeRevolution |= newRevolution;
        _started = true;
        _lastEnd = packet.endAngle;
        _lastMs = packet.timestampMs;
        if (_wholeRevolution) append(packet, nowUs);
    }

    void reset() {
        _started = _wholeRevolution = false;
        clear();
    }

  private:
    static uint32_t elapsedMs(uint16_t from, uint16_t to) {
        return (to + ld500::TIMESTAMP_PERIOD_MS - from) % ld500::TIMESTAMP_PERIOD_MS;
    }

    size_t packets() const { return _scan.packet_angles_count / 2; }

    void append(const ld500::Packet &packet, uint64_t nowUs) {
        if (packets() == 0) _firstMs = packet.timestampMs;
        _scan.t_us = nowUs;
        _scan.duration_ms = elapsedMs(_firstMs, packet.timestampMs);
        _scan.packet_angles[_scan.packet_angles_count++] = ld500::bodyAngle(packet.startAngle, _mounting);
        _scan.packet_angles[_scan.packet_angles_count++] = ld500::bodyAngle(packet.endAngle, _mounting);
        for (const uint16_t distance : packet.distanceMm)
            _scan.distances[_scan.distances_count++] = distance > MAX_DISTANCE_MM ? 0 : distance;
        std::copy(std::begin(packet.intensity), std::end(packet.intensity),
                  _scan.intensities.bytes + _scan.intensities.size);
        _scan.intensities.size += ld500::POINTS;
    }

    template <typename Emit>
    void finish(bool continued, uint32_t badPackets, Emit emit) {
        _scan.seq = ++_seq;
        _scan.continued = continued;
        _scan.bad_packets = badPackets;
        emit(static_cast<const socket_message_LidarScan &>(_scan));
        clear();
    }

    void clear() { _scan.packet_angles_count = _scan.distances_count = _scan.intensities.size = 0; }

    const uint16_t _mounting;
    socket_message_LidarScan _scan = socket_message_LidarScan_init_zero;
    uint32_t _seq = 0;
    bool _started = false;
    bool _wholeRevolution = false; // the scan being gathered began at the lidar's zero
    uint16_t _lastEnd = 0;
    uint16_t _lastMs = 0;
    uint16_t _firstMs = 0;
};
