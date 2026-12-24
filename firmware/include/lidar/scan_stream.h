#pragma once

#include <cstdint>

#include <lidar/ld500.h>
#include <lidar/lidar_clock.h>
#include <lidar/scan_assembler.h>

/**
 * The lidar's port to scans and packets, only while someone listens: with nobody listening the port is closed, so a
 * robot without a lidar, or one nobody asks, spends neither the UART's buffer nor its interrupts. `Port` is the UART
 * (lidar_service.h) or a test's.
 */
template <typename Port>
class ScanStream {
  public:
    ScanStream(Port &port, uint16_t mounting) : _port(port), _assembler(mounting) {}

    // Reads what arrived within the port's timeout, hands on each packet with the time its last byte arrived, and emits
    // the scans it completes. False when the port did not open.
    template <typename Emit, typename OnPacket>
    bool step(bool listening, Emit emit, OnPacket onPacket) {
        if (!listening) {
            if (_open) _port.close();
            _open = false;
            return true;
        }
        if (!_open) {
            if (!_port.open()) return false;
            _open = true;
            _parser.reset();
            _assembler.reset();
            _clock.reset();
        }
        uint8_t bytes[128];
        const size_t length = _port.read(bytes, sizeof(bytes));
        const uint64_t nowUs = _port.nowUs();
        _parser.feed(bytes, length, [&](const ld500::Packet &packet) {
            onPacket(packet, _clock.arrivedUs(packet.timestampMs, nowUs));
            _assembler.add(packet, nowUs, _parser.badPackets(), emit);
        });
        return true;
    }

  private:
    Port &_port;
    bool _open = false;
    ld500::Parser _parser;
    ScanAssembler _assembler;
    LidarClock _clock;
};
