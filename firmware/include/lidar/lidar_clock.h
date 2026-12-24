#pragma once

#include <lidar/ld500.h>
#include <algorithm>
#include <cstdint>

/**
 * When a packet's last byte arrived, by the robot's clock. The UART hands its bytes on in blocks, and a task held up by
 * a send reads many packets at once, so a packet is often read later than it came, never earlier: the least delay seen
 * between the lidar's own time stamp and the reading sets the lidar's clock against the robot's.
 */
class LidarClock {
  public:
    // The two clocks run apart by less than this; the least delay seen is let grow by it.
    static constexpr int64_t DRIFT_US_PER_S = 200;
    // Farther from the reading than this, the lidar's clock was started again.
    static constexpr int64_t MOST_LATE_US = 200000;

    int64_t arrivedUs(uint16_t timestampMs, int64_t readUs) {
        const int64_t elapsedUs =
            1000 * ((timestampMs + ld500::TIMESTAMP_PERIOD_MS - _lastMs) % ld500::TIMESTAMP_PERIOD_MS);
        _lastMs = timestampMs;
        _arrivedUs = std::min(_arrivedUs + elapsedUs + elapsedUs * DRIFT_US_PER_S / 1000000, readUs);
        if (!_known || readUs - _arrivedUs > MOST_LATE_US) _arrivedUs = readUs;
        _known = true;
        return _arrivedUs;
    }

    void reset() { _known = false; }

  private:
    bool _known = false;
    uint16_t _lastMs = 0;
    int64_t _arrivedUs = 0;
};
