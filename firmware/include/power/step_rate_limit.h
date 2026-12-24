#pragma once

#include <algorithm>
#include <optional>

/** What the current sensors showed of the servos since the last look (sensor_watch.h). */
struct ServoLoad {
    int highestMa; // of all servos together, of the moments read
    bool legLasts; // a leg is on its way to the limit that switches the servos off
};

/**
 * How fast a gait of the new robot may step, as a share of its own step rate, so that its currents stay under what the
 * overload alarm cuts at. The rate is what most of the current goes into, a shorter stroke saves little
 * (docs/firmware.md). The alarm waits 1.2 ms and a peak is over in 20, too soon to answer, so a gait comes from below:
 * it starts at LEAST and rises by what the last half cycle, one tripod's swing, left under LIMIT_MA.
 */
class StepRateLimit {
  public:
    static constexpr float LEAST = 0.4f;
    static constexpr int LIMIT_MA = 17000;

    float share() const { return _share; }

    // Every tick the gait steps, `halfCycles` of it since the last.
    void stepped(std::optional<ServoLoad> load, float halfCycles, float dt) {
        _sinceDrop += dt;
        if (load) {
            _highestMa = std::max(_highestMa.value_or(0), load->highestMa);
            if (load->highestMa > LIMIT_MA || load->legLasts) return drop();
        }
        _halfCycles += halfCycles;
        if (_halfCycles < 1.0f) return;
        // Without a reading nobody knows whether there is room.
        if (_highestMa && _sinceDrop >= HOLD_S)
            _share = std::min(1.0f, _share + RISE_PER_A * (LIMIT_MA - *_highestMa) / 1000.0f);
        startOver();
    }

  private:
    static constexpr float RISE_PER_A = 0.02f;
    static constexpr float DROP = 0.15f;
    // A lower rate takes the gait's ramp to arrive, and peaks until then are no reason for another drop.
    static constexpr float ARRIVES_S = 0.3f;
    // The gait that passed the limit would pass it again at once.
    static constexpr float HOLD_S = 20.0f;

    void drop() {
        startOver();
        if (_sinceDrop < ARRIVES_S) return;
        _share = std::max(LEAST, _share - DROP);
        _sinceDrop = 0;
    }
    void startOver() {
        _halfCycles = 0;
        _highestMa.reset();
    }

    float _share = LEAST;
    float _sinceDrop = HOLD_S;
    float _halfCycles = 0;
    std::optional<int> _highestMa;
};
