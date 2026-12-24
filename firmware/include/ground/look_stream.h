#pragma once

#include <ground/vl53l5cx.h>
#include <cstdint>

/**
 * Keeps the ground sensor looking for as long as it is wanted: starts it, times its looks, and starts it again when it
 * fails or falls silent.
 *
 * `Sensor` is a Vl53l5cx or a test's: start(), stop() and poll(look). `Clock` returns the time in us.
 */
template <typename Sensor, typename Clock>
class LookStream {
  public:
    static constexpr uint32_t POLL_MS = 10;
    static constexpr uint32_t RETRY_MS = 2000; // between two starts: a failed one can hold the bus for some 3 s
    static constexpr int MOST_ERRORS = 10;     // polls on end that failed
    static constexpr int64_t SILENT_US = 1000000;

    enum class State : uint8_t { OFF, LOOKING, FAILED };

    LookStream(Sensor &sensor, Clock clock) : _sensor(sensor), _clock(clock) {}

    State state() const { return _state; }

    /** One turn; `onLook` takes a mapping::GroundLook. Returns the ms to rest before the next one while it is wanted.
     */
    template <typename OnLook>
    uint32_t step(bool wanted, OnLook onLook) {
        if (!wanted) {
            if (_state == State::LOOKING) _sensor.stop();
            _state = State::OFF;
            return POLL_MS;
        }
        if (_state != State::LOOKING) {
            if (!_sensor.start()) {
                _state = State::FAILED;
                return RETRY_MS;
            }
            _state = State::LOOKING;
            _errors = 0;
            _heardUs = _clock();
        }
        const int64_t nowUs = _clock();
        switch (_sensor.poll(_look)) {
            case Reading::LOOK:
                // It gathers light for the whole of its period, and is found ready half a poll later on average.
                _look.timeUs = nowUs - Sensor::PERIOD_US / 2 - POLL_MS * 1000 / 2;
                _errors = 0;
                _heardUs = nowUs;
                onLook(_look);
                break;
            case Reading::BUS_ERROR: _errors++; break;
            case Reading::NOTHING: _errors = 0; break;
        }
        if (_errors >= MOST_ERRORS || nowUs - _heardUs > SILENT_US) _state = State::FAILED;
        return POLL_MS;
    }

  private:
    using Reading = typename Sensor::Reading;

    Sensor &_sensor;
    Clock _clock;
    State _state = State::OFF;
    mapping::GroundLook _look;
    int _errors = 0;
    int64_t _heardUs = 0;
};
