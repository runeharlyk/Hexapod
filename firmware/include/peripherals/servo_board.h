#pragma once

#include <peripherals/drivers/pca9685.h>
#include <cstdint>

/**
 * Consecutive failed writes to one board, and when to try it again. A board that stops answering costs
 * every write a NACK and the driver's two error log lines, or the whole transfer timeout while it holds a
 * line, on every 5 ms tick: after FAILURES_BEFORE_BACKOFF failed writes in a row it is tried only every
 * RETRY_INTERVAL_US, and on every tick again once it answers.
 */
class WriteBackoff {
  public:
    static constexpr uint32_t FAILURES_BEFORE_BACKOFF = 3;
    static constexpr int64_t RETRY_INTERVAL_US = 500000;

    bool due(int64_t nowUs) const {
        return _failures < FAILURES_BEFORE_BACKOFF || nowUs - _lastAttemptUs >= RETRY_INTERVAL_US;
    }

    void record(bool ok, int64_t nowUs) {
        _lastAttemptUs = nowUs;
        _failures = ok ? 0 : _failures + 1;
    }

    bool failing() const { return _failures > 0; }
    bool backingOff() const { return _failures >= FAILURES_BEFORE_BACKOFF; }

  private:
    uint32_t _failures = 0;
    int64_t _lastAttemptUs = 0;
};

/**
 * One PCA9685 and its backoff, so a board that stops answering neither stalls the control loop nor stops
 * the other board's writes. A board that answers again after failing may have lost power: then it answers
 * asleep, at its power-on frequency and without auto-increment, and the write that reached it landed in
 * one register, so it is started again. A board that did not answer at start counts as failing, so it is
 * started when it first answers.
 */
class ServoBoard {
  public:
    ServoBoard(uint8_t addr, uint32_t oscillatorHz, float pwmHz, const PCA9685Driver::Starts& starts = {})
        : _pca(addr, starts), _addr(addr), _oscillatorHz(oscillatorHz), _pwmHz(pwmHz) {}

    bool begin(int64_t nowUs) {
        const bool ok = _pca.begin(_oscillatorHz, _pwmHz);
        if (!ok) _backoff.record(false, nowUs);
        return ok;
    }

    // What one tick's write did: a write skipped while the board is backed off never reached the bus, unlike a
    // failed one, and a restarted board took the write after being started again.
    enum class Write { OK, FAILED, SKIPPED, RESTARTED };

    // Wakes with every channel off: the pulses the chip held asleep would restart with it, and every servo would jump
    // to the pose it had when the board went to sleep. A board the all-off does not reach is left asleep, a failed
    // write to the backoff, and the next write that reaches it wakes it so before its own pulses.
    Write wakeup(int64_t nowUs) {
        _awake = true;
        _wakePending = true;
        if (wakeIfPending()) return Write::OK;
        _backoff.record(false, nowUs);
        return Write::FAILED;
    }

    // Started afresh and awake with every channel off, checked on the chip: for a board whose servos get their supply
    // only after it, so a doubt is a failure rather than a retry.
    bool startLimp(int64_t nowUs) {
        const bool ok = begin(nowUs) && wakeup(nowUs) == Write::OK && _pca.runsAt(_oscillatorHz, _pwmHz);
        _backoff.record(ok, nowUs);
        return ok;
    }

    void sleep() {
        _awake = false;
        _wakePending = false;
        _pca.sleep();
    }

    // One tick's write of the first `count` channels.
    Write write(const uint16_t* pwm, uint8_t count, int64_t nowUs) {
        return attempt(pwm, count, nowUs, [&] { return _pca.setMultiplePWM(pwm, count) == 0; });
    }

    // One channel of the first `count`, the rest left as they are, under the same backoff; a board started again takes
    // all `count`, since it lost every channel.
    Write writeChannel(const uint16_t* pwm, uint8_t count, uint8_t channel, int64_t nowUs) {
        return attempt(pwm, count, nowUs, [&] { return _pca.setPWM(channel, pwm[channel]) == 0; });
    }

    uint8_t address() const { return _addr; }
    bool answering() const { return !_backoff.backingOff(); }

  private:
    template <typename Send>
    Write attempt(const uint16_t* pwm, uint8_t count, int64_t nowUs, Send send) {
        if (!_backoff.due(nowUs)) return Write::SKIPPED;
        if (!wakeIfPending()) {
            _backoff.record(false, nowUs);
            return Write::FAILED;
        }
        bool ok = send();
        const bool restarted = ok && _backoff.failing() && _pca.lostConfiguration();
        if (restarted) ok = restart(pwm, count);
        _backoff.record(ok, nowUs);
        if (!ok) return Write::FAILED;
        return restarted ? Write::RESTARTED : Write::OK;
    }

    // False while a wake asked for waits for its all-off to reach the chip.
    bool wakeIfPending() {
        if (!_wakePending) return true;
        if (!_pca.allOff()) return false;
        _pca.wakeup();
        _wakePending = false;
        return true;
    }

    // The pose goes into the channel registers before the chip wakes, so its outputs restart with it
    // rather than with the power-on full-off.
    bool restart(const uint16_t* pwm, uint8_t count) {
        if (!_pca.begin(_oscillatorHz, _pwmHz)) return false;
        const bool ok = _pca.setMultiplePWM(pwm, count) == 0;
        if (_awake) _pca.wakeup();
        return ok;
    }

    PCA9685Driver _pca;
    uint8_t _addr;
    uint32_t _oscillatorHz;
    float _pwmHz;
    bool _awake = false;
    bool _wakePending = false; // awake asked for, and the all-off before it has not reached the chip
    WriteBackoff _backoff;
};
