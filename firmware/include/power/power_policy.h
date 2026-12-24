#pragma once

#include <power/servo_supply.h>
#include <cstdint>
#include <optional>

// PROPOSED limits of the main board's 2S pack. The bucks hold 6 V down to about 6.4 V, and a pack recovers when the
// load goes, so the limit to start at lies above the one to stop at.
inline constexpr float BATTERY_STOP_V = 6.5f;
inline constexpr float BATTERY_START_V = 6.9f;
inline constexpr int64_t BATTERY_SAG_MS = 3000;

/**
 * Whether the servos may have power, from what the power task reads every 100 ms: the battery, USB, and the pack check
 * it runs. It only decides; the task acts on it (power_service.cpp).
 *
 * - A pack has to be proven at the start and again each time USB was unplugged: with USB in, the charger pumps the
 *   battery's net up and down, so the voltage alone proves nothing.
 * - USB_POLLS polls the charger does not answer count as USB: the robot could no longer see it.
 * - A battery under BATTERY_START_V at the start, or under BATTERY_STOP_V for BATTERY_SAG_MS, is low until the next
 *   start, however it recovers. On battery the robot then sleeps; on USB it stays awake without servos.
 */
class PowerPolicy {
  public:
    static constexpr int USB_POLLS = 5;

    enum class PackCheck { UNKNOWN, PRESENT, ABSENT };

    // A poll of the charger, about once a second: whether USB is in, or nothing when it did not answer. True when
    // USB changed, so the pack is to be proven again.
    bool chargerPolled(std::optional<bool> usb) {
        if (!usb) {
            if (_silentPolls < USB_POLLS) _silentPolls++;
            return false;
        }
        _silentPolls = 0;
        if (_usb == usb) return false;
        _usb = usb;
        _pack = PackCheck::UNKNOWN;
        return true;
    }

    void packChecked(PackCheck result) {
        const bool proven = result == PackCheck::PRESENT && _pack != PackCheck::PRESENT;
        _pack = result;
        if (proven) _atStart = true;
    }
    bool packUnproven() const { return _pack != PackCheck::PRESENT; }

    // The battery's voltage, left out while the pack check loads it.
    void batteryRead(float volts, int64_t nowMs) {
        if (_low || _pack != PackCheck::PRESENT || _usb != false) return;
        if (_atStart) {
            _atStart = false;
            _low = volts < BATTERY_START_V;
        }
        if (volts >= BATTERY_STOP_V)
            _underSince.reset();
        else if (!_underSince)
            _underSince = nowMs;
        else if (nowMs - *_underSince >= BATTERY_SAG_MS)
            _low = true;
    }

    ServoBlock block() const {
        if (_low) return ServoBlock::BATTERY_LOW;
        if (_silentPolls >= USB_POLLS) return ServoBlock::CHARGER;
        if (_usb == true) return ServoBlock::USB;
        if (_pack == PackCheck::ABSENT) return ServoBlock::NO_PACK;
        if (!_usb || _pack == PackCheck::UNKNOWN || _atStart) return ServoBlock::CHECKING;
        return ServoBlock::NONE;
    }

    // Whether the robot is to go into deep sleep once its servos are off.
    bool sleeps() const { return _low && _usb == false; }

  private:
    std::optional<bool> _usb;
    int _silentPolls = 0;
    PackCheck _pack = PackCheck::UNKNOWN;
    bool _atStart = false; // a pack just proven, whose voltage has not been read
    std::optional<int64_t> _underSince;
    bool _low = false;
};
