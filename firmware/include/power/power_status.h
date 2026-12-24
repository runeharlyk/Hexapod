#pragma once

#include <event_bus.h>
#include <platform_shared/message.pb.h>
#include <power/leg_supplies.h>
#include <power/servo_supply.h>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <optional>

static_assert(static_cast<int>(ServoBlock::NONE) == socket_message_ServoBlock_SERVO_BLOCK_NONE &&
                  static_cast<int>(ServoBlock::CHECKING) == socket_message_ServoBlock_SERVO_BLOCK_CHECKING &&
                  static_cast<int>(ServoBlock::NO_PACK) == socket_message_ServoBlock_SERVO_BLOCK_NO_PACK &&
                  static_cast<int>(ServoBlock::USB) == socket_message_ServoBlock_SERVO_BLOCK_USB &&
                  static_cast<int>(ServoBlock::CHARGER) == socket_message_ServoBlock_SERVO_BLOCK_CHARGER &&
                  static_cast<int>(ServoBlock::BATTERY_LOW) == socket_message_ServoBlock_SERVO_BLOCK_BATTERY_LOW &&
                  static_cast<int>(ServoBlock::UPDATING) == socket_message_ServoBlock_SERVO_BLOCK_UPDATING &&
                  static_cast<int>(ServoBlock::SERVO_BOARD) == socket_message_ServoBlock_SERVO_BLOCK_SERVO_BOARD &&
                  static_cast<int>(ServoBlock::SUPPLY) == socket_message_ServoBlock_SERVO_BLOCK_SUPPLY &&
                  static_cast<int>(ServoBlock::CURRENT_SENSOR) ==
                      socket_message_ServoBlock_SERVO_BLOCK_CURRENT_SENSOR &&
                  static_cast<int>(ServoBlock::OVERLOAD) == socket_message_ServoBlock_SERVO_BLOCK_OVERLOAD &&
                  static_cast<int>(ServoBlock::BENCH) == socket_message_ServoBlock_SERVO_BLOCK_BENCH &&
                  static_cast<int>(ServoBlock::UNWATCHED) == socket_message_ServoBlock_SERVO_BLOCK_UNWATCHED &&
                  static_cast<int>(ServoBlock::LEG_LOAD) == socket_message_ServoBlock_SERVO_BLOCK_LEG_LOAD &&
                  static_cast<int>(ServoBlock::LEG_OVERLOAD) == socket_message_ServoBlock_SERVO_BLOCK_LEG_OVERLOAD,
              "PowerStatus carries ServoBlock by value");

/** What the power task pushes to the app's bridge. */
using PowerStatusBus = EventBus<socket_message_PowerStatus, 2, 2, 1>;

/**
 * Whether the app is told: a reason at once, a figure that moved enough to matter once a second at the most, so a
 * walking robot's currents do not fill the link.
 */
class PowerStatusPushes {
  public:
    static constexpr int FIGURES_MS = 1000;
    static constexpr float BATTERY_STEP_V = 0.05f;
    static constexpr int LEG_STEP_MA = 50;

    bool due(const socket_message_PowerStatus& now, int64_t nowMs) {
        const bool reason = !_sent || now.blocked != _sent->blocked || now.last_off != _sent->last_off ||
                            now.offs != _sent->offs || now.leg_milliamps_count != _sent->leg_milliamps_count;
        if (!reason && (nowMs - _sentAtMs < FIGURES_MS || !figuresMoved(now))) return false;
        _sent = now;
        _sentAtMs = nowMs;
        return true;
    }

  private:
    bool figuresMoved(const socket_message_PowerStatus& now) const {
        if (std::fabs(now.battery_volts - _sent->battery_volts) >= BATTERY_STEP_V) return true;
        for (int i = 0; i < now.leg_milliamps_count; i++)
            if (std::abs(now.leg_milliamps[i] - _sent->leg_milliamps[i]) >= LEG_STEP_MA) return true;
        return false;
    }

    std::optional<socket_message_PowerStatus> _sent;
    int64_t _sentAtMs = 0;
};

inline socket_message_PowerStatus powerStatus(ServoBlock blocked, ServoBlock lastOff, uint32_t offs, float batteryVolts,
                                              const std::optional<LegSupplies::SixLegs>& milliamps) {
    socket_message_PowerStatus status = socket_message_PowerStatus_init_zero;
    status.switched = true;
    status.blocked = static_cast<socket_message_ServoBlock>(blocked);
    status.last_off = static_cast<socket_message_ServoBlock>(lastOff);
    status.offs = offs;
    status.battery_volts = batteryVolts;
    if (milliamps) {
        status.leg_milliamps_count = milliamps->size();
        std::copy(milliamps->begin(), milliamps->end(), status.leg_milliamps);
    }
    return status;
}
