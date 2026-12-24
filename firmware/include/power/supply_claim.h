#pragma once

#include <atomic>
#include <cstdint>

/**
 * Who has the servos' supply: the robot or a test command, which switch it on, or an update, which needs it off while
 * the flash is written. One at a time, decided in one step, since an update starts on another task than the servos.
 * On a board that cannot switch the supply the robot claims nothing, and an update has only another one to fear.
 */
enum class SupplyUser : uint8_t { NOBODY, ROBOT, BENCH, UPDATE };

class SupplyClaim {
  public:
    // Who has it already; NOBODY when it is now the caller's.
    SupplyUser take(SupplyUser by) {
        SupplyUser holder = SupplyUser::NOBODY;
        _holder.compare_exchange_strong(holder, by);
        return holder;
    }

    // Once the supply is off, or the update has ended. Nothing if another has it.
    void giveBack(SupplyUser by) { _holder.compare_exchange_strong(by, SupplyUser::NOBODY); }

    bool heldBy(SupplyUser user) const { return _holder == user; }

    // Why an update may not begin, or nullptr once it holds the claim.
    const char* takeForUpdate() {
        switch (take(SupplyUser::UPDATE)) {
            case SupplyUser::NOBODY: return nullptr;
            case SupplyUser::UPDATE: return "An update is already running";
            case SupplyUser::ROBOT:
            case SupplyUser::BENCH: break;
        }
        return "An update needs the servos switched off first";
    }

  private:
    std::atomic<SupplyUser> _holder {SupplyUser::NOBODY};
};

inline SupplyClaim supplyClaim;
