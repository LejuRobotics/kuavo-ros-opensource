#pragma once
#include <atomic>
#include <chrono>

namespace motorevo {
// Single CAN sender thread owns the clock; command producers only set pending.
// Uses a 3.6 ms (3600 us) minimum send interval so 500 Hz (2.0 ms) producer ticks
// never suffer 3.98 ms vs 4.00 ms boundary races (which caused 4 ms / 6 ms bimodal
// CAN beat jitter), while strictly blocking +2 ms / +3 ms bursts to cap bus load at ~250 Hz.
class RtSendLimiter {
public:
    using Clock = std::chrono::steady_clock;
    static constexpr std::chrono::microseconds kMinSendInterval{3600};

    bool consume(std::atomic<bool>& pending, Clock::time_point now = Clock::now()) {
        if (!pending.load(std::memory_order_acquire)) return false;
        if (sent_ && now - last_send_ < kMinSendInterval) return false;
        // Consume before encoding: a producer arriving during TX stays pending.
        if (!pending.exchange(false, std::memory_order_acq_rel)) return false;
        last_send_ = now;
        sent_ = true;
        return true;
    }
private:
    Clock::time_point last_send_{};
    bool sent_{false};
};
}  // namespace motorevo
