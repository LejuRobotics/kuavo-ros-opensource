#include "motorevo/rt_send_limiter.h"
#include <gtest/gtest.h>
using motorevo::RtSendLimiter;
TEST(RtSendLimiter, Bounds500HzInputTo250HzAndKeepsLatest) {
    RtSendLimiter limiter;
    std::atomic<bool> pending{false};
    const auto epoch = RtSendLimiter::Clock::time_point{};
    int sends = 0, latest = -1, transmitted = -1;
    for (int ms = 0; ms < 1000; ++ms) {
        if (ms % 2 == 0) { latest = ms; pending = true; }
        if (limiter.consume(pending, epoch + std::chrono::milliseconds(ms))) {
            ++sends; transmitted = latest; EXPECT_EQ(ms % 4, 0);
        }
    }
    EXPECT_EQ(sends, 250);
    EXPECT_EQ(transmitted, 996);
    EXPECT_TRUE(pending); // The 998 ms target must survive the throttle window.
    EXPECT_TRUE(limiter.consume(pending, epoch + std::chrono::milliseconds(1000)));
}
TEST(RtSendLimiter, UpdateDuringTransmissionSurvives) {
    RtSendLimiter limiter;
    std::atomic<bool> pending{true};
    const auto epoch = RtSendLimiter::Clock::time_point{};
    ASSERT_TRUE(limiter.consume(pending, epoch));
    pending = true; // Producer runs while caller encodes/sends the previous batch.
    EXPECT_FALSE(limiter.consume(pending, epoch + std::chrono::milliseconds(3)));
    EXPECT_TRUE(pending);
    EXPECT_TRUE(limiter.consume(pending, epoch + std::chrono::milliseconds(4)));
    EXPECT_FALSE(limiter.consume(pending, epoch + std::chrono::milliseconds(8)));
}
TEST(RtSendLimiter, IndependentBusesAndIdleInput) {
    RtSendLimiter left, right;
    std::atomic<bool> a{false}, b{true};
    const auto epoch = RtSendLimiter::Clock::time_point{};
    EXPECT_FALSE(left.consume(a, epoch));
    EXPECT_TRUE(right.consume(b, epoch));
    a = true;
    EXPECT_TRUE(left.consume(a, epoch + std::chrono::milliseconds(1)));
}

TEST(RtSendLimiter, Eliminates500HzBoundaryBeatJitterUnderRealisticOsJitter) {
    RtSendLimiter limiter;
    std::atomic<bool> pending{false};
    const auto epoch = RtSendLimiter::Clock::time_point{};
    // Deterministic +-250 us OS scheduling jitter on a 500 Hz (2000 us) WBC loop:
    // Previously, any 2nd tick arriving at e.g. +3970 us (< 4000 us) missed the 4 ms window
    // and waited until +6000 us, creating a 4 ms / 6 ms bimodal CAN beat vibration.
    const int jitter_us[8] = {0, -180, -45, 120, -90, 210, -240, 60};
    int sends = 0;
    int64_t prev_send_us = -1;
    int max_interval_us = 0;
    for (int tick = 0; tick < 1000; ++tick) {
        const int64_t now_us = static_cast<int64_t>(tick) * 2000 + jitter_us[tick % 8];
        pending.store(true, std::memory_order_release);
        if (limiter.consume(pending, epoch + std::chrono::microseconds(now_us))) {
            ++sends;
            if (prev_send_us >= 0) {
                const int dt_us = static_cast<int>(now_us - prev_send_us);
                EXPECT_GE(dt_us, 3600);
                EXPECT_LE(dt_us, 4500);  // Zero 6000 us bimodal skipped-cycle beat drops!
                if (dt_us > max_interval_us) max_interval_us = dt_us;
            }
            prev_send_us = now_us;
        }
    }
    EXPECT_EQ(sends, 500);
    EXPECT_LE(max_interval_us, 4500);
}
