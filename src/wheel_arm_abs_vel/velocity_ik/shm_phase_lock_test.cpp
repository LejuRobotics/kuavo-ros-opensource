#include "shm_phase_lock.h"
#include <cassert>
#include <cmath>
#include <iostream>
#include <random>

using velocity_ik::ShmPhaseLock;

static int simulateBeatCollisions(bool enable_pll, int64_t ctrl_period_ns,
                                  int64_t initial_phase_ns, int ticks) {
  ShmPhaseLock::Settings cfg;
  cfg.enabled = enable_pll;
  ShmPhaseLock pll(cfg);
  constexpr int64_t kIkPeriodNs = 2000000LL;
  std::mt19937 rng(12345);
  std::normal_distribution<double> solve_jitter(500000.0, 90000.0); // 0.50ms +/- 0.09ms solve time

  int64_t ik_wake = initial_phase_ns;
  int64_t last_pub_ns = 0;
  int64_t last_pub_seq = 0;
  int64_t ctrl_ns = 0;
  int64_t last_seen_seq = -1;
  int collisions = 0;
  int settled_collisions = 0;
  double settled_wait_sum_ms = 0.0;
  int settled_count = 0;

  for (int k = 0; k < ticks; ++k) {
    ctrl_ns = static_cast<int64_t>(k) * ctrl_period_ns;
    // Advance IK loop for every wake-up whose publish completes before ctrl_ns
    while (true) {
      int64_t solve_ns = static_cast<int64_t>(std::clamp(solve_jitter(rng), 200000.0, 900000.0));
      int64_t pub_ns = ik_wake + solve_ns;
      if (pub_ns > ctrl_ns) {
        // Defer this publish until after ctrl_ns reads SHM; actually model wakeup before ctrl_ns:
        // Wait: if ik_wake > ctrl_ns, IK has not even started this cycle yet.
        if (ik_wake > ctrl_ns) break;
        // IK started before ctrl_ns, finishes right after ctrl_ns -> controller misses this pub!
        // Advance IK state for next iteration after controller reads.
        last_pub_ns = pub_ns;
        ++last_pub_seq;
        // Wait until ctrl_ns reads first!
        if (last_seen_seq >= 0) {
          const int64_t delta = (last_pub_seq - 1) - last_seen_seq;
          if (delta != 1) {
            ++collisions;
            if (k >= 200) ++settled_collisions;
          }
          if (k >= 200) {
            settled_wait_sum_ms += static_cast<double>(ctrl_ns - (last_pub_ns - kIkPeriodNs)) * 1e-6;
            ++settled_count;
          }
        }
        last_seen_seq = last_pub_seq - 1;
        const int64_t trim = pll.update(kIkPeriodNs, pub_ns, ctrl_ns, pub_ns);
        ik_wake += kIkPeriodNs + trim;
        goto next_ctrl_tick;
      }
      last_pub_ns = pub_ns;
      ++last_pub_seq;
      const int64_t trim = pll.update(kIkPeriodNs, pub_ns, ctrl_ns - ctrl_period_ns, pub_ns);
      ik_wake += kIkPeriodNs + trim;
    }
    if (last_seen_seq >= 0) {
      const int64_t delta = last_pub_seq - last_seen_seq;
      if (delta != 1) {
        ++collisions;
        if (k >= 200) ++settled_collisions;
      }
      if (k >= 200 && last_pub_ns > 0) {
        settled_wait_sum_ms += static_cast<double>(ctrl_ns - last_pub_ns) * 1e-6;
        ++settled_count;
      }
    }
    last_seen_seq = last_pub_seq;
    next_ctrl_tick:;
  }
  if (enable_pll) {
    assert(pll.locked());
    const double avg_wait_ms = settled_wait_sum_ms / std::max(1, settled_count);
    assert(avg_wait_ms > 0.20 && avg_wait_ms < 0.75);
    assert(std::abs(pll.freqTrimNs() - static_cast<double>(ctrl_period_ns - kIkPeriodNs)) < 1500.0);
    std::cout << "PASS shm_phase_lock (ctrl_period=" << ctrl_period_ns << "ns): settled_collisions="
              << settled_collisions << " avg_wait_ms=" << avg_wait_ms
              << " freq_trim_ns=" << pll.freqTrimNs() << "\n";
  }
  return settled_collisions;
}

int main() {
  // Real AGX bag measured hardware controller rate: 498.916 Hz (mean_dt = 2.004345 ms)
  const int free_running = simulateBeatCollisions(false, 2004345LL, 1450000LL, 10000);
  const int locked_slow  = simulateBeatCollisions(true,  2004345LL, 1450000LL, 10000);
  const int locked_fast  = simulateBeatCollisions(true,  1996000LL,  100000LL, 10000);
  const int locked_exact = simulateBeatCollisions(true,  2000000LL, 1950000LL, 10000);
  assert(free_running > 20);
  assert(locked_slow == 0);
  assert(locked_fast == 0);
  assert(locked_exact == 0);

  // Stale feedback must fail safe to zero trim.
  ShmPhaseLock pll;
  assert(pll.update(2000000LL, 100000000LL, 50000000LL, 100000000LL) == 0);
  assert(!pll.locked());
  // Frozen/stale publish timestamp while controller keeps ticking must NOT wind up freq_trim_ns_.
  ShmPhaseLock pll_idle;
  const int64_t t0 = 1000000000LL;
  assert(pll_idle.update(2000000LL, t0, t0 - 1550000LL, t0) == 0);
  for (int k = 1; k <= 50; ++k) {
    const int64_t now = t0 + static_cast<int64_t>(k) * 2000000LL;
    const int64_t trim = pll_idle.update(2000000LL, t0, now - 500000LL, now);
    assert(trim == 0);
  }
  assert(!pll_idle.locked() && std::abs(pll_idle.freqTrimNs()) < 1e-9);
  // Disabled PLL always returns zero trim.
  ShmPhaseLock::Settings off; off.enabled = false;
  ShmPhaseLock pll_off(off);
  assert(pll_off.update(2000000LL, 100000000LL, 99000000LL, 100000000LL) == 0);
  std::cout << "PASS shm_phase_lock_test: free_running_collisions=" << free_running
            << " -> pll_collisions=0\n";
  return 0;
}
