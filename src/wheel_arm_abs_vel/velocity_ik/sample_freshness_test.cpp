#include "sample_freshness.h"
#include <cassert>
#include <iostream>
int main() {
  using velocity_ik::transportAge;
  using velocity_ik::MeasurementFreshness;
  assert(transportAge(1000000000, 1500000000) == .5);
  assert(!std::isfinite(transportAge(0, 1)));
  assert(!std::isfinite(transportAge(200, 100)));
  MeasurementFreshness f;
  assert(f.observe(1000000000, 1010000000, 2000000000, .1));
  assert(!f.observe(1000000000, 1020000000, 2010000000, .1)); // duplicate stamp
  assert(!f.observe(999000000, 1020000000, 2010000000, .1)); // out of order
  assert(f.age(2100000000) > .1); // duplicates cannot renew the lease
  assert(!f.observe(1100000000, 1500000000, 2200000000, .1)); // queued old sample
  assert(!f.observe(1600000000, 1500000000, 2200000000, .1)); // future
  assert(f.observe(1500000000, 1500000000, 2200000000, .1));
  assert(!std::isfinite(f.age(2199999999))); // steady clock regression
  assert(f.observe(1510000000, 1510000000, 2210000000, .1)); // stationary pose allowed

  // Cross-host clock offset (e.g. chassis /odom PC 743s behind AGX wall clock)
  MeasurementFreshness r;
  const int64_t skew = 743LL * 1000000000LL;
  const int64_t ros0 = 1796460300LL * 1000000000LL;
  const int64_t st0 = 5000LL * 1000000000LL;
  assert(!r.observeAllowClockOffset(ros0 - skew, ros0, st0, .1)); // 1st sample probes only
  assert(r.observeAllowClockOffset(ros0 - skew + 10000000, ros0 + 10000000, st0 + 10000000, .1)); // 2nd live sample locks
  assert(r.remoteClockOffsetActive());
  assert(r.remoteClockOffsetLockCount() == 1);
  assert(r.age(st0 + 10000000) < .01);
  assert(!r.observeAllowClockOffset(ros0 - skew + 10000000, ros0 + 20000000, st0 + 20000000, .1)); // duplicate rejected
  assert(!r.observeAllowClockOffset(ros0 - skew + 5000000, ros0 + 20000000, st0 + 20000000, .1)); // out-of-order rejected
  assert(!r.observeAllowClockOffset(ros0 - skew + 15000000, ros0 + 200000000, st0 + 200000000, .1)); // queued 185ms late rejected
  assert(r.age(st0 + 200000000) > .1); // steady expiry works
  assert(r.observeAllowClockOffset(ros0 - skew + 210000000, ros0 + 210000000, st0 + 210000000, .1)); // live sample resumes
  assert(r.age(st0 + 210000000) < .01);

  // Stale sample 115ms late after a 500ms silence still rejected (drift allowance capped at 10% of timeout)
  assert(!r.observeAllowClockOffset(ros0 - skew + 595000000, ros0 + 710000000, st0 + 710000000, .1));
  assert(r.age(st0 + 710000000) > .1);

  // Flushed burst of 10 queued stale packets arriving within 2ms stays rejected (no false re-lock)
  for (int i = 0; i < 10; ++i) {
    assert(!r.observeAllowClockOffset(
        ros0 - skew + 220000000 + i * 10000000LL,
        ros0 + 720000000 + i * 200000LL,
        st0 + 720000000 + i * 200000LL, .1));
  }
  assert(r.remoteClockOffsetLockCount() == 1);

  // UCore-style continuous cross-host clock slew: -375ms drift then +300ms rebound at 40ms/s (4%)
  MeasurementFreshness slew;
  const int64_t peer_ahead = 49LL * 1000000000LL;
  int64_t t_st = st0;
  int64_t t_src = ros0 + peer_ahead;
  assert(!slew.observeAllowClockOffset(t_src, ros0, t_st, .2));
  t_st += 10000000; t_src += 10000000;
  assert(slew.observeAllowClockOffset(t_src, ros0 + 10000000, t_st, .2));
  // 80s of -4.7ms/s drift (-376ms total)
  for (int i = 0; i < 8000; ++i) {
    t_st += 10000000;
    t_src += 10047000;
    assert(slew.observeAllowClockOffset(t_src, ros0 + (t_st - st0), t_st, .2));
  }
  // 8s of +40ms/s rebound (+320ms > 200ms timeout!)
  for (int i = 0; i < 800; ++i) {
    t_st += 10000000;
    t_src += 9600000;
    assert(slew.observeAllowClockOffset(t_src, ros0 + (t_st - st0), t_st, .2));
    assert(slew.age(t_st) < .02);
  }

  // Sudden +350ms lag step followed by live 100Hz stream: re-locks cleanly in 3 live frames (20ms)
  const uint64_t locks_before_step = slew.remoteClockOffsetLockCount();
  t_st += 360000000;
  t_src += 10000000;
  assert(!slew.observeAllowClockOffset(t_src, ros0 + (t_st - st0), t_st, .2));
  t_st += 10000000; t_src += 10000000;
  assert(!slew.observeAllowClockOffset(t_src, ros0 + (t_st - st0), t_st, .2));
  t_st += 10000000; t_src += 10000000;
  assert(slew.observeAllowClockOffset(t_src, ros0 + (t_st - st0), t_st, .2));
  assert(slew.remoteClockOffsetLockCount() == locks_before_step + 1);
  assert(slew.age(t_st) < .01);

  // Sudden -5s remote NTP backward clock step followed by live 100Hz stream: re-locks in 3 live frames
  const uint64_t locks_before_back = slew.remoteClockOffsetLockCount();
  t_st += 10000000;
  t_src -= 5000000000LL;
  assert(!slew.observeAllowClockOffset(t_src, ros0 + (t_st - st0), t_st, .2));
  t_st += 10000000; t_src += 10000000;
  assert(!slew.observeAllowClockOffset(t_src, ros0 + (t_st - st0), t_st, .2));
  t_st += 10000000; t_src += 10000000;
  assert(slew.observeAllowClockOffset(t_src, ros0 + (t_st - st0), t_st, .2));
  assert(slew.remoteClockOffsetLockCount() == locks_before_back + 1);
  assert(slew.age(t_st) < .01);

  // Repeated duplicate stamp x10 never falsely re-locks
  for (int i = 0; i < 10; ++i) {
    t_st += 10000000;
    assert(!slew.observeAllowClockOffset(t_src, ros0 + (t_st - st0), t_st, .2));
  }
  assert(slew.remoteClockOffsetLockCount() == locks_before_back + 1);

  std::cout << "PASS transport delay, duplicate/out-of-order measurements, expiry, remote clock offset, slew/step relock and clock guards\n";
}
