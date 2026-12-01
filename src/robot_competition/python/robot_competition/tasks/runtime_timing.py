"""Low-overhead counters; formatting and disk I/O stay outside the physics loop."""
import json
import os
from pathlib import Path
import threading
import time


def performance_cpus(allowed, cpu_root=Path("/sys/devices/system/cpu")):
    """Prefer the highest base-frequency tier inside the caller's allowed set.

    Unlike instantaneous/turbo frequency, base_frequency is stable. If the
    kernel does not expose it for every allowed CPU, retain normal scheduling.
    """
    allowed = set(allowed)
    try:
        base = {cpu: int((cpu_root / ("cpu" + str(cpu)) /
                          "cpufreq/base_frequency").read_text()) for cpu in allowed}
        if not base or min(base.values()) <= 0:
            return allowed
    except (OSError, ValueError):
        return allowed
    highest = max(base.values())
    return {cpu for cpu, frequency in base.items() if frequency == highest}


class RuntimeTiming:
    def __init__(self, run_dir, mode, seed):
        self.path = Path(run_dir) / "performance.jsonl"
        self.mode, self.seed = mode, seed
        self.metrics = {}
        self.previous = {}
        self.lag = self.max_lag = 0.
        self.clock = {}
        self.physics_affinity = None
        self.last_flush = time.monotonic()
        self.flush_lock = threading.Lock()

    def record(self, stage, seconds):
        # Each stage has one producing thread. Replace the tuple atomically so
        # the supervisor never sees a partially updated count/sum/max.
        count, total, maximum = self.metrics.get(stage, (0, 0., 0.))
        self.metrics[stage] = (count + 1, total + seconds, max(maximum, seconds))

    def observe_lag(self, lag):
        self.lag = lag
        self.max_lag = max(self.max_lag, lag)

    def flush(self, force=False):
        now = time.monotonic()
        if (not force and now - self.last_flush < 5.) or not self.flush_lock.acquire(False):
            return
        try:
            current = dict(self.metrics)
            stages = {}
            for name, (count, total, maximum) in current.items():
                old_count, old_total, _ = self.previous.get(name, (0, 0., 0.))
                n = count - old_count
                stages[name] = dict(count=n, mean_ms=(total-old_total)*1000/max(1, n),
                                    total_count=count, total_mean_ms=total*1000/max(1, count),
                                    max_ms=maximum*1000)
            row = dict(wall_time_ns=time.time_ns(), mode=self.mode, seed=self.seed,
                       interval_s=now-self.last_flush, lag_s=self.lag,
                       physics_affinity=self.physics_affinity,
                       max_lag_s=self.max_lag, clock=dict(self.clock), stages=stages)
            row["python_threads"] = threading.active_count()
            if Path("/proc/self/statm").exists():
                row["rss_mb"] = int(Path("/proc/self/statm").read_text().split()[1]) * os.sysconf("SC_PAGE_SIZE") / 1048576
                row["native_threads"] = len(os.listdir("/proc/self/task"))
            with self.path.open("a") as output:
                output.write(json.dumps(row) + "\n")
            if self.mode == "eval" and self.lag > 2.:
                print("[WARN][eval seed={}] 累计落后 {:.3f}s（峰值 {:.3f}s），超过 2 秒；继续运行，不因落后暂停。详情 {}".format(
                    self.seed, self.lag, self.max_lag, self.path), flush=True)
            elif self.lag > .25:
                print("[性能][{} seed={}] 累计落后 {:.3f}s，循环均值 {:.3f}ms；详情 {}".format(
                    self.mode, self.seed, self.lag,
                    stages.get("physics_loop", {}).get("mean_ms", 0.), self.path), flush=True)
            self.previous = current
        except OSError as error:
            # Diagnostics must not turn a healthy simulation into a control fault.
            print("[WARN] 无法保存性能诊断: " + str(error), flush=True)
        finally:
            self.last_flush = now
            self.flush_lock.release()
