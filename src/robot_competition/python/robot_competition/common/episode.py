"""Shared scoring and wall clock; task adapters apply mode-specific deadlines."""
import time


class Episode:
    def __init__(self, environment, store):
        self.environment, self.store = environment, store
        self.started_at = None
        self.finished = False
        self.last = None

    def start(self):
        if self.finished:
            raise RuntimeError("episode has ended; reset required")
        if self.started_at is None:
            if hasattr(self.environment, "before_start"):
                self.environment.before_start()
            self.store.start()
            if hasattr(self.environment, "on_start"):
                self.environment.on_start()
            self.started_at = time.monotonic()
            print("开始第 {} 轮，seed={}".format(
                self.store.round, self.store.current["seed"]), flush=True)

    def sample(self):
        if self.started_at is None:
            raise RuntimeError("episode has not started")
        self.environment.check()
        self.last = self.environment.sample(time.monotonic() - self.started_at)
        self.store.update(self.last)
        return self.last

    def finish(self, reason, result=None):
        if self.finished:
            return self.last
        if self.started_at is None:
            self.finished = True
            return None
        result = self.sample() if result is None else result
        if not result["done"]:
            result = dict(result, done=True, success=False)
        self.store.complete(result, reason)
        self.finished = True
        self.last = result
        return result
