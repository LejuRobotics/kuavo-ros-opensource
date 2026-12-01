"""Food-box task using the validated biped runtime and recording lifecycle."""
import contextlib
import time
from .task1 import Environment as BipedEnvironment, preflight


class Environment(BipedEnvironment):
    task_id = 2
    scene_module = ".food_boxes"

    def __init__(self, seed, guard, mode="action"):
        super().__init__(seed, guard, mode)
        self.scene.finish_standard_action = mode != "eval"
        if mode == "eval":
            print("Task2 eval：45 秒后每满 1 秒扣 1 分，最多扣 20 分；不因超时自动结束。", flush=True)

    def initialization_poses(self):
        from .conveyor import HOME, HOME_ROTATIONS
        # Lift behind the table before moving forward; a direct joint-space
        # interpolation to the lower forward pose sweeps fingers through its edge.
        # Open fingers need more space behind the front edge during the lift.
        clearance = {side: position.copy() for side, position in HOME.items()}
        for position in clearance.values():
            position[0] -= .08
        yield clearance, HOME_ROTATIONS, 4., 6.
        from .food_boxes import LEFT_READY_JOINTS
        with self.lock:
            self.scene.ik_targets["l"] = LEFT_READY_JOINTS.copy()
        yield self.home, self.home_rotations, 2., 4.

    def sample(self, elapsed):
        with self.lock:
            # Use the Episode's monotonic start, not render speed or ROS message time.
            if self.scene.task_started_at is None:
                self.scene.task_started_at = time.monotonic()-elapsed
            if self.scene.time_limit is not None and elapsed >= self.scene.time_limit and not self.scene.done:
                self.scene.finish()
            return super().sample(elapsed)

    def finish_action(self):
        # Only the standard action runner calls this after a clean policy exit.
        # Eval continues to finish at physical nesting, as before.
        with self.lock:
            self.scene.action_finished = True
            self.scene.update_score()


@contextlib.contextmanager
def prepare(seed, guard, mode="action"):
    environment = Environment(seed, guard, mode)
    try:
        yield environment
    except BaseException as error:
        if environment.error is None:
            environment.error = error
        raise
    finally:
        environment.close()
