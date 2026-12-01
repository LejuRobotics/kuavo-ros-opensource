"""Deterministic standard right-arm action; reads observations, sends targets only."""
import numpy as np
import mujoco
from .conveyor import HOME, BELT_X, BELT_Z, BELT_ORIGIN, PUSH_ROTATION


class PushAction:
    def __init__(self):
        self.phase = "wait"
        self.used = set()
        self.begin = 0.
        self.origin = HOME["r"].copy()
        self.target = self.origin.copy()
        self.box = None
        self.previous_time = 0.
        self.velocity = np.zeros(3)
        self.origin_velocity = np.zeros(3)
        self.last = self.origin.copy()
        self.quaternion = np.zeros(4)
        mujoco.mju_mat2Quat(self.quaternion, PUSH_ROTATION.ravel())

    def command(self, state, observation_age=0.):
        # Policy works in the conveyor frame, even after the assembly is pushed.
        local = dict(state, boxes=state["belt_boxes"], box_high=state["belt_box_high"],
                     box_velocity=state["belt_box_velocity"], right_tip=state["belt_right_tip"])
        # The policy runs at 50 Hz but observations arrive at 30 Hz. Advance
        # the reference clock and moving-box prediction between observations;
        # repeating elapsed timestamps creates stop/catch-up target steps.
        age = float(np.clip(observation_age, 0., .05))
        local["elapsed"] = max(self.previous_time, local["elapsed"] + age)
        velocity = np.asarray(local["box_velocity"])
        local["boxes"] = np.asarray(local["boxes"]).copy()
        local["boxes"][:, 1] += age * velocity[:, 1]
        # Edge completion always uses the observed footprint, never a prediction.
        target = self.local_command(local)
        rotation = np.asarray(state["belt_rotation"])
        mujoco.mju_mat2Quat(self.quaternion, (rotation @ PUSH_ROTATION).ravel())
        return (np.asarray(state["belt_position"]) + rotation @ (target - BELT_ORIGIN)).tolist()

    def local_command(self, state):
        t = state["elapsed"]
        dt = float(np.clip(t - self.previous_time, 0., .05))
        self.previous_time = t
        previous = self.last.copy()
        previous_x = previous[0]
        if self.phase == "wait":
            self.velocity[:] = 0.
            for i, (active, pos) in enumerate(zip(state["spawned"], state["boxes"])):
                if active and i not in self.used and -.32 < pos[1] <= -.17 and BELT_Z < pos[2] < BELT_Z + .06:
                    self.box = i
                    self.used.add(i)
                    self.phase = "approach"
                    self.begin = t
                    self.origin = self.last.copy()
                    self.origin_velocity = self.velocity.copy()
                    # This corridor is reachable with a horizontal gripper
                    # across the whole spawn interval, including both endpoints.
                    self.target = np.array([pos[0] - .055,
                                            min(pos[1] - .04, -.28), BELT_Z + .075])
                    break
            return self.last.tolist()
        duration = dict(approach=.9, lower=.65, push=1., retract=.4, lift=.9, return_home=1.2)[self.phase]
        alpha = min(1., (t - self.begin) / duration)
        # Quintic endpoints have zero acceleration; retain incoming velocity
        # when leaving the moving conveyor instead of stopping it in one frame.
        blend = alpha**3 * (10 - 15 * alpha + 6 * alpha**2)
        incoming = alpha - 6 * alpha**3 + 8 * alpha**4 - 3 * alpha**5
        self.last = (self.origin + blend * (self.target - self.origin)
                     + duration * incoming * self.origin_velocity)
        if self.phase == "lower":
            working_y = min(state["boxes"][self.box][1] - .003, -.28)
            self.last[1] = self.origin[1] + blend * (working_y - self.origin[1])
        if self.phase == "push":
            # Slow down using the actual rotated footprint; stop inside the 5 mm strip.
            remaining = (BELT_X[1] - .004 - state["box_high"][self.box][0]
                         - max(0., state["box_velocity"][self.box][0]) * .12)
            speed = float(np.clip(remaining * 6., 0., .12))
            self.last = np.array(state["right_tip"])
            # Integrate the command so a small torque tracking error cannot
            # stall progress near the edge; bound how far it can lead the hand.
            self.last[0] = min(previous_x + speed * dt, self.last[0] + .025)
            self.last[1] = state["boxes"][self.box][1] - .003
            self.last[2] = BELT_Z + .04
            if state["box_high"][self.box][0] >= BELT_X[1] - .005:
                alpha = 1.
            else:
                alpha = 0.
        if self.phase == "lower":
            error = np.asarray(state["right_tip"]) - self.last
            # Height/approach must settle before pushing. Along the moving belt,
            # allow 1 cm of tracking lag (well inside the 6 cm switch length).
            if (np.linalg.norm(error[[0, 2]]) > .005 or abs(error[1]) > .01
                    or state["boxes"][self.box][1] > -.277):
                alpha = 0.
        # Torque control has tracking lag: never descend or cross the belt
        # before the preceding clearance motion has physically completed.
        if self.phase in ("approach", "retract", "lift", "return_home"):
            actual = np.asarray(state["right_tip"])
            # The near-side high approach is close to the arm's reach limit;
            # require safe height, then solve the reachable lower working pose.
            tolerance = dict(approach=.035, retract=.012, lift=.012, return_home=.025)[self.phase]
            if (np.linalg.norm(actual - self.target) > tolerance or
                    (self.phase == "approach" and actual[2] < BELT_Z + .055)):
                alpha = 0.
        if dt > 1e-6:
            self.velocity = (self.last - previous) / dt
        # A stalled clearance/height target must not hold the same outdated
        # waypoint until timeout. Replan within the validated corridor, retaining
        # the actual-height gate before contact; never teleport the hand or box.
        if (self.phase in ("approach", "lower") and t - self.begin > 2.5
                and np.linalg.norm(np.asarray(state["right_tip"])[[0, 2]]
                                   - self.last[[0, 2]]) > .015):
            pos = state["boxes"][self.box]
            self.origin, self.origin_velocity = self.last.copy(), self.velocity.copy()
            self.begin, self.phase = t, "approach"
            self.target = np.array([np.clip(pos[0] - .055, .26, .51),
                                    np.clip(pos[1] - .04, -.40, -.28), BELT_Z + .065])
            return self.last.tolist()
        if alpha >= 1.:
            self.origin_velocity = self.velocity.copy()
            self.origin = self.last.copy()
            self.begin = t
            if self.phase == "approach":
                self.phase = "lower"
                pos = state["boxes"][self.box]
                self.target = np.array([pos[0] - .055, pos[1] - .015, BELT_Z + .04])
            elif self.phase == "lower":
                self.phase = "push"
                self.target = self.last.copy()
            elif self.phase == "push":
                self.phase = "retract"
                self.target = self.last + [-.04, 0, 0]
            elif self.phase == "retract":
                self.phase = "lift"
                self.target = self.last + [-.03, 0, .10]
            elif self.phase == "lift":
                # Keep clearance for the next item instead of spending another
                # full return/approach cycle while the belt continues moving.
                self.phase = "wait" if len(self.used) < len(state["spawned"]) else "return_home"
                self.target = HOME["r"].copy()
            else:
                self.phase = "wait"
        return self.last.tolist()
