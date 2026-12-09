"""Causal, fixed-noise CV observers. No ROS, deadband, FIFO or motion gate.

Units: m, s, rad. q is continuous white-acceleration spectral density,
not an acceleration limit. Angular velocity and errors are world-expressed.
"""
import math
import numpy as np

# Production requires the target-Python native extension. The explicit Python
# backend is solely the offline numerical oracle.
import os
import importlib.util
import sysconfig
from pathlib import Path
_NUMERIC_BACKEND = os.environ.get('KUAVO_MAPPER_NUMERIC_BACKEND', 'native')
if _NUMERIC_BACKEND not in ('python', 'native'):
    raise ValueError('KUAVO_MAPPER_NUMERIC_BACKEND must be native or offline python')
_NATIVE = None
if _NUMERIC_BACKEND == 'native':
    _path = Path(__file__).with_name('_mapper_numeric_hands'+sysconfig.get_config_var('EXT_SUFFIX'))
    _spec = (importlib.util.spec_from_file_location('_mapper_numeric_hands', _path)
             if _path.is_file() else importlib.util.find_spec('_mapper_numeric_hands'))
    if _spec is None:
        raise ImportError('Mapper native extension is required; build and source wheel_arm_abs_vel for this Python')
    _NATIVE = importlib.util.module_from_spec(_spec)
    _spec.loader.exec_module(_NATIVE)
    if _NATIVE.api_version != 2:
        raise ImportError('rebuild Mapper native extension: expected ABI 2')


_I3 = np.eye(3)
_I6 = np.eye(6)
_QUADRATURE = ((.1127016653792583, 5/18), (.5, 4/9), (.8872983346207417, 5/18))


def skew(v):
    x, y, z = v
    return np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])


def exp_so3(v):
    a = float(np.linalg.norm(v)); V = skew(v)
    if a < 1e-6:
        return _I3 + (1-a*a/6)*V + (.5-a*a/24)*(V@V)
    return _I3 + math.sin(a)/a*V + (1-math.cos(a))/(a*a)*(V@V)


def left_jacobian(v):
    a = float(np.linalg.norm(v)); V = skew(v)
    if a < 1e-6:
        return _I3 + (.5-a*a/24)*V + (1/6-a*a/120)*(V@V)
    return _I3+(1-math.cos(a))/(a*a)*V+(a-math.sin(a))/(a*a*a)*(V@V)


def log_so3(R):
    a = math.acos(float(np.clip((np.trace(R)-1)*.5, -1., 1.)))
    vee = np.array([R[2, 1]-R[1, 2], R[0, 2]-R[2, 0], R[1, 0]-R[0, 1]])
    if a < 1e-6:
        return (.5+a*a/12)*vee
    if math.pi-a < 1e-5:
        values, vectors = np.linalg.eigh((R+R.T)*.5)
        axis = vectors[:, np.argmax(values)]
        if axis@vee < 0: axis = -axis
        return a*axis
    return a/(2*math.sin(a))*vee


def positive(value, name):
    value = float(value)
    if not math.isfinite(value) or value <= 0:
        raise ValueError(name + " must be finite and positive")
    return value


class PositionCV:
    """Identical independent axes: share one 2x2 covariance, not state."""
    def __init__(self, sigma=.003, q=.01, velocity_gain=.15):
        self.r = positive(sigma, 'position sigma')**2
        self.q = positive(q, 'position q')
        self.velocity_gain = positive(velocity_gain, 'velocity correction gain')
        self.x = None

    def update(self, z, dt=None):
        if self.x is None or dt is None:
            self.x = np.array([z, np.zeros(3)])
            self.P = np.diag([self.r, .25])
        elif _NATIVE is not None:
            self.x, self.P = _NATIVE.position_update(z, self.x, self.P, dt, self.r, self.q, self.velocity_gain)
        else:
            F = np.array([[1., dt], [0., 1.]])
            Q = self.q*np.array([[dt**3/3, dt*dt/2], [dt*dt/2, dt]])
            self.x = F@self.x
            self.P = F@self.P@F.T+Q
            K = self.P[:, 0]/(self.P[0, 0]+self.r)
            K[1] *= self.velocity_gain
            self.x += K[:, None]*(z-self.x[0])
            A = np.eye(2); A[:, 0] -= K
            self.P = A@self.P@A.T+self.r*np.outer(K, K)
            self.P = .5*(self.P+self.P.T)
        return self.x[0].copy(), self.x[1].copy()


class RotationCV:
    def __init__(self, sigma=.004, q=.35, velocity_gain=.6):
        self.r = positive(sigma, 'rotation sigma')**2
        self.q = positive(q, 'rotation q')
        self.velocity_gain = positive(velocity_gain, 'velocity correction gain')
        self.B = np.empty((6, 3)); self.B[3:] = _I3
        self.R = None

    def update(self, measured, dt=None):
        if _NATIVE is not None and self.R is not None and dt is not None:
            self.R, self.w, self.P = _NATIVE.rotation_update(
                measured, self.R, self.w, self.P, dt, self.r, self.q, self.velocity_gain)
            return self.R.copy(), self.w.copy()
        if self.R is None or dt is None:
            self.R = measured.copy(); self.w = np.zeros(3)
            self.P = np.diag([self.r]*3+[1.]*3)
        else:
            phi = self.w*dt
            E = exp_so3(phi)
            F = _I6.copy(); F[:3, :3] = E
            F[:3, 3:] = left_jacobian(phi)*dt
            # Integrate exp(Fc*s) G Qc G' exp(Fc*s)' with Gauss quadrature.
            # Fc = [[skew(w), I], [0, 0]] for spatial/left errors.
            Q = np.zeros((6, 6))
            for node, weight in _QUADRATURE:
                s = dt*node
                self.B[:3] = left_jacobian(self.w*s)*s
                Q += self.q*dt*weight*(self.B@self.B.T)
            self.R = E@self.R
            self.P = F@self.P@F.T+Q
            residual = log_so3(measured@self.R.T)
            K = np.linalg.solve(self.P[:3, :3]+self.r*_I3, self.P[:3, :]).T
            K[3:] *= self.velocity_gain
            correction = K@residual
            self.R = exp_so3(correction[:3])@self.R
            self.w += correction[3:]
            A = _I6.copy(); A[:, :3] -= K
            self.P = A@self.P@A.T+self.r*(K@K.T)
            reset = _I6.copy(); reset[:3, :3] = left_jacobian(correction[:3])
            self.P = reset@self.P@reset.T
            self.P = .5*(self.P+self.P.T)
        return self.R.copy(), self.w.copy()


class HandTargetCV:
    """Two mapped TCP observers; elbows have only a first-order geometry filter.

    Velocity gains scale measurement correction; Joseph covariance uses the
    same gain. Published twist is the velocity state, without output scaling.
    """
    def __init__(self, sigma_p=.003, q_p=.01, velocity_gain=.15,
                 sigma_r=.004, q_r=.35, angular_gain=.6, elbow_tau=.040):
        self.position_parameters = (sigma_p, q_p, velocity_gain)
        self.rotation_parameters = (sigma_r, q_r, angular_gain)
        self.elbow_tau = positive(elbow_tau, 'elbow time constant')
        self.reset()

    def reset(self):
        self.key = None
        self.positions = {}
        self.rotations = {}
        self.elbows = {}
        self.last_observation_stamp = {}
        self.last_elbow_stamp = {}

    def bind(self, key):
        """Called only after source/identity admission; a real contract change."""
        if key != self.key:
            self.reset()
            self.key = key

    def smooth_elbow(self, side, position, stamp):
        previous = self.last_elbow_stamp.get(side)
        if previous is not None and stamp <= previous:
            return self.elbows[side]
        if previous is None:
            self.elbows[side] = position.copy()
        else:
            alpha = -math.expm1(-(stamp - previous) / self.elbow_tau)
            self.elbows[side] += alpha * (position - self.elbows[side])
        self.last_elbow_stamp[side] = stamp
        return self.elbows[side]

    def update(self, side, position, rotation, stamp):
        previous = self.last_observation_stamp.get(side)
        if previous is not None and stamp <= previous:
            return (self.positions[side].x[0].copy(), self.rotations[side].R.copy(),
                    self.positions[side].x[1].copy(), self.rotations[side].w.copy())
        if previous is None:
            self.positions[side] = PositionCV(*self.position_parameters)
            self.rotations[side] = RotationCV(*self.rotation_parameters)
        dt = None if previous is None else stamp - previous
        p, v = self.positions[side].update(position, dt)
        R, w = self.rotations[side].update(rotation, dt)
        self.last_observation_stamp[side] = stamp
        return p, R, v, w


# Skeleton observation and mapping derivative aligned with test 7ea9a70d0.

def _geodesic_mean_so3(rotations):
    """Single-step tangent-space geodesic mean around the latest rotation."""
    if len(rotations) == 1:
        return rotations[0].copy()
    R_ref = rotations[-1]
    acc = np.zeros(3)
    for R_i in rotations:
        acc += log_so3(R_i @ R_ref.T)
    return exp_so3(acc / len(rotations)) @ R_ref


class TrunkRateSync:
    """Causal 30 Hz trunk notch + matched 120 Hz limb group-delay alignment.

    Quest3 IOBT updates trunk bones (Chest=23, Shoulders=0,2) at ~30 Hz (every
    4th frame of the 120 Hz stream) while controllers/elbows (1,3,4,5) update
    at 120 Hz. Averaging trunk bones over a 4-frame window puts exact zeros at
    30 Hz and 60 Hz with 1.5-frame (12.5 ms) group delay; delaying limb bones
    by the identical (N-1)/2 frames cancels steady-state phase offset during
    fast waist rotations. A causal SO(3) rate clamp on Chest suppresses missed-
    tick catchup teleports before the boxcar and Kalman observer see them.
    """
    trunk_bones = (0, 2, 23)
    limb_bones = (1, 3, 4, 5)

    def __init__(self, window=4, chest_max_rate_rad_s=3.5, adaptive_limb_delay=True,
                 chest_rate_low_rad_s=0.30, chest_rate_high_rad_s=0.70,
                 attack_tau_s=0.05, release_tau_s=0.30):
        self.window = int(window)
        if self.window < 1:
            raise ValueError('trunk sync window must be >= 1')
        self.chest_max_rate = (None if chest_max_rate_rad_s is None
                               else positive(chest_max_rate_rad_s, 'chest_max_rate'))
        self.adaptive_limb_delay = bool(adaptive_limb_delay)
        self.chest_rate_low = float(chest_rate_low_rad_s)
        self.chest_rate_high = float(chest_rate_high_rad_s)
        if self.chest_rate_high <= self.chest_rate_low:
            raise ValueError('chest_rate_high_rad_s must exceed chest_rate_low_rad_s')
        self.attack_tau = positive(attack_tau_s, 'attack_tau_s')
        self.release_tau = positive(release_tau_s, 'release_tau_s')
        self.reset()

    def reset(self):
        self.pos_hist = {}
        self.rot_hist = {}
        self.chest_clamped_R = None
        self.chest_rate_env = 0.0
        self.limb_delay_blend = 0.0 if self.adaptive_limb_delay else 1.0

    def drop(self, bone_idx):
        self.pos_hist.pop(bone_idx, None)
        self.rot_hist.pop(bone_idx, None)

    def filter_frame(self, transforms, indices, dt):
        if self.window <= 1:
            return transforms
        out = {}
        win = self.window
        # First update histories and trunk bones so chest rotation rate is current
        # before deciding adaptive limb delay for this frame.
        ordered = [i for i in indices if i == 23] + [i for i in indices if i != 23]
        for i in ordered:
            T = transforms[i]
            p = T[:3, 3].copy()
            R_in = T[:3, :3].copy()
            if i == 23:
                if self.chest_clamped_R is not None and dt is not None and self.chest_max_rate is not None:
                    rv = log_so3(R_in @ self.chest_clamped_R.T)
                    ang = float(np.linalg.norm(rv))
                    max_ang = self.chest_max_rate * dt
                    if ang > max_ang and ang > 1e-9:
                        R_in = exp_so3(rv * (max_ang / ang)) @ self.chest_clamped_R
                self.chest_clamped_R = R_in.copy()
            ph = self.pos_hist.setdefault(i, [])
            ph.append(p)
            if len(ph) > win:
                del ph[0]
            if i in (4, 5, 23):
                rh = self.rot_hist.setdefault(i, [])
                rh.append(R_in)
                if len(rh) > win:
                    del rh[0]
            if i == 23:
                if self.adaptive_limb_delay:
                    rh23 = self.rot_hist[23]
                    if len(rh23) >= 2 and dt is not None and dt > 1e-6:
                        span = (len(rh23) - 1) * dt
                        w_win = float(np.linalg.norm(log_so3(rh23[-1] @ rh23[0].T))) / span
                        tau = self.attack_tau if w_win > self.chest_rate_env else self.release_tau
                        a_env = 1.0 - math.exp(-dt / tau)
                        self.chest_rate_env += a_env * (w_win - self.chest_rate_env)
                    u = min(1.0, max(0.0, (self.chest_rate_env - self.chest_rate_low)
                                     / (self.chest_rate_high - self.chest_rate_low)))
                    self.limb_delay_blend = u * u * (3.0 - 2.0 * u)
                else:
                    self.limb_delay_blend = 1.0
            if i in self.trunk_bones:
                p_out = np.mean(ph, axis=0)
                R_out = _geodesic_mean_so3(self.rot_hist[i]) if i == 23 else R_in
            elif i in self.limb_bones:
                L = len(ph)
                # 0.0 frames delay when chest is quiet (0 ms latency!); smoothly
                # ramps to 0.5*(L-1) frames only during active waist rotation.
                pos_f = (L - 1) - self.limb_delay_blend * 0.5 * (L - 1)
                i0 = int(math.floor(pos_f))
                i1 = min(L - 1, i0 + 1)
                alpha = pos_f - i0
                p_out = (1.0 - alpha) * ph[i0] + alpha * ph[i1]
                if i in (4, 5):
                    rh = self.rot_hist[i]
                    if i0 == i1 or alpha <= 1e-12:
                        R_out = rh[i0].copy()
                    else:
                        rv = log_so3(rh[i1] @ rh[i0].T)
                        R_out = exp_so3(alpha * rv) @ rh[i0]
                else:
                    R_out = R_in
            else:
                p_out, R_out = p, R_in
            T_out = np.eye(4)
            T_out[:3, :3] = R_out
            T_out[:3, 3] = p_out
            out[i] = T_out
        return out


class SkeletonCV:
    """One observation epoch for the geometry dependency group.

    By default equal values at a new stamp remain observations. Optional Quest
    sample-hold windows predict repeated channels without repeated corrections,
    with bounded stationary refresh. Never predict across reset/gap/source.
    """
    indices = (0, 1, 2, 3, 4, 5, 22, 23)
    rotating = (4, 5, 23)

    def __init__(self, sigma_p=.001, q_p=.2, sigma_r=.003, q_r=1.8, max_gap=.1,
                 hand_q_r=None, chest_sample_hold_seconds=0.,
                 position_sample_hold_seconds=0., trunk_sync_window=1,
                 chest_max_rate_rad_s=3.5, chest_sigma_r=None):
        self.parameters = (positive(sigma_p, 'sigma_p'), positive(q_p, 'q_p'),
                           positive(sigma_r, 'sigma_r'), positive(q_r, 'q_r'))
        # None preserves the legacy API; the ROS mapper explicitly selects
        # the palm noise. Chest and both palms share the same timestamp.
        self.hand_q_r = None if hand_q_r is None else positive(hand_q_r, 'hand_q_r')
        self.chest_sigma_r = None if chest_sigma_r is None else positive(chest_sigma_r, 'chest_sigma_r')
        self.max_gap = positive(max_gap, 'max_gap')
        self.trunk_sync = (TrunkRateSync(trunk_sync_window, chest_max_rate_rad_s)
                           if int(trunk_sync_window) > 1 else None)
        self.chest_sample_hold_seconds = float(chest_sample_hold_seconds)
        if (not math.isfinite(self.chest_sample_hold_seconds) or
                not 0. <= self.chest_sample_hold_seconds <= self.max_gap):
            raise ValueError('chest sample hold must be between zero and max_gap')
        self.position_sample_hold_seconds = float(position_sample_hold_seconds)
        if (not math.isfinite(self.position_sample_hold_seconds) or
                not 0. <= self.position_sample_hold_seconds <= self.max_gap):
            raise ValueError('position sample hold must be between zero and max_gap')
        self.reset()

    def reset(self):
        self.stamp = None; self.key = None; self.states = {}
        self.positions = {}; self.rotations = {}; self.updates = 0
        self.chest_rotation_stamp = None
        self.chest_rotation_measurement = None
        self.position_stamps = {}
        self.position_measurements = {}
        if self.trunk_sync is not None:
            self.trunk_sync.reset()

    def update(self, transforms, stamp, key, optional_missing=()):
        if not math.isfinite(stamp): raise ValueError('invalid source stamp')
        if self.key == key and self.stamp is not None and stamp == self.stamp:
            return self.states
        dt = None if self.stamp is None else stamp-self.stamp
        if self.key != key or dt is None or dt <= 0 or dt > self.max_gap:
            self.reset(); dt = None
        sp, qp, sr, qr = self.parameters
        indices = self.indices
        if optional_missing:
            if not set(optional_missing).issubset((0, 1, 2, 3)):
                raise ValueError('Only elbow hint bones may be optional')
            indices = tuple(i for i in self.indices if i not in optional_missing)
            for i in optional_missing:
                self.positions.pop(i, None)
                self.states.pop(i, None)
                self.position_stamps.pop(i, None)
                self.position_measurements.pop(i, None)
                if self.trunk_sync is not None:
                    self.trunk_sync.drop(i)
        # Validate all required geometry before committing any estimator.
        for i in indices:
            if not np.isfinite(transforms[i]).all(): raise ValueError('invalid skeleton')
        synced = (self.trunk_sync.filter_frame(transforms, indices, dt)
                  if self.trunk_sync is not None else transforms)
        for i in indices:
            if i not in self.positions: self.positions[i] = PositionCV(sp, qp, velocity_gain=1.0)
            measurement = synced[i][:3, 3]
            if self.position_sample_hold_seconds > 0.:
                observer = self.positions[i]
                age = 0. if i not in self.position_stamps else stamp-self.position_stamps[i]
                held = (dt is not None and i in self.position_measurements
                        and np.max(np.abs(measurement-self.position_measurements[i])) <= 1.e-12
                        and age < self.position_sample_hold_seconds)
                if held:
                    v = observer.x[1].copy()
                    p = observer.x[0]+v*age
                else:
                    p, v = observer.update(measurement, None if dt is None else age)
                    self.position_measurements[i] = measurement.copy()
                    self.position_stamps[i] = stamp
            else:
                p, v = self.positions[i].update(measurement, dt)
            R = synced[i][:3, :3]; w = np.zeros(3)
            if i in self.rotating:
                rotation_q = self.hand_q_r if i in (4, 5) and self.hand_q_r is not None else qr
                rotation_s = self.chest_sigma_r if i == 23 and self.chest_sigma_r is not None else sr
                if i not in self.rotations: self.rotations[i] = RotationCV(rotation_s, rotation_q, velocity_gain=1.0)
                if i == 23 and self.chest_sample_hold_seconds > 0.:
                    age = (0. if self.chest_rotation_stamp is None else
                           stamp-self.chest_rotation_stamp)
                    held = (dt is not None and self.chest_rotation_measurement is not None
                            and np.max(np.abs(R-self.chest_rotation_measurement)) <= 1.e-12
                            and age < self.chest_sample_hold_seconds)
                    observer = self.rotations[i]
                    if held:
                        w = observer.w.copy()
                        R = exp_so3(w*age)@observer.R
                    else:
                        measurement_R = R.copy()
                        R, w = observer.update(R, None if dt is None else age)
                        self.chest_rotation_stamp = stamp
                        self.chest_rotation_measurement = measurement_R
                else:
                    R, w = self.rotations[i].update(R, dt)
            if self.trunk_sync is not None and i in self.trunk_sync.trunk_bones and dt is not None:
                lead = (1.0 - 0.5 * self.trunk_sync.limb_delay_blend) * (self.trunk_sync.window - 1) * dt
                p = p + lead * v
                if i == 23:
                    R = exp_so3(w * lead) @ R
            T = np.eye(4); T[:3, :3] = R; T[:3, 3] = p
            self.states[i] = (T, v, w)
        self.stamp = stamp; self.key = key; self.updates += 1
        return self.states


def direction_rate(d, dv):
    length = np.linalg.norm(d)
    if length < 1e-6: raise ValueError('unresolved bone direction')
    n = d/length
    return (dv-n*(n@dv))/length


def mapped_rates(chest, shoulder, elbow, palm, axes, upper_length,
                 lower_length, source_rotation, tool_offset,
                 source_wrist_offset=None, wrist_rotation=None):
    """Derivative of the existing normalized-bone mapping, no differencing.

    Optional offsets support WRIST_CONSISTENT_6D as well as legacy TCP.
    Fixed right-multiplied palm calibration leaves spatial omega unchanged.
    """
    C, _, wc = chest; S, vs, _ = shoulder; E, ve, _ = elbow; H, vh, wh = palm
    remove = axes@C[:3, :3].T
    d = E[:3, 3]-S[:3, 3]
    edot = upper_length*(remove@direction_rate(d, ve-vs)-np.cross(remove@wc, remove@(d/np.linalg.norm(d))))
    end = H[:3, 3].copy(); vend = vh.copy()
    if source_wrist_offset is not None:
        offset = source_rotation@source_wrist_offset
        end += offset; vend += np.cross(wh, offset)
    d = end-E[:3, 3]
    v = edot+lower_length*(remove@direction_rate(d, vend-ve)-np.cross(remove@wc, remove@(d/np.linalg.norm(d))))
    omega = remove@(wh-wc)
    mapped_rotation = remove@source_rotation
    if wrist_rotation is not None: mapped_rotation = mapped_rotation@wrist_rotation
    v += np.cross(omega, mapped_rotation@tool_offset)
    return v, omega, edot
