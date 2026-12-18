"""Version 1 native Quest/OpenXR dataset. Vectors are right/up/back, xyzw quaternions."""
import csv
from dataclasses import dataclass
import numpy as np

DEVICES = ('hmd', 'left', 'right')
META = 'schema_version stream_id frame_seq unity_frame sync_generation pose_time_ns query_start_ns query_end_ns xr_time tracking_epoch reference_space session_state nominal_rate_hz scenario last_change_time_xr'.split()
FIELDS = 'result location_flags velocity_flags active px py pz qx qy qz qw vx vy vz wx wy wz'.split()
HEADER = META + [d+'_'+k for d in DEVICES for k in FIELDS]
# Basis change OpenXR -> the coordinates in /wheel_arm/vr_rigid_frame.
BASIS = np.array([[0.,0.,-1.],[-1.,0.,0.],[0.,1.,0.]])


@dataclass
class Device:
    pose: bool
    twist: bool
    p: np.ndarray
    q: np.ndarray
    v: np.ndarray
    w: np.ndarray


@dataclass
class Frame:
    seq: int
    ns: int
    epoch: int
    rate: float
    devices: dict


def read_frames(path):
    frames = []
    with open(path, newline='', encoding='utf-8-sig') as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames != HEADER:
            raise ValueError('expected Quest native v1 66-column header')
        stream_id = None
        for line, row in enumerate(reader, 2):
            try:
                if row['schema_version'] != '1' or row['reference_space'] != 'LOCAL_FLOOR':
                    raise ValueError('expected schema 1 LOCAL_FLOOR')
                if not row['stream_id'] or (stream_id is not None and stream_id != row['stream_id']):
                    raise ValueError('mixed or empty stream_id')
                stream_id = row['stream_id']
                seq, ns, epoch = (int(row[k]) for k in ('frame_seq','pose_time_ns','tracking_epoch'))
                rate = float(row['nominal_rate_hz'])
                if ns <= 0 or seq < 0 or epoch < 0 or not np.isfinite(rate) or rate <= 0:
                    raise ValueError('invalid frame sequence, time or nominal rate')
                if frames and (seq <= frames[-1].seq or ns <= frames[-1].ns or epoch < frames[-1].epoch):
                    raise ValueError('non-monotonic recording')
                devices = {}
                for d in DEVICES:
                    def field(k):
                        return row[d+'_'+k]
                    ok = int(field('result')) == 0 and int(field('active')) == 1
                    pose = ok and int(field('location_flags')) & 15 == 15
                    twist = ok and int(field('velocity_flags')) & 3 == 3
                    def vector(prefix, axes, valid):
                        if not valid:
                            return None
                        v = np.array([float(field(prefix+k)) for k in axes])
                        if not np.isfinite(v).all():
                            raise ValueError(d+' nonfinite valid '+prefix)
                        return v
                    q = vector('q','xyzw',pose)
                    if pose and abs(q@q-1.) >= 1e-4:
                        raise ValueError(d+' invalid quaternion')
                    devices[d] = Device(pose,twist,vector('p','xyz',pose),q,
                                        vector('v','xyz',twist),vector('w','xyz',twist))
                frames.append(Frame(seq,ns,epoch,rate,devices))
            except (TypeError,ValueError) as exc:
                raise ValueError('CSV line %d: %s' % (line,exc)) from exc
    if len(frames) < 2:
        raise ValueError('at least two frames required')
    return frames
