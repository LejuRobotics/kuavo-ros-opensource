"""Readiness and closed-BAG checks; never synthesize or rewrite recorded samples."""
import math
import threading
import time

CAMERAS = tuple('/cam_' + side + '/color/image_raw/compressed' for side in ('h', 'l', 'r'))
INFOS = tuple(topic.replace('/image_raw/compressed', '/camera_info') for topic in CAMERAS)
from .gripper import GRIPPER_NAMES, GRIPPER_FRAME, DEXHAND_FRAME
from .errors import BagAuditError

STATE_TOPICS = ('/joint_cmd', '/joint_states', '/sensors_data_raw', '/kuavo_arm_traj',
                '/gripper/state', '/gripper/command', '/dexhand/state', '/dexhand/commanded_position', '/control_robot_hand_position')
FRESH_SECONDS = .5


def validate_message(topic, msg, joints=30):
    """Optional fields remain optional; check the data actually used by this task."""
    if not msg.header.stamp.to_nsec():
        raise ValueError(topic + ': zero acquisition timestamp')
    arrays = []
    if topic in CAMERAS:
        if 'jpeg' not in msg.format or not msg.data.startswith(b'\xff\xd8') or not msg.header.frame_id:
            raise ValueError(topic + ': invalid JPEG/frame')
    elif topic in INFOS:
        if (msg.width, msg.height) != (640, 480) or msg.K[0] <= 0 or msg.K[4] <= 0:
            raise ValueError(topic + ': invalid camera calibration')
        arrays = [(msg.K, 9), (msg.P, 12)]
    elif topic == '/joint_cmd':
        arrays = [(getattr(msg, key), joints) for key in (
            'joint_q', 'joint_v', 'tau', 'tau_max', 'tau_ratio', 'joint_kp', 'joint_kd', 'control_modes')]
        if (msg.header.frame_id != 'competition_final_tau_v1' or any(msg.joint_kp) or
                any(msg.joint_kd) or any(mode != 2 for mode in msg.control_modes)):
            raise ValueError(topic + ': not final torque')
        if any(abs(tau) > limit + 1e-9 for tau, limit in zip(msg.tau, msg.tau_max)):
            raise ValueError(topic + ': torque exceeds limit')
    elif topic == '/joint_states':
        arrays = [(getattr(msg, key), joints) for key in ('position', 'velocity', 'effort')]
        if len(msg.name) != joints:
            raise ValueError(topic + ': missing joint names')
    elif topic in ('/gripper/state', '/gripper/command'):
        maximum = .8 if topic == '/gripper/state' else 255.
        arrays = [(msg.position, 2)]
        if (list(msg.name) != GRIPPER_NAMES or msg.header.frame_id != GRIPPER_FRAME or
                any(value < 0 or value > maximum for value in msg.position) or msg.velocity or msg.effort):
            raise ValueError(topic + ': invalid rq2f85 compatibility encoding')
    elif topic == '/control_robot_hand_position':
        arrays = [(msg.left_hand_position, 6), (msg.right_hand_position, 6)]
        if (msg.header.frame_id != DEXHAND_FRAME or
                any(v < 0 or v > 100 for values, _ in arrays for v in values)):
            raise ValueError(topic + ': not a validated 12-channel hand target')
    elif topic.startswith('/dexhand/'):
        names = [s+'_'+f for s in 'lr' for f in ('thumb','thumb_aux','index','middle','ring','pinky')]
        if list(msg.name) != names or any(v < 0 or v > 100 for v in msg.position):
            raise ValueError(topic + ': invalid Inspire hand channels')
        arrays = [(msg.position,12)]
    elif topic == '/kuavo_arm_traj':
        arrays = [(msg.position, 14)]
    elif topic == '/sensors_data_raw':
        arrays = [(getattr(msg.joint_data, key), 28) for key in ('joint_q', 'joint_v', 'joint_vd', 'joint_torque')]
        q = msg.imu_data.quat
        arrays.append(([q.x, q.y, q.z, q.w], 4))
        if abs(sum(v*v for v in (q.x, q.y, q.z, q.w)) - 1.) > .02:
            raise ValueError(topic + ': IMU quaternion is not normalized')
        for key in ('acc', 'free_acc', 'gyro'):
            vector = getattr(msg.imu_data, key)
            arrays.append(([vector.x, vector.y, vector.z], 3))
    if any(len(values) != size or not all(math.isfinite(x) for x in values) for values, size in arrays):
        raise ValueError(topic + ': invalid dimensions/nonfinite data')


class RecordingReadiness:
    def __init__(self, topics):
        import rospy
        import tf2_ros
        from kuavo_msgs.msg import jointCmd, sensorsData, robotHandPosition
        from sensor_msgs.msg import JointState, CompressedImage, CameraInfo
        types = dict(zip(STATE_TOPICS, (jointCmd, JointState, sensorsData, JointState, JointState, JointState, JointState, JointState, robotHandPosition)))
        types.update({t: CompressedImage for t in CAMERAS})
        types.update({t: CameraInfo for t in INFOS})
        self.required = set(topics) & set(types)
        self.joints = 48 if "/dexhand/state" in topics else 30
        self.latest = {}
        self.lock = threading.Lock()
        self.buffer = tf2_ros.Buffer(debug=False)
        self.listener = tf2_ros.TransformListener(self.buffer)
        self.subscriptions = [rospy.Subscriber(t, types[t], self.receive, callback_args=t, queue_size=1)
                              for t in self.required]

    def receive(self, msg, topic):
        try:
            validate_message(topic, msg, self.joints)
            error = None
        except ValueError as exception:
            error = str(exception)
        with self.lock:
            self.latest[topic] = (time.monotonic(), msg, error)

    def wait(self, connected_at, deadline, check):
        import rospy
        while True:
            check()
            now = rospy.Time.now().to_sec()
            with self.lock:
                latest = dict(self.latest)
            missing = []
            for topic in sorted(self.required):
                item = latest.get(topic)
                if item is None or item[0] < connected_at:
                    missing.append(topic + ': no new message after recorder connection')
                elif item[2]:
                    missing.append(item[2])
                elif not -.05 <= now - item[1].header.stamp.to_sec() <= FRESH_SECONDS:
                    missing.append(topic + ': stale/future timestamp')
            for camera, info in zip(CAMERAS, INFOS):
                if camera not in latest or info not in latest:
                    continue
                image, calibration = latest[camera][1], latest[info][1]
                if (image.header.stamp != calibration.header.stamp or
                        image.header.frame_id != calibration.header.frame_id):
                    missing.append(camera + ': image/calibration not paired yet')
                for target in ('base_link', 'odom'):
                    if not self.buffer.can_transform(target, image.header.frame_id, image.header.stamp):
                        missing.append(camera + ': TF unavailable at image time -> ' + target)
            if not missing:
                return
            if time.monotonic() >= deadline:
                raise RuntimeError('录包数据未就绪: ' + '; '.join(missing))
            time.sleep(.02)

    def close(self):
        for subscription in self.subscriptions:
            subscription.unregister()
        self.listener.unregister()


def audit_bag(bag, topics, started_ns, ended_ns):
    """Validate file contents, including pre-action coverage and task-window TF."""
    import rospy
    import tf2_ros
    for topic in topics:
        if bag.get_message_count(topic_filters=[topic]) == 0:
            raise BagAuditError('BAG 缺少话题: ' + topic)
    required = set(topics) & set(STATE_TOPICS + CAMERAS + INFOS)
    stats, frames, parents = {}, {t: {} for t in CAMERAS + INFOS}, {}
    duration = bag.get_end_time() - bag.get_start_time() + 2
    buffer = tf2_ros.Buffer(cache_time=rospy.Duration.from_sec(duration), debug=False)
    for topic, msg, recorded in bag.read_messages(topics=list(required | {'/tf', '/tf_static'})):
        if topic in ('/tf', '/tf_static'):
            for transform in msg.transforms:
                child, parent = transform.child_frame_id, transform.header.frame_id
                if child in parents and parents[child] != parent:
                    raise BagAuditError('BAG TF 多父节点: ' + child)
                parents[child] = parent
                chain, node = set(), child
                while node in parents:
                    if node in chain:
                        raise BagAuditError('BAG TF 存在环路: ' + child)
                    chain.add(node)
                    node = parents[node]
                setter = buffer.set_transform_static if topic == '/tf_static' else buffer.set_transform
                # rosbag generates message classes dynamically; tf2 expects the
                # installed geometry classes for these two nested values.
                from geometry_msgs.msg import Vector3, Quaternion
                xyz, q = transform.transform.translation, transform.transform.rotation
                transform.transform.translation = Vector3(xyz.x, xyz.y, xyz.z)
                transform.transform.rotation = Quaternion(q.x, q.y, q.z, q.w)
                setter(transform, 'bag')
            continue
        try:
            validate_message(topic, msg, 48 if "/dexhand/state" in topics else 30)
        except ValueError as error:
            raise BagAuditError(str(error), dict(topic=topic)) from error
        stamp = msg.header.stamp.to_nsec()
        stat = stats.setdefault(topic, dict(count=0, first_stamp_ns=stamp, last_stamp_ns=stamp,
            first_record_ns=recorded.to_nsec(), max_gap_ns=0, sequence_gaps=0, gap_examples=[], previous_seq=msg.header.seq))
        delta = stamp - stat['last_stamp_ns']
        if delta < 0:
            raise BagAuditError('BAG 时间戳倒退: ' + topic)
        if stat['count']:
            gap = (msg.header.seq - stat['previous_seq']) % (2**32)
            if gap > 1:
                stat['sequence_gaps'] += gap - 1
                if len(stat['gap_examples']) < 20:
                    previous_stamp = stat['last_stamp_ns']
                    phase = ("before_task" if stamp < started_ns else
                             "after_task" if previous_stamp > ended_ns else "task_or_boundary")
                    stat['gap_examples'].append(dict(
                        previous_seq=stat['previous_seq'], next_seq=msg.header.seq,
                        missing=gap-1, previous_stamp_ns=previous_stamp,
                        next_stamp_ns=stamp, recorded_ns=recorded.to_nsec(), phase=phase))
        stat['max_gap_ns'] = max(stat['max_gap_ns'], delta)
        stat['previous_seq'], stat['last_stamp_ns'] = msg.header.seq, stamp
        stat['count'] += 1
        if topic in frames:
            frames[topic][stamp] = msg.header.frame_id
    for topic in sorted(required):
        stat = stats[topic]
        del stat['previous_seq']
        if stat['first_record_ns'] > started_ns or stat['first_stamp_ns'] > started_ns:
            raise BagAuditError('BAG 任务开始前缺少数据: {} (首条采样 {:+.3f}s, 首条写入 {:+.3f}s)'.format(
                topic, (stat['first_stamp_ns'] - started_ns) / 1e9, (stat['first_record_ns'] - started_ns) / 1e9))
        if stat['last_stamp_ns'] < ended_ns - int(FRESH_SECONDS * 1e9) or stat['max_gap_ns'] > int(FRESH_SECONDS * 1e9):
            raise BagAuditError('BAG 数据中断超过 0.5 秒: ' + topic)
        if stat['sequence_gaps']:
            raise BagAuditError('BAG 消息序号存在缺口: {} ({})'.format(topic, stat['sequence_gaps']),
                                dict(topic=topic, topics=stats))
    image_sets = []
    tf_checks = 0
    for camera, info in zip(CAMERAS, INFOS):
        if camera not in required:
            continue
        stamps = {stamp for stamp in frames[camera] if started_ns <= stamp <= ended_ns}
        if not stamps:
            raise BagAuditError('BAG 任务期间没有相机帧: ' + camera)
        image_sets.append(stamps)
        for stamp in stamps:
            frame = frames[camera][stamp]
            if frames[info].get(stamp) != frame:
                raise BagAuditError('BAG 图像缺少匹配内参: ' + camera)
            for target in ('base_link', 'odom'):
                try:
                    buffer.lookup_transform(target, frame, rospy.Time(stamp // 10**9, stamp % 10**9))
                except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                        tf2_ros.ExtrapolationException) as error:
                    raise BagAuditError("BAG 图像时间处 TF 不可用: " + str(error),
                                        dict(topic=camera, stamp_ns=stamp, target=target)) from error
                tf_checks += 1
    if image_sets and any(stamps != image_sets[0] for stamps in image_sets[1:]):
        raise BagAuditError('BAG 三路图像帧时间戳不齐备')
    return dict(topics=stats, tf_lookups=tf_checks, status='passed')


if __name__ == '__main__':
    import json
    import sys
    import rosbag
    path, started, ended, *topics = sys.argv[1:]
    started, ended = int(started), int(ended)
    try:
        with rosbag.Bag(path) as bag:
            audit = audit_bag(bag, topics, started, ended)
            metadata = dict(schema_version=1, task_start_ros_ns=started, task_end_ros_ns=ended,
                bag_start_ros_ns=round(bag.get_start_time() * 1e9),
                alignment_clock="header.stamp", sensor_time_clock="epoch + physics steps * timestep",
                audit=audit)
        print(json.dumps(metadata))
    except BagAuditError as error:
        print(json.dumps(dict(status="rejected", error=str(error), details=error.details)), flush=True)
        sys.exit(2)
    except Exception as error:
        import traceback
        traceback.print_exc(file=sys.stderr)
        print(str(error), flush=True)
        sys.exit(1)
