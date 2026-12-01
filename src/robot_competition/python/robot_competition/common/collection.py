"""Finalize bags only after rosbag exits and the task succeeds."""
import errno
import fcntl
import json
import os
import re
from pathlib import Path
import shutil
import signal
import subprocess
import threading
import tempfile
import sys
import time

from .score_store import timestamp, atomic_write, print_score
from .seeds import MAX_SEED, seed_value
from .errors import BagRecordingError


RECORDING_DIAGNOSTICS = Path(__file__).resolve().parents[5] / ".competition/recording-failures"


def check_recording_storage(directory):
    """Exercise the same filesystem before retrying a failed recording."""
    directory = Path(directory)
    if shutil.disk_usage(directory).free < 1024 ** 3:
        raise OSError(errno.ENOSPC, "采集磁盘可用空间不足 1 GiB，停止采集", str(directory))
    with tempfile.TemporaryDirectory(prefix=".recording-check-", dir=directory) as probe:
        source = Path(probe) / "write"
        with source.open("xb") as stream:
            stream.write(b"recording storage check")
            stream.flush()
            os.fsync(stream.fileno())
        target = source.with_name("closed")
        source.rename(target)
        if target.read_bytes() != b"recording storage check":
            raise OSError(errno.EIO, "采集磁盘读写校验失败", str(directory))


def read_bag_seeds(directory):
    path = Path(directory) / "bag_seeds.json"
    if not path.exists():
        return {}
    try:
        mapping = json.loads(path.read_text())
    except ValueError as error:
        raise ValueError("无法读取 BAG 种子映射 {}: {}".format(path, error)) from error
    if not isinstance(mapping, dict) or any(
            not isinstance(key, str) or type(value) is not int or not 0 <= value <= MAX_SEED
            for key, value in mapping.items()):
        raise ValueError("BAG 种子映射格式错误: " + str(path))
    return mapping


def migrate_bag_seeds(root):
    """Split the legacy manifest while the caller holds the shared root lock."""
    legacy = root / "bag_seeds.json"
    if not legacy.exists():
        return
    backup = root / "bag_seeds.json.bak"
    if backup.exists():
        raise ValueError("旧种子映射备份已存在，拒绝覆盖: " + str(backup))
    grouped = {}
    for key, seed in read_bag_seeds(root).items():
        if not re.fullmatch(r"task[1-9][0-9]*/[^/]+\.bag", key):
            raise ValueError("旧 BAG 种子映射路径格式错误: " + key)
        task, name = key.split("/")
        grouped.setdefault(task, {})[name] = seed
    # Validate every destination before writing any task's manifest.
    merged = {}
    for task, entries in grouped.items():
        mapping = read_bag_seeds(root / task)
        for name, seed in entries.items():
            if name in mapping and mapping[name] != seed:
                raise ValueError("BAG 种子映射冲突: {}/{}".format(task, name))
        mapping.update(entries)
        merged[task] = mapping
    for task, mapping in merged.items():
        atomic_write(root / task / "bag_seeds.json", json.dumps(mapping, indent=2) + "\n")
    for task, mapping in merged.items():
        if read_bag_seeds(root / task) != mapping:
            raise RuntimeError("迁移后的 BAG 种子映射校验失败: " + task)
    legacy.rename(backup)


def prepare_bag_seeds(root, task_id):
    root = Path(root)
    root.mkdir(parents=True, exist_ok=True)
    with (root / ".bag_seeds.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        migrate_bag_seeds(root)
        read_bag_seeds(root / ("task" + str(task_id)))


class Recorder:
    def __init__(self, root, task_id, topics, guard, log, seed):
        if not topics:
            raise ValueError("任务未配置录制话题")
        self.seed = seed_value(seed)
        self.directory = Path(root) / ("task" + str(task_id))
        self.directory.mkdir(parents=True, exist_ok=True)
        stamp = timestamp()
        self.node_name = "/competition_recorder_" + stamp
        self.final = None
        self.temporary = self.directory / ("." + stamp + ".partial.bag")
        self.topics, self.guard, self.log = topics, guard, log
        self.process = None
        self.subscription = None
        self.saved = False
        self.task_started_ns = None
        self.task_ended_ns = None
        self.readiness = None
        self.log_offset = log.tell() if log is not None else 0
        self.diagnostic = RECORDING_DIAGNOSTICS / self.directory.name / (stamp + ".json")

    def __enter__(self):
        import rospy
        from std_msgs.msg import String
        ready = threading.Event()
        def began(message):
            if Path(message.data) == self.temporary:
                ready.set()
        self.subscription = rospy.Subscriber("/begin_write", String, began, queue_size=1)
        try:
            from .recording_data import RecordingReadiness, STATE_TOPICS, CAMERAS, INFOS
            if set(self.topics) & set(STATE_TOPICS + CAMERAS + INFOS):
                self.readiness = RecordingReadiness(self.topics)
            check_recording_storage(self.directory)
            import roslib.packages
            executables = roslib.packages.find_node("rosbag", "record")
            if not executables:
                raise RuntimeError("找不到 rosbag/record，请检查 ROS 安装")
            # The rosbag Python CLI can exit on SIGINT before its child flushes.
            # Own the actual writer so wait() covers close/index/rename and its exit code.
            self.process = self.guard.add(subprocess.Popen(
                [executables[0], "--publish", "--tcpnodelay", "-O", str(self.temporary), *self.topics, "__name:=" + self.node_name.lstrip("/")],
                stdout=self.log, stderr=subprocess.STDOUT, start_new_session=True),
                graceful=True, process_group=True)
            deadline = time.monotonic() + 15
            while not ready.wait(0.05):
                self.check()
                if time.monotonic() >= deadline:
                    raise RuntimeError("rosbag 未确认开始录制")
            # begin_write only confirms the file. Wait for all requested inputs,
            # then require fresh data and image-time TF from the live publishers.
            required = set(self.topics) if self.readiness else set()
            if required:
                import rosgraph
                from xmlrpc.client import ServerProxy
                from .model_master import _ProbeTransport
                uri = rosgraph.Master(rospy.get_name()).lookupNode(self.node_name)
                with ServerProxy(uri, transport=_ProbeTransport()) as recorder:
                    while True:
                        self.check()
                        code, _, connections = recorder.getBusInfo(rospy.get_name())
                        connected = {entry[4] for entry in connections if entry[2] == "i" and entry[5]}
                        if code == 1 and required <= connected:
                            break
                        if time.monotonic() >= deadline:
                            raise RuntimeError("rosbag 订阅连接未就绪: " + ", ".join(sorted(required - connected)))
                        time.sleep(.02)
                    # roscpp subscriber statistics expose messages received by the
                    # recorder itself. Require growth after handshakes, so a
                    # separate monitoring subscriber cannot unlock action early.
                    def received_messages():
                        statistics = recorder.getBusStats(rospy.get_name())
                        # Noetic roscpp returns [publish_stats, subscribe_stats],
                        # with each connection [id, bytes, messages, drops, ...].
                        return {topic: sum(connection[2] for connection in connections)
                                for topic, connections in statistics[1]}
                    before = received_messages()
                    streams = required - {"/tf_static"}
                    while True:
                        self.check()
                        current = received_messages()
                        missing = {topic for topic in streams
                                   if current.get(topic, 0) <= before.get(topic, 0)}
                        if not missing:
                            break
                        if time.monotonic() >= deadline:
                            raise RuntimeError("rosbag 尚未收到数据: " + ", ".join(sorted(missing)))
                        time.sleep(.02)
            if self.readiness:
                connected_at = time.monotonic()
                self.readiness.wait(connected_at, deadline, self.check)
                # Separate subscriber callbacks can precede rosbag's callback.
                # Record several genuine holding frames before starting the task;
                # the closed-file audit is still authoritative, not this delay.
                prefix_end = time.monotonic() + .1
                while time.monotonic() < prefix_end:
                    self.check()
                    time.sleep(.02)
                self.readiness.wait(connected_at, deadline, self.check)
                self.readiness.close()
                self.readiness = None
                print("录包就绪：真实等待数据已齐备，相机 TF 可查询；准备开始任务。", flush=True)
            return self
        except BaseException:
            self.__exit__(*sys.exc_info())
            raise

    def mark_task_start(self):
        import rospy
        self.task_started_ns = rospy.Time.now().to_nsec()

    def mark_task_end(self):
        import rospy
        self.task_ended_ns = rospy.Time.now().to_nsec()

    def check(self):
        if self.process is not None and self.process.poll() is not None:
            raise BagRecordingError("录包进程提前退出，退出码 {}".format(self.process.returncode),
                                    self.directory, self.seed)

    def finish(self, success, metadata=None):
        self.check()
        # Keep a short real-data tail so dynamic TF brackets the final task images.
        if self.task_ended_ns is not None:
            time.sleep(.15)
            self.check()
        code = self._stop_writer()
        if code != 0:
            raise BagRecordingError("录包进程退出异常: " + str(code), self.directory, self.seed)
        active = Path(str(self.temporary) + ".active")
        if active.exists() or not self.temporary.is_file() or self.temporary.stat().st_size == 0:
            raise BagRecordingError("录包未完成收尾：BAG 缺失、为空或仍存在 .active 文件",
                                    self.directory, self.seed)
        if not success:
            reason = (metadata or {}).get("result", {}).get("reason", "任务未成功完成")
            print_score("[采集失败] seed={} | BAG 不保存 | 原因：{}".format(self.seed, reason), 91)
            return False
        run_metadata, metadata = metadata, None
        if self.task_started_ns is not None:
            # Decoding a full BAG in this Python interpreter can starve the
            # physics thread. Audit in an owned child while real holding continues.
            import sys
            process = self.guard.add(subprocess.Popen([
                sys.executable, "-m", "robot_competition.common.recording_data",
                str(self.temporary), str(self.task_started_ns), str(self.task_ended_ns),
                *self.topics], stdout=subprocess.PIPE, stderr=self.log,
                start_new_session=True), process_group=True)
            output, _ = process.communicate()
            if process.returncode == 2:
                rejection = json.loads(output)
                if rejection.get("status") != "rejected":
                    raise RuntimeError("BAG 检查子进程返回了无效的拒收结果")
                relative = (run_metadata or {}).get("diagnostics")
                diagnostic_dir = (Path(__file__).resolve().parents[5] / relative
                                  if relative else self.directory / ".audit_failures")
                diagnostic_dir.mkdir(parents=True, exist_ok=True)
                diagnostic = diagnostic_dir / (self.node_name.lstrip("/") + "-audit-rejected.json")
                rejection.update(seed=self.seed, task_start_ros_ns=self.task_started_ns,
                                 task_end_ros_ns=self.task_ended_ns, source_bag=self.temporary.name,
                                 bag_size_bytes=self.temporary.stat().st_size,
                                 task_result=(run_metadata or {}).get("result"),
                                 control_metrics=(run_metadata or {}).get("control_metrics"))
                atomic_write(diagnostic, json.dumps(rejection, ensure_ascii=False, indent=2) + "\n")
                print_score("[采集失败：完整性检查未通过] seed={} | BAG 不保存 | 原因：{}；诊断：{}；继续后续采集。".format(
                    self.seed, rejection["error"], diagnostic), 91)
                return False
            if process.returncode:
                raise RuntimeError("BAG 完整性检查进程异常: " + output.decode(errors="replace").strip())
            metadata = json.loads(output)
            metadata.update(schema_version=2, seed=self.seed, run=run_metadata)
        else:
            import rosbag
            with rosbag.Bag(str(self.temporary), "r") as bag:
                if bag.get_message_count() == 0:
                    raise RuntimeError("BAG 没有消息，不计成功")
        root = self.directory.parent
        # Keep one shared lock for legacy migration and concurrent manifest updates.
        with (root / ".bag_seeds.lock").open("a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            migrate_bag_seeds(root)
            mapping = read_bag_seeds(self.directory)
            names = [p.name for p in self.directory.glob(self.directory.name + "_*.bag")]
            names += list(mapping)
            numbers = []
            for name in names:
                match = re.fullmatch(self.directory.name + r"_([0-9]+)\.bag", name)
                if match:
                    numbers.append(int(match.group(1)))
            number = max(numbers, default=0) + 1
            while True:
                self.final = self.directory / ("{}_{:03d}.bag".format(self.directory.name, number))
                try:
                    try:
                        os.link(str(self.temporary), str(self.final))
                    except OSError as error:
                        if error.errno not in (errno.ENOSYS, errno.EOPNOTSUPP):
                            raise
                        # Some mounted disks cannot hard-link. Exclusive creation
                        # preserves no-overwrite numbering; commit metadata only after flush.
                        target = self.final.open("xb")
                        try:
                            with target, self.temporary.open("rb") as source:
                                shutil.copyfileobj(source, target, length=1024 * 1024)
                                target.flush()
                                os.fsync(target.fileno())
                        except BaseException:
                            self.final.unlink()
                            raise
                    break
                except FileExistsError:
                    number += 1
            key = self.final.name
            mapping[key] = self.seed
            try:
                if metadata is not None:
                    atomic_write(self.final.with_suffix(".json"), json.dumps(metadata, indent=2) + "\n")
                atomic_write(self.directory / "bag_seeds.json", json.dumps(mapping, indent=2) + "\n")
            except BaseException:
                # An interrupt after atomic replacement must not delete an already
                # committed BAG/seed pair and leave a dangling JSON entry.
                if read_bag_seeds(self.directory).get(key) == self.seed:
                    self.saved = True
                else:
                    self.final.unlink()
                    if metadata is not None and self.final.with_suffix(".json").exists():
                        self.final.with_suffix(".json").unlink()
                raise
            self.saved = True
        print_score("[采集成功] 保存 BAG: {}，seed={}".format(self.final, self.seed), 92)
        self.temporary.unlink()
        return True

    def _stop_writer(self):
        if self.process is None:
            return
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
        try:
            return self.process.wait(timeout=30)
        except subprocess.TimeoutExpired:
            self.process.kill()
            # Failure to reap is fatal; never start another attempt beside a live writer.
            self.process.wait(timeout=5)
            raise BagRecordingError("录包收尾超过 30 秒，已终止写入，不交付本轮 BAG",
                                    self.directory, self.seed)

    def _save_failure(self, error):
        self.diagnostic.parent.mkdir(parents=True, exist_ok=True)
        files = {}
        for path in (self.temporary, Path(str(self.temporary) + ".active")):
            try:
                stat = path.stat()
                files[str(path)] = dict(size_bytes=stat.st_size, mtime_ns=stat.st_mtime_ns)
            except OSError as failure:
                files[str(path)] = dict(error=str(failure))
        details = dict(seed=self.seed, error=str(error),
                       recorder_pid=self.process.pid if self.process else None,
                       recorder_exit_code=self.process.returncode if self.process else None,
                       task_start_ros_ns=self.task_started_ns, task_end_ros_ns=self.task_ended_ns,
                       files=files, session_log=str(self.log.name) if self.log else None)
        if self.log is not None:
            self.log.flush()
            with open(self.log.name, "rb") as stream:
                stream.seek(0, os.SEEK_END)
                stream.seek(max(self.log_offset, stream.tell() - 65536))
                details["log_tail"] = stream.read().decode(errors="replace")
        atomic_write(self.diagnostic, json.dumps(details, ensure_ascii=False, indent=2) + "\n")
        print_score("[录包诊断] seed={} | {} | 临时文件保留，不计成功 BAG".format(
            self.seed, self.diagnostic), 91)

    def __exit__(self, exc_type=None, error=None, traceback=None):
        if self.readiness is not None:
            self.readiness.close()
            self.readiness = None
        if self.subscription is not None:
            self.subscription.unregister()
        try:
            self._stop_writer()
        except Exception as stop_error:
            self._save_failure(stop_error)
            if error is not None and not isinstance(error, Exception):
                return False  # Preserve Ctrl+C/SystemExit; never turn it into a retry.
            raise
        if isinstance(error, Exception):
            self._save_failure(error)
            return
        for path in (self.temporary, Path(str(self.temporary) + ".active")):
            try:
                path.unlink()
            except FileNotFoundError:
                pass


def collect_rounds(count, real, attempt):
    attempted = saved = consecutive_recording_failures = 0
    while (saved if real else attempted) < count:
        attempted += 1
        try:
            success = attempt(attempted)
        except BagRecordingError as error:
            consecutive_recording_failures += 1
            check_recording_storage(error.directory)
            if consecutive_recording_failures >= 3:
                raise RuntimeError("连续 3 次录包收尾失败，停止采集；最后原因：" + str(error)) from error
            print_score("[采集失败：录包异常] seed={} | {} | 存储检查通过，继续后续采集。".format(
                error.seed, error), 91)
            success = False
        else:
            consecutive_recording_failures = 0
        if success:
            saved += 1
        print_score("采集进度: 本次{} | 尝试 {}，成功 {}，失败 {}，目标 {}（{}）".format(
            "成功" if success else "失败", attempted, saved, attempted - saved, count,
            "成功 BAG 数" if real else "尝试数"), 92 if success else 91)
    return attempted, saved
