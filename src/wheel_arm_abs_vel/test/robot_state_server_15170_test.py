#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Unit & loopback test for Quest UDP 15170 RobotState continuity, non-destructive snapshots,
lease refresh, ItemMassForceRequest (field 4), and VoicePromptSlot (field 6) dual-input bridge."""
import json
import os
import socket
import sys
import time
import threading
from pathlib import Path
from types import SimpleNamespace

os.environ.setdefault("PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION", "python")
PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG / "scripts"))
sys.path.insert(0, str(PKG))

import legacy_dependencies
import protos.robot_state_pb2 as robot_state_pb2
import protos.hand_wrench_srv_pb2 as hand_wrench_srv_pb2
from udp_server_velocity import UDPServer
from voice_prompt_slot import VoicePromptSlot, mount_voice, MountResult
import robot_state_server_velocity as rss_mod


class _DummyJointData:
    def __init__(self):
        self.joint_q = [0.1 * i for i in range(20)]
        self.joint_v = [0.0] * 20
        self.joint_torque = [0.0] * 20


class _DummySensors:
    def __init__(self):
        self.joint_data = _DummyJointData()


class _DummyClawInner:
    def __init__(self):
        self.position = [45.0, 60.0]
        self.velocity = [0.0, 0.0]
        self.effort = [1.2, 1.5]


class _DummyClaw:
    def __init__(self):
        self.data = _DummyClawInner()


def _make_stub_subscriber(clock=None):
    sub = rss_mod.RobotSubscriber.__new__(rss_mod.RobotSubscriber)
    sub.ee_type = "lejuclaw"
    sub.subscribe_sensor_data = True
    sub._state_lock = threading.Lock()
    sub._latest_state = {}
    sub._haptic_lock = threading.Lock()
    sub._active_haptic = None
    sub._trailing_zero_pending = False
    sub._last_contact_force = None
    sub.voice_prompt = VoicePromptSlot(clock=clock) if clock is not None else VoicePromptSlot()
    sub._voice_lock = threading.Lock()
    sub._voice_burst_remaining = 0
    sub._last_voice_code_ts = {}
    sub._on_haptic_wakeup = None
    sub._on_vr_activity = None
    sub._last_vr_activity_notify = 0.0
    return sub


def main():
    # 1. Verify non-destructive snapshot reads across 100 Hz burst reads (NEVER starves ee_state or joint_state!)
    sub = _make_stub_subscriber()

    # Even before first ROS sensor callback arrives, get_joint_state & get_ee_state return valid populated protos!
    jv0, js0 = sub.get_joint_state()
    ev0, es0 = sub.get_ee_state()
    assert jv0 and len(js0.position) == 28
    assert ev0 and len(es0.position) == 2

    # Store 1 sensor & 1 claw message, then poll 50 times in a row (simulating 100 Hz haptic/voice burst)
    sub._sensors_callback(_DummySensors())
    sub._lejuclaw_callback(_DummyClaw())
    for _ in range(50):
        jv, js = sub.get_joint_state()
        ev, es = sub.get_ee_state()
        assert jv and len(js.position) == 20 and abs(js.position[3] - 0.3) < 1e-9
        assert ev and list(es.position) == [45.0, 60.0]

    # 2. Verify VoicePromptSlot integration: range check, high-priority 2-frame protection,
    #    monotonic-clock restart continuity, bounds clamping, and dual-input (/wheel_arm/vr_haptic_event
    #    + /quest3/voice_prompt) with 201~205 reject throttling.
    fake_now = [1000.0]
    wakes = [0]
    vsub = _make_stub_subscriber(clock=lambda: fake_now[0])
    vsub._on_haptic_wakeup = lambda: wakes.__setitem__(0, wakes[0] + 1)

    # 2a. 301 soft-stop via _haptic_callback + immediate low-priority 106 via /quest3/voice_prompt path
    vsub._haptic_callback(SimpleNamespace(
        pattern=6, pulse_ms=200, pulse_count=1, gap_ms=0, amplitude=0.8, hand_mask=3,
        priority=2, voice_code=301, voice_interrupt=True, voice_ttl_ms=2000,
        reason="soft_stop", generated_monotonic_ns=int(fake_now[0] * 1e9),
    ))
    assert vsub.has_pending_voice_push()
    # Invalid out-of-range codes must NEVER clobber in-flight 301
    for bad in (0, 99, 109, 200, 206, 309, 999):
        assert not vsub.push_voice_prompt(bad, priority=2, interrupt=True, ttl_ms=2000, reason="bad")
    # Low-priority 106 arrives before 301 sends 2 frames -> deferred, NOT overwriting 301
    assert vsub.push_voice_prompt(106, priority=0, interrupt=False, ttl_ms=0, reason="chassis_off" + "\ud800" + "x" * 100)
    # Burst frames deliver 301 x2 then promote 106 cleanly
    seq_codes = []
    seq_ids = []
    for _ in range(3):
        assert vsub.consume_voice_burst_frame()
        ok, cmd = vsub.get_voice_prompt()
        assert ok and cmd is not None
        seq_codes.append(cmd.voice_code)
        seq_ids.append(cmd.event_seq)
    assert seq_codes == [301, 301, 106], f"unexpected voice order: {seq_codes}"
    assert seq_ids[0] == seq_ids[1] and seq_ids[2] > seq_ids[1]
    assert not vsub.has_pending_voice_push()
    # Check bounds clamping on promoted 106 (ttl_ms=0 -> 2000, reason <= 64 chars & lone surrogate stripped)
    ok_106, cmd_106 = vsub.get_voice_prompt()
    assert ok_106 and cmd_106.voice_code == 106 and cmd_106.ttl_ms == 2000
    assert len(cmd_106.reason) <= 64 and "\ud800" not in cmd_106.reason

    # 2b. High-frequency pure haptic (voice_code=0) never clears active 106 or bumps event_seq
    vsub._haptic_callback(SimpleNamespace(
        pattern=1, pulse_ms=40, pulse_count=1, gap_ms=0, amplitude=0.5, hand_mask=1,
        priority=0, voice_code=0, voice_interrupt=False, voice_ttl_ms=0,
        reason="haptic_only", generated_monotonic_ns=int(fake_now[0] * 1e9),
    ))
    ok_after, cmd_after = vsub.get_voice_prompt()
    assert ok_after and cmd_after.voice_code == 106 and cmd_after.event_seq == seq_ids[2]

    # 2c. 201~205 3.0s throttle on _haptic_callback
    fake_now[0] += 2.0
    vsub._haptic_callback(SimpleNamespace(
        pattern=5, pulse_ms=80, pulse_count=2, gap_ms=60, amplitude=0.7, hand_mask=3,
        priority=1, voice_code=203, voice_interrupt=False, voice_ttl_ms=2000,
        reason="base_moving", generated_monotonic_ns=int(fake_now[0] * 1e9),
    ))
    ok_203, cmd_203 = vsub.get_voice_prompt()
    assert ok_203 and cmd_203.voice_code == 203
    first_203_seq = cmd_203.event_seq
    fake_now[0] += 0.5
    vsub._haptic_callback(SimpleNamespace(
        pattern=5, pulse_ms=80, pulse_count=2, gap_ms=60, amplitude=0.7, hand_mask=3,
        priority=1, voice_code=203, voice_interrupt=False, voice_ttl_ms=2000,
        reason="base_moving", generated_monotonic_ns=int(fake_now[0] * 1e9),
    ))
    ok_203_b, cmd_203_b = vsub.get_voice_prompt()
    assert ok_203_b and cmd_203_b.event_seq == first_203_seq  # throttled within 3s

    # 2d. Simulated quick process restart (within Quest 5s session window): monotonic event_seq never goes backwards
    fake_now[0] += 0.5
    restarted_sub = _make_stub_subscriber(clock=lambda: fake_now[0])
    assert restarted_sub.push_voice_prompt(102, priority=0, interrupt=False, ttl_ms=2000, reason="ready_after_restart")
    ok_r, cmd_r = restarted_sub.get_voice_prompt()
    assert ok_r and cmd_r.voice_code == 102 and cmd_r.event_seq > first_203_seq

    # 3. Verify UDPServer receive-only Quest client is NEVER evicted when refresh_active_leases() runs,
    #    and verify wire serialization of fields 2 (ee_state), 3 (joint_state), 4 (item_mass_force_response), 6 (voice)!
    srv = UDPServer(host="127.0.0.1", port=0, client_timeout=0.25, force_port=False)
    assert srv.start()
    try:
        srv_port = srv.socket.getsockname()[1]
        cli = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        cli.settimeout(2.0)
        cli.sendto(json.dumps({"action": "Hello", "client_id": "quest3_hmd"}).encode("utf-8"), ("127.0.0.1", srv_port))
        ok_raw, _ = cli.recvfrom(1024)
        assert json.loads(ok_raw.decode("utf-8"))["action"] == "OK"
        for _ in range(4):
            time.sleep(0.12)
            srv.refresh_active_leases()
        assert srv.is_connected() and srv.get_client_count() == 1
        rs = robot_state_pb2.RobotState()
        rs.header.id = 7
        rs.header.timestamp = 123456789
        rs.joint_state.CopyFrom(js)
        rs.ee_state.CopyFrom(es)
        resp = hand_wrench_srv_pb2.ItemMassForceResponse()
        resp.operation = hand_wrench_srv_pb2.ItemMassForceOperation.GET
        resp.status = hand_wrench_srv_pb2.ItemMassForceResponse.OperationStatus.SUCCESS
        resp.description = "ok"
        rs.item_mass_force_response.CopyFrom(resp)
        assert mount_voice(rs, restarted_sub.voice_prompt) == MountResult.MOUNTED
        srv.broadcast(rs)
        pkt, _ = cli.recvfrom(8192)
        parsed = robot_state_pb2.RobotState()
        parsed.ParseFromString(pkt)
        assert len(parsed.joint_state.position) == 20
        assert list(parsed.ee_state.position) == [45.0, 60.0]
        assert parsed.item_mass_force_response.description == "ok"
        assert parsed.HasField("voice") and parsed.voice.voice_code == 102 and parsed.voice.event_seq == cmd_r.event_seq
        cli.close()
    finally:
        srv.stop()
    print("PASS: robot_state_server_15170_test (non-destructive snapshot + lease keepalive + VoicePromptSlot dual-input/301-guard + fields 2/3/4/6 wire check)")


if __name__ == "__main__":
    main()
