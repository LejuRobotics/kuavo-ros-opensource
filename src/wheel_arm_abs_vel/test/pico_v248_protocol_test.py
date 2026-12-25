#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""PICO v248 纯协议与状态机单元测试（零 sleep，假单调时钟，含原始 wire bytes 断言）。"""

import math
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

import rospy

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG / "scripts"))

from pico_input import body_tracking_extended_pb2 as bte_pb
from pico_input import pico_diagnostics_pb2 as diag_pb
from pico_input import rigid
from pico_input.adapter import (
    MSG_CLOCK_SYNC_REQUEST,
    MSG_CLOCK_SYNC_RESPONSE,
    MSG_DIAGNOSTIC_RESULT,
    MSG_PICO_SENDER_SUMMARY,
    MSG_RIGID_PROFILE_REQUEST,
    MSG_RIGID_PROFILE_RESPONSE,
    MSG_VRDATA,
    STREAM_BUSINESS,
    STREAM_CONTROL,
    STREAM_RIGID,
    controller_values,
    pack_pdt1,
    unpack_pdt1,
)
from pico_input.diagnostics import DIAG_INTERVAL_NS, Stream4Tracker
from pico_input.feedback import HEARTBEAT_INTERVAL_NS, HeartbeatPacer
from pico_input.session import (
    CLOSED_UUID_TTL_NS,
    CONTROL_TIMEOUT_NS,
    RESPONDER_LOWER_MACHINE,
    SESSION_IDLE_DESTROY_NS,
    STATE_ACTIVE,
    STATE_IDLE,
    STATE_WAIT_START,
    WAIT_START_TIMEOUT_NS,
    PicoV248Session,
    RobustClockSyncModel,
)

MS = 1_000_000
SEC = 1_000_000_000


def _make_rigid_vrdata(seq: int, sync_seq: int = None, left_valid: bool = True, right_valid: bool = True):
    if sync_seq is None:
        sync_seq = seq
    vr = bte_pb.VRData()
    f = vr.rigid_frame
    f.pose_time_ns = 10_000_000 + seq * 10 * MS
    f.send_time_ns = f.pose_time_ns + MS
    f.pose_time_domain = bte_pb.POSE_TIME_MONOTONIC_NOW
    f.frame_seq = seq
    f.tracking_epoch = 1
    f.pose_space = bte_pb.CONTROLLER_POSE_GRIP
    f.nominal_rate_hz = 90.0
    f.sync_sequence = sync_seq
    for dev, valid in ((f.left_controller, left_valid), (f.right_controller, right_valid), (f.hmd, True)):
        dev.pose_valid = valid
        dev.velocity_valid = True
        dev.pose.rot_qw = 1.0
        dev.pose.pos_z = -0.4
    c = vr.controller.controllers
    for side, valid in ((c.left, left_valid), (c.right, right_valid)):
        side.input_generation = sync_seq
        side.input_valid = valid
        side.thumbstick.extend([0.2, -0.3])
        side.trigger_value = 0.5
        side.grip_value = 0.8
        side.primary_button = True
        side.primary_touch = True
    return vr


def _pack_profile(uuid: bytes, version=2, rigid_field=10, stream=4, observe_only=False, requires_start=False, pkt_seq=1):
    req = diag_pb.RigidProfile(
        version=version,
        rigid_field=rigid_field,
        stream=stream,
        observe_only=observe_only,
        requires_start=requires_start,
    )
    return pack_pdt1(
        MSG_RIGID_PROFILE_REQUEST,
        STREAM_CONTROL,
        uuid,
        req.SerializeToString(),
        packet_sequence=pkt_seq,
        stream_sequence=0,
        send_monotonic_ns=100 * MS,
    )


def _pack_teleop_cmd(uuid: bytes, cmd_value: int, pkt_seq=2, s3_seq=1):
    vr = bte_pb.VRData()
    vr.header.id = s3_seq
    vr.teleop_command.command = cmd_value
    vr.teleop_command.device_id = "pico-4u"
    return pack_pdt1(
        MSG_VRDATA,
        STREAM_BUSINESS,
        uuid,
        vr.SerializeToString(),
        packet_sequence=pkt_seq,
        stream_sequence=s3_seq,
        send_monotonic_ns=200 * MS,
    )


def _pack_rigid_frame(uuid: bytes, seq: int, pkt_seq: int, stream_seq: int, send_ns: int, vr=None):
    if vr is None:
        vr = _make_rigid_vrdata(seq)
    return pack_pdt1(
        MSG_VRDATA,
        STREAM_RIGID,
        uuid,
        vr.SerializeToString(),
        packet_sequence=pkt_seq,
        stream_sequence=stream_seq,
        capture_monotonic_ns=send_ns,
        send_monotonic_ns=send_ns,
    )


class TestPicoV248Protocol(unittest.TestCase):
    def test_wire_tags_and_explicit_proto3_optional_bytes(self):
        # RigidProfile: accepted=False (#7 -> 0x38 0x00), requires_start=False (#8 -> 0x40 0x00)
        rp = diag_pb.RigidProfile(version=2, rigid_field=10, stream=4, accepted=False, requires_start=False)
        self.assertEqual(rp.SerializeToString(), bytes.fromhex("0802100a180438004000"))

        # ControllerState: input_generation=0 (#14 -> 0x70 0x00), input_valid=False (#15 -> 0x78 0x00)
        cs = bte_pb.ControllerState(input_generation=0, input_valid=False)
        self.assertEqual(cs.SerializeToString(), bytes.fromhex("70007800"))

        # VRData tags: #8 teleop_command (0x42), #9 teleop_response (0x4a), #10 rigid_frame (0x52)
        v8 = bte_pb.VRData()
        v8.teleop_command.device_id = "a"
        self.assertEqual(v8.SerializeToString()[0], (8 << 3) | 2)

        v9 = bte_pb.VRData()
        v9.teleop_response.responder_id = "lower_machine"
        self.assertEqual(v9.SerializeToString()[0], (9 << 3) | 2)

        v10 = bte_pb.VRData()
        v10.rigid_frame.frame_seq = 1
        self.assertEqual(v10.SerializeToString()[0], (10 << 3) | 2)

        # RobotData.voice (#7 -> 0x3a) & empty robot_data SetInParent (#5 -> 0x2a 0x00)
        v_empty = bte_pb.VRData()
        v_empty.robot_data.SetInParent()
        self.assertEqual(v_empty.SerializeToString(), bytes.fromhex("2a00"))
        self.assertTrue(bte_pb.VRData.FromString(v_empty.SerializeToString()).HasField("robot_data"))

        rd = bte_pb.RobotData()
        rd.voice.voice_code = 103
        self.assertEqual(rd.SerializeToString()[0], (7 << 3) | 2)

    def test_negotiation_ip_lock_idempotency_and_same_ip_restart(self):
        sess = PicoV248Session()
        u1 = b"\x01" * 16
        u2 = b"\x02" * 16
        u3 = b"\x03" * 16
        p1 = ("192.168.1.10", 50001)
        p2 = ("192.168.1.20", 50002)

        # Observe-only must be rejected with explicit accepted=False & requires_start=False
        out, _ = sess.handle_datagram(_pack_profile(u1, observe_only=True, requires_start=False), p1, 100 * MS)
        self.assertEqual(sess.state, STATE_IDLE)
        hdr, body = unpack_pdt1(out[0].payload)
        self.assertEqual((hdr.message_type, hdr.stream), (MSG_RIGID_PROFILE_RESPONSE, STREAM_CONTROL))
        ack = diag_pb.RigidProfile.FromString(body)
        self.assertTrue(ack.HasField("accepted") and ack.accepted is False)
        self.assertTrue(ack.HasField("requires_start") and ack.requires_start is False)

        # Valid online list negotiation enters ACTIVE immediately
        out, _ = sess.handle_datagram(_pack_profile(u1, requires_start=False), p1, 200 * MS)
        self.assertEqual(sess.state, STATE_ACTIVE)
        ack = diag_pb.RigidProfile.FromString(unpack_pdt1(out[0].payload)[1])
        self.assertTrue(ack.accepted and ack.HasField("requires_start") and ack.requires_start is False)

        # Receive one frame + push voice to verify idempotent re-negotiation does not reset counters
        sess.handle_datagram(_pack_rigid_frame(u1, 1, 10, 1, 210 * MS), p1, 215 * MS)
        sess.push_feedback(220 * MS, voice_code=103, priority=0)
        self.assertEqual(sess.stream4.total_received, 1)

        # Retransmitted same-UUID RigidProfile with changed port updates peer without resetting stats/seq
        p1_newport = ("192.168.1.10", 50099)
        out, ev = sess.handle_datagram(_pack_profile(u1, requires_start=False), p1_newport, 230 * MS)
        self.assertEqual(sess.peer, p1_newport)
        self.assertEqual(sess.stream4.total_received, 1)
        self.assertIsNone(ev.session_end_ns)
        self.assertTrue(diag_pb.RigidProfile.FromString(unpack_pdt1(out[0].payload)[1]).accepted)

        # Different IP must be rejected and NEVER hijack active session
        out, ev = sess.handle_datagram(_pack_profile(u2, requires_start=False), p2, 240 * MS)
        self.assertEqual(sess.session_uuid, u1)
        self.assertEqual(sess.peer, p1_newport)
        self.assertFalse(diag_pb.RigidProfile.FromString(unpack_pdt1(out[0].payload)[1]).accepted)

        # Same IP new UUID triggers session_end_ns for old session before starting new session
        out, ev = sess.handle_datagram(_pack_profile(u3, requires_start=False), p1_newport, 250 * MS)
        self.assertEqual(ev.session_end_ns, 250 * MS)
        self.assertEqual(sess.session_uuid, u3)
        self.assertEqual(sess.stream4.total_received, 0)
        self.assertTrue(diag_pb.RigidProfile.FromString(unpack_pdt1(out[0].payload)[1]).accepted)

    def test_manual_ip_start_end_idempotency_and_no_zombie_resurrection(self):
        sess = PicoV248Session()
        u1 = b"\x11" * 16
        u2 = b"\x22" * 16
        peer = ("10.0.0.5", 45000)

        # START without negotiation returns ERROR
        out, _ = sess.handle_datagram(_pack_teleop_cmd(u1, bte_pb.TeleopCommand.START), peer, 100 * MS)
        vr_err = bte_pb.VRData.FromString(unpack_pdt1(out[0].payload)[1])
        self.assertEqual(vr_err.teleop_response.status, bte_pb.TeleopResponse.ERROR)
        self.assertEqual(vr_err.teleop_response.responder_id, RESPONDER_LOWER_MACHINE)

        # Negotiate manual IP -> WAIT_START; stream 4 must be ignored until START
        sess.handle_datagram(_pack_profile(u1, requires_start=True), peer, 200 * MS)
        self.assertEqual(sess.state, STATE_WAIT_START)
        out, ev = sess.handle_datagram(_pack_rigid_frame(u1, 1, 2, 1, 210 * MS), peer, 215 * MS)
        self.assertEqual(out, [])
        self.assertIsNone(ev.rigid_vrdata)

        # Unknown command enum must return ERROR, never trigger END
        out, ev = sess.handle_datagram(_pack_teleop_cmd(u1, 99), peer, 220 * MS)
        self.assertEqual(sess.state, STATE_WAIT_START)
        self.assertEqual(bte_pb.VRData.FromString(unpack_pdt1(out[0].payload)[1]).teleop_response.status,
                         bte_pb.TeleopResponse.ERROR)

        # START activates session and replies with standalone header + teleop_response (no robot_data)
        out, _ = sess.handle_datagram(_pack_teleop_cmd(u1, bte_pb.TeleopCommand.START), peer, 230 * MS)
        self.assertEqual(sess.state, STATE_ACTIVE)
        hdr, body = unpack_pdt1(out[0].payload)
        self.assertEqual((hdr.message_type, hdr.stream), (MSG_VRDATA, STREAM_BUSINESS))
        vr_ok = bte_pb.VRData.FromString(body)
        self.assertTrue(vr_ok.HasField("teleop_response") and not vr_ok.HasField("robot_data"))
        self.assertEqual(vr_ok.teleop_response.status, bte_pb.TeleopResponse.OK)
        self.assertEqual(vr_ok.teleop_response.responder_id, RESPONDER_LOWER_MACHINE)

        # END closes session and emits session_end_ns
        out, ev = sess.handle_datagram(_pack_teleop_cmd(u1, bte_pb.TeleopCommand.END), peer, 300 * MS)
        self.assertEqual(sess.state, STATE_IDLE)
        self.assertEqual(ev.session_end_ns, 300 * MS)
        end_hdr_1, _ = unpack_pdt1(out[0].payload)

        # Late RigidProfile for closed UUID u1 must NOT resurrect zombie session
        out, _ = sess.handle_datagram(_pack_profile(u1, requires_start=False), peer, 350 * MS)
        self.assertEqual(sess.state, STATE_IDLE)
        self.assertFalse(diag_pb.RigidProfile.FromString(unpack_pdt1(out[0].payload)[1]).accepted)

        # Retransmitted END for closed UUID u1 replies OK with strictly monotonic stream_sequence
        out, ev = sess.handle_datagram(_pack_teleop_cmd(u1, bte_pb.TeleopCommand.END), peer, 360 * MS)
        self.assertIsNone(ev.session_end_ns)
        end_hdr_2, _ = unpack_pdt1(out[0].payload)
        self.assertGreater(end_hdr_2.stream_sequence, end_hdr_1.stream_sequence)
        self.assertGreater(end_hdr_2.packet_sequence, end_hdr_1.packet_sequence)

        # New session u2 must NOT be killed by another late END for u1
        sess.handle_datagram(_pack_profile(u2, requires_start=False), peer, 400 * MS)
        self.assertEqual(sess.state, STATE_ACTIVE)
        out, ev = sess.handle_datagram(_pack_teleop_cmd(u1, bte_pb.TeleopCommand.END), peer, 410 * MS)
        self.assertEqual(sess.state, STATE_ACTIVE)
        self.assertEqual(sess.session_uuid, u2)
        self.assertIsNone(ev.session_end_ns)

        # WAIT_START timeout returns to IDLE after 10 s (literal protocol value) and does NOT ban UUID
        sess2 = PicoV248Session()
        sess2.handle_datagram(_pack_profile(u2, requires_start=True), peer, 1 * SEC)
        self.assertEqual(sess2.state, STATE_WAIT_START)
        # Same-UUID retransmit with mismatched requires_start=False MUST still echo session's true requires_start=True
        out_idem, _ = sess2.handle_datagram(_pack_profile(u2, requires_start=False), peer, 1 * SEC + 100 * MS)
        ack_idem = diag_pb.RigidProfile.FromString(unpack_pdt1(out_idem[0].payload)[1])
        self.assertTrue(ack_idem.accepted and ack_idem.requires_start)
        self.assertEqual(sess2.state, STATE_WAIT_START)
        # Negative RigidProfile checks: wrong version, rigid_field, stream, raw_pxr, compare_openxr
        for bad_kwargs in (
            dict(version=1, rigid_field=10, stream=4),
            dict(version=2, rigid_field=8, stream=4),
            dict(version=2, rigid_field=10, stream=2),
            dict(version=2, rigid_field=10, stream=4, raw_pxr=True),
            dict(version=2, rigid_field=10, stream=4, compare_openxr=True),
        ):
            bad_req = diag_pb.RigidProfile(observe_only=False, requires_start=False, **bad_kwargs)
            bad_pkt = pack_pdt1(MSG_RIGID_PROFILE_REQUEST, STREAM_CONTROL, b"\x7a" * 16, bad_req.SerializeToString(), 1, 0, 2 * SEC)
            bad_out, _ = sess2.handle_datagram(bad_pkt, peer, 2 * SEC)
            self.assertFalse(diag_pb.RigidProfile.FromString(unpack_pdt1(bad_out[0].payload)[1]).accepted)
        # Just before 10 s timeout: still WAIT_START; at 10 s: returns to IDLE
        _, _, _ = sess2.poll_timers(1 * SEC + 100 * MS + 9_999 * MS)
        self.assertEqual(sess2.state, STATE_WAIT_START)
        _, _, _ = sess2.poll_timers(1 * SEC + 100 * MS + 10_000 * MS)
        self.assertEqual(sess2.state, STATE_IDLE)
        out_retry, _ = sess2.handle_datagram(_pack_profile(u2, requires_start=True), peer, 12 * SEC)
        self.assertEqual(sess2.state, STATE_WAIT_START)
        self.assertTrue(diag_pb.RigidProfile.FromString(unpack_pdt1(out_retry[0].payload)[1]).accepted)

    def test_stream4_dedup_high_water_4_0_and_clock_sync_robustness(self):
        sess = PicoV248Session()
        u = b"\x33" * 16
        peer = ("192.168.2.5", 41234)
        sess.handle_datagram(_pack_profile(u, requires_start=False), peer, 1 * SEC)

        # First frame triggers immediate 4/0 DiagnosticResult (outer stream=0, inner stream=4)
        out, _ = sess.handle_datagram(_pack_rigid_frame(u, 1, 10, 1, 100 * MS), peer, 1 * SEC + 10 * MS)
        self.assertEqual(len(out), 1)
        h0, b0 = unpack_pdt1(out[0].payload)
        self.assertEqual((h0.message_type, h0.stream, h0.stream_sequence, h0.flags),
                         (MSG_DIAGNOSTIC_RESULT, STREAM_CONTROL, 0, 0))
        d0 = diag_pb.DiagnosticResult.FromString(b0)
        self.assertEqual((d0.stream, d0.stream_sequence, d0.total_received_packets), (4, 1, 1))

        # Receive frames 2 and 5 (skipping 3,4), duplicate 2, and out-of-order 4
        sess.handle_datagram(_pack_rigid_frame(u, 2, 11, 2, 110 * MS), peer, 1 * SEC + 20 * MS)
        sess.handle_datagram(_pack_rigid_frame(u, 5, 14, 5, 140 * MS), peer, 1 * SEC + 50 * MS)
        sess.handle_datagram(_pack_rigid_frame(u, 2, 11, 2, 110 * MS), peer, 1 * SEC + 60 * MS)
        out_t, _, _ = sess.poll_timers(1 * SEC + 10 * MS + DIAG_INTERVAL_NS)
        diag_pkts = [p for p in out_t if unpack_pdt1(p.payload)[0].message_type == MSG_DIAGNOSTIC_RESULT]
        self.assertEqual(len(diag_pkts), 1)
        d1 = diag_pb.DiagnosticResult.FromString(unpack_pdt1(diag_pkts[0].payload)[1])
        self.assertEqual((d1.stream_sequence, d1.total_received_packets), (5, 3))
        self.assertAlmostEqual(d1.window_loss_rate, 2.0 / 5.0, places=5)
        self.assertEqual(d1.total_lost_packets, 2)
        self.assertAlmostEqual(d1.total_loss_rate, 2.0 / 5.0, places=5)

        # Out-of-order frame 3 must not regress stream_sequence high-water mark
        sess.handle_datagram(_pack_rigid_frame(u, 3, 12, 3, 120 * MS), peer, 1 * SEC + 110 * MS)
        self.assertEqual(sess.stream4.high_water_stream_seq, 5)
        self.assertEqual(sess.stream4.total_received, 4)

        # ClockSync: verify large uptime (~15 days), negative RTT rejection, replay rejection
        model = RobustClockSyncModel(min_valid_samples=12)
        base_robot = 15 * 86400 * SEC  # ~1.3e15 ns
        base_pico = 2 * 86400 * SEC    # ~1.7e14 ns
        true_offset = base_robot - base_pico
        # Inject poisoned negative RTT sample (t3 - t2 huge) -> must be rejected!
        bad_seq = model.register_request(base_robot)
        self.assertFalse(model.observe_response(bad_seq, base_robot, 100, 100 + 50 * SEC, base_robot + 3 * MS))
        self.assertEqual(len(model.samples), 0)

        # Feed 16 clean samples with 2 ms RTT
        for i in range(16):
            t1 = base_robot + i * 50 * MS
            s = model.register_request(t1)
            t2 = base_pico + i * 50 * MS + 1 * MS
            t3 = t2 + 200_000  # 0.2 ms processing
            t4 = t1 + 2_200_000
            self.assertTrue(model.observe_response(s, t1, t2, t3, t4))
            # Replay of same seq must be rejected
            self.assertFalse(model.observe_response(s, t1, t2, t3, t4 + 10 * MS))

        self.assertTrue(model.valid)
        mapped = model.map_pico_to_robot(base_pico + 800 * MS)
        self.assertIsNotNone(mapped)
        self.assertLess(abs(mapped - (base_robot + 800 * MS)), 500_000)  # < 0.5 ms error
        status = diag_pb.ClockModelStatus()
        model.fill_status_pb(status)
        self.assertTrue(status.valid and status.SerializeToString())

    def test_downlink_haptic_voice_heartbeat_protection_and_timeouts(self):
        sess = PicoV248Session()
        u = b"\x44" * 16
        peer = ("192.168.3.9", 40000)
        t0 = 10 * SEC
        sess.handle_datagram(_pack_profile(u, requires_start=False), peer, t0)

        # Idle heartbeat sends empty robot_data {} with HasField("robot_data") == True
        out, _, _ = sess.poll_timers(t0)
        b_pkts = [p for p in out if unpack_pdt1(p.payload)[0].stream == STREAM_BUSINESS]
        self.assertEqual(len(b_pkts), 1)
        vr_hb = bte_pb.VRData.FromString(unpack_pdt1(b_pkts[0].payload)[1])
        self.assertTrue(vr_hb.HasField("robot_data"))
        self.assertFalse(vr_hb.robot_data.HasField("haptic"))
        self.assertFalse(vr_hb.robot_data.HasField("voice"))

        # NaN amplitude haptic must be rejected (never clamped to 1.0!)
        self.assertFalse(sess.push_feedback(t0 + 5 * MS, hand_mask=3, pattern=1, amplitude=float("nan"), pulse_ms=70))
        # Local PICO voice codes 100/101/302 must be filtered out
        for local_code in (100, 101, 302):
            self.assertFalse(sess.push_feedback(t0 + 6 * MS, voice_code=local_code, priority=2))

        # High-priority 301 + haptic pushed together (with surrogate in reason)
        self.assertTrue(
            sess.push_feedback(
                t0 + 10 * MS,
                hand_mask=3,
                pattern=6,
                amplitude=0.95,
                pulse_ms=380,
                gap_ms=0,
                pulse_count=1,
                priority=2,
                reason="soft_stop_\ud800_ok",
                voice_code=301,
                voice_interrupt=True,
                voice_ttl_ms=0,
            )
        )
        # Immediate send (frame 1)
        out1, _, _ = sess.poll_timers(t0 + 10 * MS)
        vr1 = bte_pb.VRData.FromString(unpack_pdt1([p for p in out1 if unpack_pdt1(p.payload)[0].stream == STREAM_BUSINESS][0].payload)[1])
        self.assertEqual(vr1.robot_data.haptic.event_seq, 1)
        self.assertEqual(vr1.robot_data.voice.event_seq, 1)
        self.assertEqual(vr1.robot_data.voice.voice_code, 301)
        self.assertEqual(vr1.robot_data.voice.ttl_ms, 2000)

        # Low-priority voice arrives at +15 ms -> MUST be deferred during 200 ms + 2-frame protection
        self.assertTrue(sess.push_feedback(t0 + 15 * MS, voice_code=103, priority=0))
        # Burst at +40 ms (frame 2, elapsed 30 ms < 200 ms) -> STILL 301 (not clobbered!)
        out2, _, _ = sess.poll_timers(t0 + 40 * MS)
        vr2 = bte_pb.VRData.FromString(unpack_pdt1([p for p in out2 if unpack_pdt1(p.payload)[0].stream == STREAM_BUSINESS][0].payload)[1])
        self.assertEqual(vr2.robot_data.voice.voice_code, 301)
        self.assertEqual(vr2.robot_data.voice.event_seq, 1)

        # After 200 ms elapsed (+220 ms), deferred 103 is promoted cleanly
        out3, _, _ = sess.poll_timers(t0 + 220 * MS)
        vr3 = bte_pb.VRData.FromString(unpack_pdt1([p for p in out3 if unpack_pdt1(p.payload)[0].stream == STREAM_BUSINESS][0].payload)[1])
        self.assertEqual(vr3.robot_data.voice.voice_code, 301)
        out4, _, _ = sess.poll_timers(t0 + 330 * MS)
        vr4 = bte_pb.VRData.FromString(unpack_pdt1([p for p in out4 if unpack_pdt1(p.payload)[0].stream == STREAM_BUSINESS][0].payload)[1])
        self.assertEqual(vr4.robot_data.voice.voice_code, 103)
        self.assertEqual(vr4.robot_data.voice.event_seq, 2)

        # 201..205 3 s throttle
        self.assertTrue(sess.push_feedback(t0 + 400 * MS, voice_code=205, priority=1))
        self.assertFalse(sess.push_feedback(t0 + 2000 * MS, voice_code=205, priority=1))
        self.assertTrue(sess.push_feedback(t0 + 3500 * MS, voice_code=205, priority=1))

        # 500 ms control timeout keeps session alive; 5 s destroys session (literal protocol values)
        sess.handle_datagram(_pack_rigid_frame(u, 1, 20, 1, t0 + 3600 * MS), peer, t0 + 3600 * MS)
        sess.mark_frame_accepted(t0 + 3600 * MS)
        _, ev_499, _ = sess.poll_timers(t0 + 3600 * MS + 499 * MS)
        self.assertIsNone(ev_499.connected_changed)
        _, ev_500, _ = sess.poll_timers(t0 + 3600 * MS + 500 * MS)
        self.assertEqual(sess.state, STATE_ACTIVE)
        self.assertIs(ev_500.connected_changed, False)
        self.assertFalse(ev_500.reset_frame_continuity)

        _, ev_5s, _ = sess.poll_timers(t0 + 3600 * MS + 5_000 * MS)
        self.assertEqual(sess.state, STATE_IDLE)
        self.assertTrue(ev_5s.reset_frame_continuity)
        self.assertEqual(ev_5s.session_end_ns, t0 + 3600 * MS + 5_000 * MS)

        # Consecutive high-priority pushes keep burst deadlines strictly ordered (new +30 ms fires on time)
        u2 = b"\x55" * 16
        t1 = t0 + 10_000 * MS
        sess.handle_datagram(_pack_profile(u2, requires_start=False), peer, t1)
        self.assertTrue(sess.push_feedback(t1, voice_code=304, priority=2))
        self.assertTrue(sess.push_feedback(t1 + 10 * MS, voice_code=301, priority=2))
        _, _, next_dl = sess.poll_timers(t1 + 10 * MS)
        self.assertLessEqual(next_dl, t1 + 40 * MS)

        # Very old delayed packet (older than 200-frame loss window) must NOT spike window_loss_rate
        tr = Stream4Tracker()
        for seq in range(1, 401):
            if seq == 150:
                continue
            tr.observe(seq, seq)
        tr.observe(401, 150)
        _, _, loss_rate = tr.window_stats()
        self.assertEqual(loss_rate, 0.0)

        # In-window delayed packet (50 frames late) must NOT cause a phantom loss spike 200 frames later
        tr2 = Stream4Tracker()
        for seq in range(1, 256):
            if seq != 205:
                tr2.observe(seq, seq)
        tr2.observe(256, 205)
        for seq in range(256, 455):
            tr2.observe(seq + 1, seq)
        _, lost2, loss_rate2 = tr2.window_stats()
        self.assertEqual(lost2, 0)
        self.assertEqual(loss_rate2, 0.0)

        # >= 200 consecutive lost frames must report ~99.5% loss, NOT 0.0%
        tr3 = Stream4Tracker()
        for seq in range(1, 201):
            tr3.observe(seq, seq)
        tr3.observe(201, 400)
        uniq3, lost3, loss_rate3 = tr3.window_stats()
        self.assertEqual((uniq3, lost3), (1, 199))
        self.assertAlmostEqual(loss_rate3, 199.0 / 200.0, places=6)

        # 1-frame reorder must NOT evict a higher seq from dedup set
        tr4 = Stream4Tracker(dedup_capacity=1024)
        self.assertTrue(tr4.observe(1, 1026))
        self.assertTrue(tr4.observe(2, 1025))
        for seq in range(1027, 2050):
            self.assertTrue(tr4.observe(seq, seq))
        self.assertFalse(tr4.observe(9999, 1026))

        # Malformed uint64-wrapped clock sync timestamps must be rejected & never crash fill_status_pb
        from pico_input.diagnostics import RobustClockSyncModel
        cm = RobustClockSyncModel(min_valid_samples=12)
        t_r = 1_000_000_000_000
        s0 = cm.register_request(t_r)
        self.assertFalse(cm.observe_response(s0, t_r, (1 << 64) - 1000, (1 << 64) - 500, t_r + 1_000_000))
        pb_cm = diag_pb.ClockModelStatus()
        cm.fill_status_pb(pb_cm)

        # Frozen/invalid stream-4 frames (never accepted) must still trigger 5 s session destroy
        s_freeze = PicoV248Session()
        u_f = b"\x77" * 16
        t_f0 = 1000 * MS
        s_freeze.handle_datagram(_pack_profile(u_f, requires_start=False), peer, t_f0)
        s_freeze.handle_datagram(_pack_rigid_frame(u_f, 1, 2, 1, t_f0), peer, t_f0)
        s_freeze.mark_frame_accepted(t_f0)
        destroyed_ev = None
        for step in range(1, 60):
            ts = t_f0 + step * 100 * MS
            s_freeze.handle_datagram(_pack_rigid_frame(u_f, 1, step + 10, step + 1, ts), peer, ts)
            _, ev_f, _ = s_freeze.poll_timers(ts)
            if s_freeze.state == STATE_IDLE:
                destroyed_ev = ev_f
                break
        self.assertIsNotNone(destroyed_ev)
        self.assertIsNotNone(destroyed_ev.session_end_ns)

        # Never-accepted stream-4 frames (bad frames from frame 1) must still destroy session at 5 s
        s_bad = PicoV248Session()
        u_bad = b"\x88" * 16
        t_b0 = 2000 * MS
        s_bad.handle_datagram(_pack_profile(u_bad, requires_start=False), peer, t_b0)
        destroyed_bad = None
        for step in range(1, 60):
            ts = t_b0 + step * 100 * MS
            s_bad.handle_datagram(_pack_rigid_frame(u_bad, step, step + 10, step, ts), peer, ts)
            _, ev_b, _ = s_bad.poll_timers(ts)
            if s_bad.state == STATE_IDLE:
                destroyed_bad = ev_b
                break
        self.assertIsNotNone(destroyed_bad)
        self.assertIsNotNone(destroyed_bad.session_end_ns)

        # Priority=1 (201) protected against same-tick priority=0 (103) for 2 frames
        from pico_input.feedback import PicoVoiceSlot
        vslot = PicoVoiceSlot()
        self.assertEqual(vslot.push(1000 * MS, voice_code=201, priority=1), (True, False))
        self.assertEqual(vslot.push(1005 * MS, voice_code=103, priority=0), (True, False))
        self.assertEqual(vslot.snapshot(1010 * MS).voice_code, 201)
        self.assertEqual(vslot.snapshot(1040 * MS).voice_code, 201)
        self.assertEqual(vslot.snapshot(1140 * MS).voice_code, 103)

        # Deferred reject cleared by emergency 301 before activation must NOT consume 3 s throttle quota
        vslot2 = PicoVoiceSlot()
        self.assertEqual(vslot2.push(1000 * MS, voice_code=304, priority=2), (True, True))
        self.assertEqual(vslot2.snapshot(1000 * MS).voice_code, 304)
        self.assertEqual(vslot2.push(1010 * MS, voice_code=201, priority=1), (True, False))
        # Emergency 301 preempts 304 and drops queued 201 before 201 ever activates
        self.assertEqual(vslot2.push(1020 * MS, voice_code=301, priority=2), (True, True))
        self.assertEqual(vslot2.snapshot(1040 * MS).voice_code, 301)
        self.assertEqual(vslot2.snapshot(1250 * MS).voice_code, 301)
        # Retrying 201 at +1000 ms (< 3 s) must succeed because previous 201 was never activated
        self.assertEqual(vslot2.push(2000 * MS, voice_code=201, priority=1), (True, False))
        # Once 201 IS activated, immediate retry within 3 s IS throttled
        self.assertEqual(vslot2.push(2500 * MS, voice_code=201, priority=1), (False, False))

        # Concurrent same-priority alarms (304/305/306 on same tick) MUST all be emitted >= 2 frames in order
        # with strictly monotonic event_seq AND >= 30 ms spacing through FeedbackChannel + HeartbeatPacer!
        from pico_input.feedback import FeedbackChannel, PicoHapticSlot
        vslot3 = PicoVoiceSlot()
        self.assertEqual(vslot3.push(1000 * MS, voice_code=304, priority=2, interrupt=True), (True, True))
        self.assertEqual(vslot3.push(1001 * MS, voice_code=305, priority=2, interrupt=True), (True, False))
        self.assertEqual(vslot3.push(1002 * MS, voice_code=306, priority=2, interrupt=True), (True, False))
        snaps3 = [
            vslot3.snapshot(1002 * MS),
            vslot3.snapshot(1032 * MS),
            vslot3.snapshot(1062 * MS),
            vslot3.snapshot(1092 * MS),
            vslot3.snapshot(1122 * MS),
            vslot3.snapshot(1152 * MS),
        ]
        self.assertEqual([(s.event_seq, s.voice_code) for s in snaps3], [(1, 304), (1, 304), (2, 305), (2, 305), (3, 306), (3, 306)])

        # FeedbackChannel: queued 304 arriving 0.2 ms after 301 MUST NOT wake early or evict 301 before 200 ms!
        ch = FeedbackChannel()
        ch.start(1000 * MS)
        self.assertTrue(ch.push(1000 * MS, voice_code=301, priority=2, voice_interrupt=True))
        self.assertTrue(ch.pacer.pop_due(1000 * MS))
        vr_c1 = bte_pb.VRData.FromString(ch.build_payload(1000 * MS, 1, 1000 * MS))
        self.assertEqual((vr_c1.robot_data.voice.event_seq, vr_c1.robot_data.voice.voice_code), (1, 301))
        self.assertTrue(ch.push(1000 * MS + 200_000, voice_code=304, priority=2, voice_interrupt=True))
        self.assertFalse(ch.pacer.has_immediate_due())
        self.assertFalse(ch.pacer.pop_due(1000 * MS + 300_000))
        self.assertTrue(ch.pacer.pop_due(1030 * MS))
        vr_c2 = bte_pb.VRData.FromString(ch.build_payload(1030 * MS, 2, 1030 * MS))
        self.assertEqual((vr_c2.robot_data.voice.event_seq, vr_c2.robot_data.voice.voice_code), (1, 301))
        # Still 301 at +100 ms (< 200 ms); promotes to 304 (seq=2) after 200 ms!
        self.assertTrue(ch.pacer.pop_due(1100 * MS))
        vr_c3 = bte_pb.VRData.FromString(ch.build_payload(1100 * MS, 3, 1100 * MS))
        self.assertEqual(vr_c3.robot_data.voice.voice_code, 301)
        self.assertTrue(ch.pacer.pop_due(1210 * MS))
        vr_c4 = bte_pb.VRData.FromString(ch.build_payload(1210 * MS, 4, 1210 * MS))
        self.assertEqual(vr_c4.robot_data.voice.voice_code, 301)
        self.assertTrue(ch.pacer.pop_due(1240 * MS))
        vr_c5 = bte_pb.VRData.FromString(ch.build_payload(1240 * MS, 5, 1240 * MS))
        self.assertEqual((vr_c5.robot_data.voice.event_seq, vr_c5.robot_data.voice.voice_code), (2, 304))

        # No priority inversion, no stale replay / event_seq regression, and oldest-lowest eviction on full queue
        vs_inv = PicoVoiceSlot()
        vs_inv.push(1000 * MS, 304, priority=2)
        vs_inv.snapshot(1000 * MS); vs_inv.snapshot(1030 * MS); vs_inv.snapshot(1100 * MS)
        vs_inv.push(1150 * MS, 203, priority=1)
        vs_inv.push(1210 * MS, 103, priority=0)
        s_inv1 = vs_inv.snapshot(1210 * MS)
        self.assertEqual((s_inv1.event_seq, s_inv1.voice_code), (2, 203))
        vs_inv.snapshot(1240 * MS)
        s_inv3 = vs_inv.snapshot(1270 * MS)
        self.assertEqual((s_inv3.event_seq, s_inv3.voice_code), (3, 103))

        # 301 -> queue 103 -> after 200 ms push new 103: must NOT replay old 103 or regress event_seq
        vs_dedup = PicoVoiceSlot()
        vs_dedup.push(1000 * MS, 301, priority=2)
        vs_dedup.snapshot(1000 * MS); vs_dedup.snapshot(1030 * MS)
        vs_dedup.push(1050 * MS, 103, priority=0)
        vs_dedup.push(1250 * MS, 103, priority=0)
        sd1 = vs_dedup.snapshot(1250 * MS)
        sd2 = vs_dedup.snapshot(1280 * MS)
        sd3 = vs_dedup.snapshot(1380 * MS)
        self.assertEqual((sd1.event_seq, sd2.event_seq, sd3.event_seq), (2, 2, 2))

        # Full queue evicts oldest lowest-prio item (103 dropped, newest 107 retained)
        vs_cap = PicoVoiceSlot()
        vs_cap.push(1000 * MS, 301, priority=2)
        vs_cap.snapshot(1000 * MS)
        for code in (103, 104, 105, 106, 107):
            vs_cap.push(1010 * MS, code, priority=0)
        self.assertEqual([item[1].voice_code for item in vs_cap._queue], [104, 105, 106, 107])

        # PicoHapticSlot high-priority protection rejects lower-priority haptic during protection window
        hslot = PicoHapticSlot()
        self.assertEqual(hslot.push(1000 * MS, 3, 6, 0.95, 380, 0, 1, priority=2), (True, True))
        self.assertEqual(hslot.push(1010 * MS, 3, 1, 0.65, 70, 0, 1, priority=0), (False, False))
        self.assertEqual(hslot.snapshot(1010 * MS).pattern, 6)

        # RobustClockSyncModel survives single low-RTT poisoned t2/t3 sample without losing validity
        m_rob = RobustClockSyncModel(min_valid_samples=12)
        bx, by = 10**12, 2 * 10**12
        for i in range(12):
            t_req = by + i * 50 * MS
            s_id = m_rob.register_request(t_req)
            t2_c = bx + i * 50 * MS + 1 * MS
            m_rob.observe_response(s_id, t_req, t2_c, t2_c + 100_000, t_req + 2_100_000)
        self.assertTrue(m_rob.valid)
        s_bad_id = m_rob.register_request(by + 12 * 50 * MS)
        m_rob.observe_response(s_bad_id, by + 12 * 50 * MS, 9 * 10**18, 9 * 10**18 + 100_000, by + 12 * 50 * MS + 600_000)
        self.assertTrue(m_rob.valid)
        self.assertLess(abs(m_rob.map_pico_to_robot(bx + 13 * 50 * MS) - (by + 13 * 50 * MS)), 500_000)

        # Negative latency < -5 ms must mark latency_valid = False (not clamp to 0 ms valid)
        from pico_input.diagnostics import PicoDiagnostics
        from pico_input.adapter import Pdt1Header
        pdiag = PicoDiagnostics()
        pdiag.clock_sync = m_rob
        bad_hdr = Pdt1Header(
            message_type=MSG_VRDATA,
            stream=STREAM_RIGID,
            session_uuid=b"\xaa" * 16,
            packet_sequence=1,
            stream_sequence=1,
            send_monotonic_ns=bx + 13 * 50 * MS + 30 * MS,
        )
        pdiag.observe_rigid_frame(bad_hdr, by + 13 * 50 * MS)
        res_neg = diag_pb.DiagnosticResult.FromString(pdiag.build_diagnostic_result_payload(b"\xaa" * 16))
        self.assertFalse(res_neg.latency_valid)

        # Stream4Tracker: post-10k-gap out-of-order must NOT hide real loss, and stream_seq <= 0 rejected
        tr_gap = Stream4Tracker()
        self.assertFalse(tr_gap.observe(1, 0))
        tr_gap.observe(2, 100)
        tr_gap.observe(3, 20000)
        tr_gap.observe(4, 19900)
        tr_gap.observe(5, 20002)
        self.assertEqual(tr_gap.window_stats()[1], 1)

        # gateway_session_id increments monotonically and never collides across separate gateway restarts
        s_gen = PicoV248Session()
        s_gen_restart = PicoV248Session()
        s_gen.handle_datagram(_pack_profile(b"\x91" * 16, requires_start=False), peer, 1000 * MS)
        _, ev_g1 = s_gen.handle_datagram(_pack_rigid_frame(b"\x91" * 16, 1, 2, 1, 1010 * MS), peer, 1010 * MS)
        s_gen.handle_datagram(_pack_profile(b"\x92" * 16, requires_start=False), peer, 1020 * MS)
        _, ev_g2 = s_gen.handle_datagram(_pack_rigid_frame(b"\x92" * 16, 10, 12, 10, 1030 * MS), peer, 1030 * MS)
        s_gen_restart.handle_datagram(_pack_profile(b"\x93" * 16, requires_start=False), peer, 1040 * MS)
        _, ev_g3 = s_gen_restart.handle_datagram(_pack_rigid_frame(b"\x93" * 16, 1, 2, 1, 1050 * MS), peer, 1050 * MS)
        self.assertGreater(ev_g1.gateway_session_id, 0)
        self.assertGreater(ev_g2.gateway_session_id, ev_g1.gateway_session_id)
        self.assertNotEqual(ev_g3.gateway_session_id, ev_g1.gateway_session_id)

        # Co-importing Quest robot_state_pb2 and PICO body_tracking_extended_pb2 in the same process
        # must NOT collide in protobuf DescriptorPool and must serialize identical wire bytes.
        quest_pkg = PKG.parent / "manipulation_nodes" / "noitom_hi5_hand_udp_python"
        if str(quest_pkg) not in sys.path:
            sys.path.insert(0, str(quest_pkg))
        from protos import robot_state_pb2 as quest_pb
        q_voice = quest_pb.VoicePromptCommand(
            event_seq=9, voice_code=301, priority=2, interrupt=True, ttl_ms=2000, reason="stop"
        )
        p_vr = bte_pb.VRData()
        p_vr.robot_data.voice.event_seq = 9
        p_vr.robot_data.voice.voice_code = 301
        p_vr.robot_data.voice.priority = 2
        p_vr.robot_data.voice.interrupt = True
        p_vr.robot_data.voice.ttl_ms = 2000
        p_vr.robot_data.voice.reason = "stop"
        self.assertEqual(p_vr.robot_data.voice.SerializeToString(), q_voice.SerializeToString())

        # Verify discovery.announce matches rigid.py's 4-arg call signature
        from pico_input.discovery import announce
        sent_broadcasts = []

        class _FakeSock:
            def sendto(self, data, addr):
                sent_broadcasts.append((data, addr))

        announce(_FakeSock(), [("127.0.0.1", "127.0.0.1")], "qiangnao", lambda *_a: None)
        self.assertEqual(len(sent_broadcasts), 1)
        self.assertEqual(sent_broadcasts[0][1], ("127.0.0.1", 8443))
        self.assertIn(b'"robot_ip": "127.0.0.1"', sent_broadcasts[0][0])

        # Standalone HeartbeatPacer triggers on 100 ms idle and high-prio bursts cleanly
        pacer = HeartbeatPacer(HEARTBEAT_INTERVAL_NS)
        pacer.start(1000 * MS)
        self.assertTrue(pacer.pop_due(1000 * MS))
        self.assertFalse(pacer.pop_due(1050 * MS))
        self.assertTrue(pacer.pop_due(1100 * MS))
        pacer.notify_event(1120 * MS, high_priority=True)
        self.assertTrue(pacer.pop_due(1120 * MS))
        self.assertEqual(pacer.next_deadline_ns(), 1150 * MS)

    def test_convert_overflow_guard_and_missing_controller_fail_closed(self):
        # Missing controller field must NOT throw; outputs all-zero buttons
        vr = _make_rigid_vrdata(1)
        vr.ClearField("controller")
        with patch.object(rospy.Time, "now", return_value=rospy.Time(1)):
            out = rigid.convert(vr, 1000)
            self.assertEqual(out.buttons.left_trigger, 0.0)
            self.assertEqual(out.buttons.right_trigger, 0.0)

        # Giant quaternion component must raise ValueError (NOT OverflowError)
        vr_big = _make_rigid_vrdata(2)
        vr_big.rigid_frame.hmd.pose.rot_qx = 1e200
        with patch.object(rospy.Time, "now", return_value=rospy.Time(1)):
            with self.assertRaises(ValueError):
                rigid.convert(vr_big, 2000)

        # Missing optional input_valid on valid pose must fail closed (zeroed)
        vr_omit = _make_rigid_vrdata(3)
        vr_omit.controller.controllers.left.ClearField("input_valid")
        vals = controller_values(vr_omit.controller.controllers, frame=vr_omit.rigid_frame)
        self.assertFalse(vals["left_first_button_pressed"])
        self.assertEqual(vals["left_trigger"], 0.0)
        self.assertTrue(vals["right_first_button_pressed"])

        # Mismatched input_generation must fail closed
        vr_gen = _make_rigid_vrdata(4, sync_seq=4)
        vr_gen.controller.controllers.right.input_generation = 3
        vals2 = controller_values(vr_gen.controller.controllers, frame=vr_gen.rigid_frame)
        self.assertTrue(vals2["left_first_button_pressed"])
        self.assertFalse(vals2["right_first_button_pressed"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
