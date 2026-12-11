#!/usr/bin/env python3
"""Rigorous verification of Scheme 1 TrunkRateSync on 30Hz-trunk / 120Hz-limb waist rotation + edge cases."""
import importlib.util
import os
from pathlib import Path
import time
import unittest

import numpy as np
from scipy.signal import butter, sosfiltfilt
from scipy.spatial.transform import Rotation as R

os.environ.setdefault("KUAVO_MAPPER_NUMERIC_BACKEND", "python")
PKG_ROOT = Path(__file__).resolve().parents[1]


def _load_pvk(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


PVK_MODULES = {
    "absolute": _load_pvk("pvk_absolute", PKG_ROOT / "scripts" / "tools" / "pose_velocity_kalman.py"),
    "incremental": _load_pvk("pvk_incremental", PKG_ROOT / "incremental_velocity" / "scripts" / "tools" / "pose_velocity_kalman.py"),
}


def make_T(p, rot_mat):
    T = np.eye(4)
    T[:3, :3] = rot_mat
    T[:3, 3] = p
    return T


def hp_rms(sig, fc=5.0, fs=120.0):
    sos = butter(2, fc, btype="highpass", fs=fs, output="sos")
    f = sosfiltfilt(sos, sig, axis=0)
    return float(np.sqrt(np.mean(np.sum(f * f, axis=-1))))


class TrunkRateSyncTests(unittest.TestCase):
    def _evaluate_session5_winc(self, mod, label: str, chest_sample_hold_seconds: float = 0.0):
        fs = 120.0
        dt = 1.0 / fs
        N = 480  # 4.0 seconds
        w_true = np.radians(100.0)  # 100 deg/s waist yaw!
        p_sh_L_loc = np.array([0.0, 0.20, 0.0])
        p_sh_R_loc = np.array([0.0, -0.20, 0.0])
        p_el_L_loc = np.array([0.20, 0.28, -0.15])
        p_el_R_loc = np.array([0.20, -0.28, -0.15])
        p_h_L_loc = np.array([0.52, 0.25, -0.05])
        p_h_R_loc = np.array([0.52, -0.25, -0.05])

        # Baseline (pre-TrunkRateSync vr_kalman: q_r=5.7, sr=0.003, no trunk_sync)
        cv_base = mod.SkeletonCV(sigma_p=0.001, q_p=0.63, sigma_r=0.003, q_r=5.7, hand_q_r=1.42)
        # Scheme 1 (TrunkRateSync win=4, max_rate=3.5, chest_sigma_r=0.012, q_r=1.8)
        cv_s1 = mod.SkeletonCV(
            sigma_p=0.001, q_p=0.63, sigma_r=0.003, q_r=1.8, hand_q_r=1.42,
            trunk_sync_window=4, chest_max_rate_rad_s=3.5, chest_sigma_r=0.012,
            chest_sample_hold_seconds=chest_sample_hold_seconds,
        )

        rel_base, rel_s1 = [], []
        w_base, w_s1 = [], []
        last_trunk_yaw = 0.0
        t_cpu = 0.0
        for k in range(N):
            t = k * dt
            yaw_true = w_true * max(0.0, t - 0.25) if t >= 0.5 else 0.5 * w_true * (t**2) / 0.5
            if k % 4 == 0 and k != 240:
                last_trunk_yaw = yaw_true
            R_limb = R.from_euler("z", yaw_true).as_matrix()
            R_trunk = R.from_euler("z", last_trunk_yaw).as_matrix()
            transforms = {
                0:  make_T(R_trunk @ p_sh_L_loc, np.eye(3)),
                2:  make_T(R_trunk @ p_sh_R_loc, np.eye(3)),
                1:  make_T(R_limb  @ p_el_L_loc, np.eye(3)),
                3:  make_T(R_limb  @ p_el_R_loc, np.eye(3)),
                4:  make_T(R_limb  @ p_h_L_loc,  R_limb),
                5:  make_T(R_limb  @ p_h_R_loc,  R_limb),
                22: np.eye(4),
                23: make_T(np.zeros(3), R_trunk),
            }
            sb = cv_base.update(transforms, t, ("ctrl", False))
            t0 = time.perf_counter()
            s1 = cv_s1.update(transforms, t, ("ctrl", False))
            t_cpu += (time.perf_counter() - t0)
            rel_base.append(sb[23][0][:3, :3].T @ (sb[4][0][:3, 3] - sb[23][0][:3, 3]))
            rel_s1.append(s1[23][0][:3, :3].T @ (s1[4][0][:3, 3] - s1[23][0][:3, 3]))
            w_base.append(np.degrees(sb[23][2][2]))
            w_s1.append(np.degrees(s1[23][2][2]))

        rel_base = np.array(rel_base) * 1000.0
        rel_s1 = np.array(rel_s1) * 1000.0
        w_base = np.array(w_base)
        w_s1 = np.array(w_s1)
        sl = slice(100, 440)
        hp5_base = hp_rms(rel_base[sl], 5.0, fs)
        hp5_s1 = hp_rms(rel_s1[sl], 5.0, fs)
        hp3_base = hp_rms(rel_base[sl], 3.0, fs)
        hp3_s1 = hp_rms(rel_s1[sl], 3.0, fs)
        err_base = np.linalg.norm(rel_base[sl] - p_h_L_loc * 1000.0, axis=1)
        err_s1 = np.linalg.norm(rel_s1[sl] - p_h_L_loc * 1000.0, axis=1)
        steady = np.r_[100:230, 270:440]
        mean_bias_base = np.linalg.norm(np.mean(rel_base[steady], axis=0) - p_h_L_loc * 1000.0)
        mean_bias_s1 = np.linalg.norm(np.mean(rel_s1[steady], axis=0) - p_h_L_loc * 1000.0)
        print(f"\n[Scheme 1 Synthetic WinC Proof ({label}, hold={chest_sample_hold_seconds}s)]:")
        print(f"  Hand >5Hz HP RMS:   BASE={hp5_base:5.2f} mm -> SCHEME1={hp5_s1:5.2f} mm ({100*(hp5_s1/hp5_base-1):+.1f}%)")
        print(f"  Hand >3Hz HP RMS:   BASE={hp3_base:5.2f} mm -> SCHEME1={hp3_s1:5.2f} mm ({100*(hp3_s1/hp3_base-1):+.1f}%)")
        print(f"  Hand Max Error:     BASE={err_base.max():5.2f} mm -> SCHEME1={err_s1.max():5.2f} mm ({100*(err_s1.max()/err_base.max()-1):+.1f}%)")
        print(f"  Steady Phase Bias:  BASE={mean_bias_base:5.2f} mm -> SCHEME1={mean_bias_s1:5.2f} mm")
        print(f"  Chest wz [min,max]: BASE=[{w_base[sl].min():+6.1f}, {w_base[sl].max():+6.1f}] -> SCHEME1=[{w_s1[sl].min():+6.1f}, {w_s1[sl].max():+6.1f}] deg/s (true=100.0)")
        print(f"  Scheme 1 CPU time:  {1000*t_cpu/N:.3f} ms/frame")

        hp5_pure_base = hp_rms(rel_base[100:225], 5.0, fs)
        hp5_pure_s1 = hp_rms(rel_s1[100:225], 5.0, fs)
        print(f"  Pure 30Hz (no miss): BASE={hp5_pure_base:5.2f} mm -> SCHEME1={hp5_pure_s1:5.2f} mm ({100*(hp5_pure_s1/hp5_pure_base-1):+.1f}%)")
        self.assertLess(hp5_pure_s1, 0.10 * hp5_pure_base, f"{label}: Scheme 1 must cut pure 30Hz staircase jitter by >90%!")
        self.assertLess(hp5_s1, 0.45 * hp5_base, f"{label}: Scheme 1 must cut >5Hz jitter by >55% even with missed tick!")
        self.assertLess(err_s1.max(), 0.80 * err_base.max(), f"{label}: Scheme 1 must reduce missed-tick peak error!")
        self.assertLess(mean_bias_s1, 5.0, f"{label}: Steady-state phase alignment bias must be <5.0mm (<0.5 deg)!")
        return mean_bias_s1, float(err_s1.max())

    def test_30hz_staircase_and_missed_tick_suppression(self):
        metrics = {}
        for name, mod in PVK_MODULES.items():
            with self.subTest(module=name):
                metrics[name] = self._evaluate_session5_winc(mod, name, chest_sample_hold_seconds=0.0)
        self.assertAlmostEqual(metrics["absolute"][0], metrics["incremental"][0], places=9)
        self.assertAlmostEqual(metrics["absolute"][1], metrics["incremental"][1], places=9)
        # Also verify incremental with its single-Quest runtime chest_sample_hold_seconds=0.05
        with self.subTest(module="incremental_with_sample_hold"):
            self._evaluate_session5_winc(PVK_MODULES["incremental"], "incremental_hold_0.05", chest_sample_hold_seconds=0.05)

    def test_reset_gap_repeated_and_optional_missing(self):
        for name, mod in PVK_MODULES.items():
            with self.subTest(module=name):
                cv = mod.SkeletonCV(trunk_sync_window=4, chest_max_rate_rad_s=3.5, chest_sigma_r=0.012)
                T0 = {i: np.eye(4) for i in cv.indices}
                cv.update(T0, 1.0, ("a", False))
                cv.update(T0, 1.0, ("a", False))
                self.assertEqual(cv.updates, 1)
                cv.update(T0, 1.5, ("a", False))
                self.assertEqual(cv.updates, 1)
                T_miss = {i: np.eye(4) for i in cv.indices if i not in (0, 1)}
                s3 = cv.update(T_miss, 1.508, ("a", False), optional_missing=(0, 1))
                self.assertNotIn(0, s3)
                self.assertIn(23, s3)
                self.assertIn(4, s3)

    def test_zero_hand_delay_when_chest_stationary(self):
        fs = 120.0
        dt = 1.0 / fs
        for name, mod in PVK_MODULES.items():
            with self.subTest(module=name):
                cv = mod.SkeletonCV(
                    sigma_p=0.001, q_p=0.63, sigma_r=0.003, q_r=1.8, hand_q_r=1.42,
                    trunk_sync_window=4, chest_max_rate_rad_s=3.5, chest_sigma_r=0.012,
                )
                h_in, h_out = [], []
                for k in range(360):
                    t = k * dt
                    x = 0.52 + 0.25 * np.sin(2.0 * np.pi * 2.0 * t)
                    T = {
                        0: make_T(np.array([0.0, 0.20, 0.0]), np.eye(3)),
                        2: make_T(np.array([0.0, -0.20, 0.0]), np.eye(3)),
                        1: make_T(np.array([0.20, 0.28, -0.15]), np.eye(3)),
                        3: make_T(np.array([0.20, -0.28, -0.15]), np.eye(3)),
                        4: make_T(np.array([x, 0.25, -0.05]), np.eye(3)),
                        5: make_T(np.array([0.52, -0.25, -0.05]), np.eye(3)),
                        22: np.eye(4),
                        23: np.eye(4),
                    }
                    s = cv.update(T, t, ("stat", False))
                    h_in.append(x)
                    h_out.append(s[4][0][0, 3])
                self.assertEqual(cv.trunk_sync.limb_delay_blend, 0.0)
                a = np.diff(h_in[60:])
                b = np.diff(h_out[60:])
                best_l = max(range(-4, 8), key=lambda l: float(np.dot(
                    a[max(0, -l):len(a) - max(0, l)],
                    b[max(0, l):len(b) - max(0, -l)],
                )))
                rms_mm = float(np.sqrt(np.mean((np.array(h_out[60:]) - np.array(h_in[60:])) ** 2))) * 1000.0
                self.assertEqual(best_l, 0, f"{name}: stationary chest must have 0-frame hand lag")
                self.assertLess(rms_mm, 3.0, f"{name}: stationary chest hand RMS error too high: {rms_mm:.2f} mm")


if __name__ == "__main__":
    unittest.main()
