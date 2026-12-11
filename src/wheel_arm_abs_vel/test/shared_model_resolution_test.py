#!/usr/bin/env python3
"""Validate the test-branch resolver against private models and broken fixtures."""
import json
from pathlib import Path
import sys
import tempfile
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from tools.full_model_contract import resolve_model
ROOT = Path(__file__).resolve().parents[1]
ASSETS = ROOT.parent/'kuavo_assets'
WHEEL = ROOT.parent/'humanoid-wheel-control/humanoid_wheel_interface'

OVERLAY_VERSIONS = (60, 61, 62, 63, 200062, 200063, 210062, 300062, 300063, 310062, 400062, 400063, 410062, 410063, 500062, 500063, 600062)
SHARED_WITHOUT_OVERLAY = (60, 61, 200062, 300062, 400063, 410062, 410063)


class SharedModels(unittest.TestCase):
    def test_supported_full_models_and_private_limits(self):
        for version in OVERLAY_VERSIONS:
            overlay = json.loads((ROOT/f'config/model_s{version}.json').read_text())
            contract = resolve_model(version, ASSETS, WHEEL, overlay)
            self.assertEqual(contract['robot_version'], version)
            self.assertEqual(contract['velocity_ik_urdf'], overlay['velocity_ik_urdf'])
            if 'velocity_ik_fixed_joints' in overlay:
                self.assertEqual(set(contract['velocity_ik_fixed_joints']), set(overlay['velocity_ik_fixed_joints']))
            for joint, limits in overlay.get('velocity_ik_position_limits', {}).items():
                self.assertEqual(contract['velocity_ik_position_limits'][joint], limits)
            self.assertFalse({'kp', 'kd', 'ruiwo_kp', 'ruiwo_kd'} & contract.keys())
            for change in ({'velocity_ik_urdf': 'biped_s63/urdf/biped_s63.urdf' if version != 63 else 'biped_s62/urdf/biped_s62.urdf'},
                           {'velocity_ik_fixed_joints': []},
                           {'velocity_ik_position_limits': {'zarm_l3_joint': [3, -3]}},
                           {'ruiwo_kd': [18]*14}):
                with self.subTest(version=version, change=change), self.assertRaises(ValueError):
                    resolve_model(version, ASSETS, WHEEL, dict(overlay, **change))

    def test_shared_models_without_private_overlay(self):
        for version in SHARED_WITHOUT_OVERLAY:
            contract = resolve_model(version, ASSETS, WHEEL)
            self.assertEqual(contract['robot_version'], version)
            self.assertTrue(contract['velocity_ik_urdf'])
            if version in (410062, 410063):
                self.assertEqual(contract['velocity_ik_urdf'],
                    f'biped_s{version}/urdf/biped_s{version}.urdf')

    def test_shared_asset_validation_before_launch(self):
        original = json.loads((ASSETS/'config/kuavo_v63/kuavo.json').read_text())
        with tempfile.TemporaryDirectory() as tmp:
            assets = Path(tmp)
            (assets/'models').symlink_to(ASSETS/'models', target_is_directory=True)
            path = assets/'config/kuavo_v63/kuavo.json'
            path.parent.mkdir(parents=True)
            for update in ({'NUM_ARM_JOINT': 12}, {'end_frames_name_ik': ['missing']},
                           {'shoulder_frame_names': ['missing', 'missing']}):
                path.write_text(json.dumps(dict(original, **update)))
                with self.subTest(update=update), self.assertRaises(ValueError):
                    resolve_model(63, assets, WHEEL)
        for value in ('../63', 0, '63.0'):
            with self.subTest(version=value), self.assertRaises(ValueError):
                resolve_model(value, ASSETS, WHEEL)

    def test_legacy_drake_arm_urdf_is_never_read(self):
        original = json.loads((ASSETS/'config/kuavo_v63/kuavo.json').read_text())
        overlay = json.loads((ROOT/'config/model_s63.json').read_text())
        with tempfile.TemporaryDirectory() as tmp:
            assets = Path(tmp)
            (assets/'models').symlink_to(ASSETS/'models', target_is_directory=True)
            path = assets/'config/kuavo_v63/kuavo.json'
            path.parent.mkdir(parents=True)
            path.write_text(json.dumps(dict(original, arm_urdf='biped_s63/urdf/drake/nonexistent_drake_arm.urdf')))
            contract = resolve_model(63, assets, WHEEL, overlay)
            self.assertEqual(contract['velocity_ik_urdf'], 'biped_s63/urdf/biped_s63.urdf')
            self.assertEqual(contract['velocity_ik_position_limits'], overlay['velocity_ik_position_limits'])

    def test_missing_shared_assets_rejected(self):
        with self.assertRaises(FileNotFoundError):
            resolve_model(999999, ASSETS, WHEEL)


if __name__ == '__main__':
    unittest.main()
