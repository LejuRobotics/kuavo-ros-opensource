#!/usr/bin/env python3
"""Render all work-zone colors from one saved pose; check exterior floor spill.

Container: python3 tests/render_lighting.py STATE_NPZ OUTPUT_DIRECTORY
Requires EGL. Does not start control or alter the live simulator.
"""
import os
os.environ['MUJOCO_GL'] = 'egl'
os.environ['OPENBLAS_NUM_THREADS'] = '1'
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
import mujoco
import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'python'))
from robot_competition.tasks.appearance import LIGHT_TINTS
from robot_competition.tasks.conveyor import scene_xml, BELT_Z
from robot_competition.common.warehouse_scene import WORK_ZONE_X, WORK_ZONE_Y


def main(state_path, output):
    output.mkdir(parents=True, exist_ok=True)
    saved = np.load(str(state_path))
    summary = {}
    names = ('Neutral white', 'Warm white', 'Pale yellow', 'Pale orange',
             'Pale pink', 'Pale purple', 'Pale blue', 'Mint green')
    sheet = Image.new('RGB', (1280, 530), 'white')
    draw = ImageDraw.Draw(sheet)
    neutral_top = None
    for index, (color, label) in enumerate(zip(LIGHT_TINTS, names)):
        root = ET.fromstring(scene_xml(200049, ('black', 'white', 'black'), color))
        ET.SubElement(root.find('worldbody'), 'camera', name='lighting_validation_top',
                      pos='.3 -.05 2.8', quat='1 0 0 0', fovy='60')
        model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))
        model.vis.global_.offwidth, model.vis.global_.offheight = 960, 720
        data = mujoco.MjData(model)
        for key in saved.files:
            getattr(data, key)[:] = saved[key]
        # Same display layout in all previews: only light changes.
        for i, (x, y) in enumerate(((.36, .32), (.45, .02), (.54, -.30))):
            q = model.joint('box_free' + str(i)).qposadr[0]
            data.qpos[q:q+7] = [x, y, BELT_Z+.02, 1, 0, 0, 0]
        mujoco.mj_forward(model, data)
        with mujoco.Renderer(model, 720, 960) as renderer:
            renderer.update_scene(data, camera='overview')
            overview = Image.fromarray(renderer.render())
            overview.save(output / ('%d-overview.png' % index))
            sheet.paste(overview.resize((320, 240)), ((index % 4)*320, (index // 4)*265+25))
            draw.text(((index % 4)*320+8, (index // 4)*265+6), label, fill='black')
        with mujoco.Renderer(model, 480, 640) as renderer:
            for camera in ('head', 'l_wrist', 'r_wrist', 'lighting_validation_top'):
                renderer.update_scene(data, camera=camera)
                pixels = renderer.render().copy()
                Image.fromarray(pixels).save(output / ('%d-%s.png' % (index, camera)))
                if camera != 'lighting_validation_top':
                    continue
                renderer.enable_segmentation_rendering()
                renderer.update_scene(data, camera=camera)
                seg = renderer.render()
                floor = ((seg[:, :, 0] == model.geom('floor').id) &
                         (seg[:, :, 1] == mujoco.mjtObj.mjOBJ_GEOM))
                yy, xx = np.indices((480, 640))
                focal = 240 / np.tan(np.deg2rad(30))
                x, y = .3+(xx+.5-320)*2.8/focal, -.05-(yy+.5-240)*2.8/focal
                x0, x1 = WORK_ZONE_X
                y0, y1 = WORK_ZONE_Y
                outside = floor & ((x < x0-.08) | (x > x1+.08) |
                                   (y < y0-.08) | (y > y1+.08))
                inside = floor & (x > x0+.08) & (x < x1-.08) & (y > y0+.08) & (y < y1-.08)
                assert outside.sum() > 1000 and inside.sum() > 1000
                if neutral_top is None:
                    neutral_top = pixels.copy()
                difference = np.abs(pixels.astype(float)-neutral_top.astype(float))
                summary[color] = dict(outside_mean_difference=float(difference[outside].mean()),
                    outside_max_difference=float(difference[outside].max()),
                    inside_mean_difference=float(difference[inside].mean()),
                    inside_mean_rgb=pixels[inside].mean(axis=0).tolist())
                assert summary[color]['outside_mean_difference'] < .5, summary[color]
                assert summary[color]['outside_max_difference'] <= 5, summary[color]
                if index:
                    assert summary[color]['inside_mean_difference'] > 3, summary[color]
        print(color, summary[color], flush=True)
    sheet.save(output / 'eight-lights.png')
    (output / 'render-checks.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2)+'\n')


if __name__ == '__main__':
    main(Path(sys.argv[1]), Path(sys.argv[2]))
