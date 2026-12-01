#!/usr/bin/env python3
"""Render a saved physical state in a separate process to avoid blocking control."""
import os
os.environ["MUJOCO_GL"] = "egl"
os.environ["OPENBLAS_NUM_THREADS"] = "1"
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
import mujoco
import numpy as np
from PIL import Image
from robot_competition.tasks.conveyor import scene_xml
output = Path(sys.argv[1])
snapshot = np.load(str(output / "state.npz"))
xml = output / "scene.xml"
model = mujoco.MjModel.from_xml_string(xml.read_text() if xml.exists() else scene_xml(200049))
model.vis.global_.offwidth, model.vis.global_.offheight = 1280, 960
data = mujoco.MjData(model)
for name in snapshot.files:
    getattr(data, name)[:] = snapshot[name]
mujoco.mj_forward(model, data)
with mujoco.Renderer(model, 960, 1280) as renderer:
    for camera in ("head", "l_wrist", "r_wrist", "overview"):
        renderer.update_scene(data, camera=camera)
        Image.fromarray(renderer.render()).save(str(output / (camera + ".png")))
