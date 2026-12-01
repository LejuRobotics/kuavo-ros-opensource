"""Seeded switch appearance and seed-independent, once-per-round lighting."""
import random
import xml.etree.ElementTree as ET

from ..common.warehouse_scene import WORK_ZONE_X, WORK_ZONE_Y

# Diffuse intensities of the fixed work-zone light, not material colors.
LIGHT_TINTS = {
    "中性白": (.35, .35, .35),
    "暖白": (.65, .40, .17),
    "浅黄": (.65, .60, .06),
    "浅橙": (.72, .28, .05),
    "浅粉": (.68, .10, .34),
    "浅紫": (.43, .08, .70),
    "浅蓝": (.04, .30, .70),
    "薄荷绿": (.05, .65, .32),
}


def add_workzone_light(root, color):
    """A rectangular ceiling aperture confines a downward light to the floor marking.

    MuJoCo spots have circular cones. Four visual-only ceiling panels instead
    cast real shadows from a vertical directional light, preserving a rectangular
    footprint at all heights. The shadow-casting neutral room light remains below the panels.
    No material tint, camera filter or collision geometry is used.
    """
    world = root.find("worldbody")
    x0, x1 = WORK_ZONE_X
    y0, y1 = WORK_ZONE_Y
    # Span the room outside the opening; underside is a neutral ceiling finish.
    rectangles = ((-3., x0, -3.3, 3.6), (x1, 4., -3.3, 3.6),
                  (x0, x1, -3.3, y0), (x0, x1, y1, 3.6))
    for i, (left, right, bottom, top) in enumerate(rectangles):
        ET.SubElement(world, "geom", name="warehouse_light_baffle_" + str(i),
                      type="box", pos="{} {} 2.95".format((left + right) / 2, (bottom + top) / 2),
                      size="{} {} .01".format((right - left) / 2, (top - bottom) / 2),
                      material="warehouse_white", mass="0", contype="0", conaffinity="0", group="2")
    ET.SubElement(world, "light", name="workzone_color", pos=".3 -.05 3.05", dir="0 0 -1",
                  directional="true", castshadow="true", ambient="0 0 0", specular="0 0 0",
                  diffuse=" ".join(map(str, LIGHT_TINTS[color])))



def switch_colors(seed):
    # A separate stream leaves all existing position samples unchanged.
    rng = random.Random("task1-colors:" + str(int(seed)))
    return tuple(rng.choice(("black", "white")) for _ in range(3))


def choose_light():
    return random.SystemRandom().choice(tuple(LIGHT_TINTS))
