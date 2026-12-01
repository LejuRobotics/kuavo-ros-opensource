"""Static warehouse scenery shared by the native viewer and observation cameras."""
import xml.etree.ElementTree as ET

WORK_ZONE_X = (-.70, 1.30)
WORK_ZONE_Y = (-1.15, 1.05)


def add_warehouse(root):
    asset, world = root.find("asset"), root.find("worldbody")

    def add(parent, tag, **attrs):
        return ET.SubElement(parent, tag, {key: str(value) for key, value in attrs.items()})

    def values(items):
        return " ".join(map(str, items))

    colors = {
        "wall": ".72 .74 .76 1", "steel": ".31 .36 .40 1",
        "orange": ".82 .36 .08 1", "carton": ".55 .40 .25 1",
        "tape": ".66 .53 .35 1", "blue": ".16 .30 .42 1",
        "dark": ".10 .13 .16 1", "wood": ".51 .40 .28 1",
        "white": ".83 .85 .86 1", "glass": ".43 .61 .69 1",
        "yellow": ".86 .59 .08 1", "seam": ".47 .49 .50 1",
    }
    for name, rgba in colors.items():
        add(asset, "material", name="warehouse_" + name, rgba=rgba,
            specular=".08", shininess=".12")
    add(asset, "material", name="warehouse_lamp", rgba=".95 .96 1 1", emission=".7")
    add(asset, "texture", name="warehouse_floor_texture", type="2d", builtin="flat",
        rgb1=".51 .53 .54", mark="random", markrgb=".48 .50 .51",
        random=".06", width="256", height="256")
    add(asset, "material", name="warehouse_floor", texture="warehouse_floor_texture",
        texrepeat="7 7", texuniform="true", specular=".04", shininess=".05")
    floor = world.find("geom[@name='floor']")
    floor.attrib.update(size="5 5 .1", material="warehouse_floor", rgba="1 1 1 1")

    def geom(name, kind, material, **attrs):
        return add(world, "geom", name="warehouse_" + name, type=kind,
                   material="warehouse_" + material, contype="0", conaffinity="0",
                   group="2", **attrs)

    def box(name, pos, size, material):
        return geom(name, "box", material, pos=values(pos), size=values(size))

    def bar(name, start, end, radius, material):
        return geom(name, "capsule", material, fromto=values((*start, *end)), size=radius)

    # 7 m x 6.8 m room. Every decorative object is visual-only and outside
    # the manipulation area; the existing floor retains its collision masks.
    box("back_wall", (-3.05, .15, 1.7), (.05, 3.45, 1.7), "wall")
    box("front_wall", (4.05, .15, 1.7), (.05, 3.45, 1.7), "wall")
    box("left_wall", (.5, -3.35, 1.7), (3.6, .05, 1.7), "wall")
    box("right_wall", (.5, 3.65, 1.7), (3.6, .05, 1.7), "wall")
    box("ceiling", (.5, .15, 3.45), (3.6, 3.55, .05), "white")
    for x in (-2.99, 3.99):
        box("skirting_x_" + str(x), (x, .15, .12), (.015, 3.45, .12), "steel")
    for y in (-3.29, 3.59):
        box("skirting_y_" + str(y), (.5, y, .12), (3.5, .015, .12), "steel")

    for x in range(-2, 4):
        box("floor_joint_x" + str(x), (x, .15, .0008), (.001, 3.4, .0003), "seam")
    for y in range(-3, 4):
        box("floor_joint_y" + str(y), (.5, y, .0008), (3.5, .001, .0003), "seam")
    for x in WORK_ZONE_X:
        box("zone_x" + str(x), (x, -.05, .0015), (.012, 1.10, .0005), "white")
    for y in WORK_ZONE_Y:
        box("zone_y" + str(y), (.30, y, .0015), (1.0, .012, .0005), "white")
    box("aisle_back", (.5, 1.65, .0015), (3.45, .025, .0005), "orange")
    box("aisle_side", (2.05, .15, .0015), (.025, 3.4, .0005), "orange")

    # Three rack bays at the back, with a few cartons and lidded totes.
    for j, y in enumerate((-2.7, -1.4, -.1, 1.2)):
        for k, x in enumerate((-2.83, -2.15)):
            box("rack_post_{}_{}".format(j, k), (x, y, 1.22), (.035, .035, 1.22), "steel")
        bar("rack_brace" + str(j), (-2.83, y, .25), (-2.15, y, 2.35), .012, "steel")
    for bay, y in enumerate((-2.05, -.75, .55)):
        for level, z in enumerate((.25, 1.0, 1.75)):
            suffix = "{}_{}".format(bay, level)
            box("shelf_" + suffix, (-2.49, y, z), (.34, .63, .025), "steel")
            for x in (-2.84, -2.14):
                box("beam_" + suffix + str(x), (x, y, z), (.035, .65, .055), "orange")
            if (bay + level) % 2 == 0:
                for number, offset in enumerate((-.30, .27)):
                    tag = suffix + str(number)
                    box("carton_" + tag, (-2.45, y + offset, z + .215),
                        (.235, .22, .19), "carton")
                    box("tape_top_" + tag, (-2.45, y + offset, z + .406),
                        (.237, .025, .001), "tape")
                    box("tape_front_" + tag, (-2.214, y + offset, z + .215),
                        (.001, .025, .19), "tape")
            else:
                box("tote_" + suffix, (-2.46, y, z + .175), (.24, .37, .15), "blue")
                box("tote_lid_" + suffix, (-2.46, y, z + .335), (.25, .39, .015), "steel")

    # High windows are opaque tinted panels: no extra transparent render passes.
    for i, y in enumerate((-2.0, -.4, 1.2)):
        box("window_frame" + str(i), (-2.985, y, 2.9), (.022, .63, .28), "steel")
        box("window_glass" + str(i), (-2.96, y, 2.9), (.008, .59, .24), "glass")
        box("window_mullion" + str(i), (-2.947, y, 2.9), (.008, .012, .24), "white")
    for i, x in enumerate((-2., 0., 2.)):
        box("roof_beam" + str(i), (x, .15, 3.32), (.045, 3.4, .065), "steel")
        box("light_frame" + str(i), (x + .45, -.2, 3.30), (.08, 1.0, .025), "steel")
        box("light_panel" + str(i), (x + .45, -.2, 3.27), (.06, .97, .008), "lamp")

    # Loading door and a compact packing bench on the side wall.
    box("door_frame", (2.5, 3.57, 1.25), (.92, .055, 1.25), "steel")
    box("door", (2.5, 3.50, 1.22), (.84, .015, 1.20), "wall")
    for i in range(15):
        box("door_slat" + str(i), (2.5, 3.48, .10 + i * .16), (.83, .008, .008), "steel")
    for x in (1.55, 3.45):
        box("door_guard" + str(x), (x, 3.43, .42), (.07, .07, .42), "yellow")
        for z in (.15, .40, .65):
            box("guard_band" + str(x) + str(z), (x, 3.43, z), (.072, .072, .045), "dark")
    box("packing_top", (-.9, 3.1, .86), (.65, .30, .035), "wood")
    for x in (-1.48, -.32):
        for y in (2.86, 3.34):
            box("packing_leg" + str(x) + str(y), (x, y, .41), (.025, .025, .41), "steel")
    for i, x in enumerate((-1.2, -.65)):
        box("packing_carton" + str(i), (x, 3.1, 1.0), (.15, .14, .10), "carton")

    # Parked hand pallet truck, built from a handful of primitives.
    for y in (2.57, 2.91):
        box("pallet_fork" + str(y), (.50, y, .09), (.43, .065, .035), "yellow")
        geom("pallet_roller" + str(y), "cylinder", "dark",
             fromto=values((.86, y-.065, .055, .86, y+.065, .055)), size=".045")
    box("pallet_base", (.06, 2.74, .16), (.13, .24, .09), "yellow")
    geom("pallet_wheel", "cylinder", "dark",
         fromto="-.01 2.64 .09 -.01 2.84 .09", size=".085")
    bar("pallet_handle_stem", (.02, 2.74, .22), (-.10, 2.74, .90), .025, "dark")
    for y in (2.59, 2.89):
        bar("handle_side" + str(y), (-.10, y, .84), (-.10, y, 1.13), .018, "dark")
    bar("handle_top", (-.10, 2.59, 1.13), (-.10, 2.89, 1.13), .018, "dark")
    bar("handle_bottom", (-.10, 2.59, .84), (-.10, 2.89, .84), .018, "dark")

    visual = root.find("visual")
    visual.find("headlight").attrib.update(ambient=".50 .50 .50", diffuse=".10 .10 .10",
                                          specular=".05 .05 .05")
    add(visual, "quality", shadowsize="4096")
    visual.find("map").set("znear", ".005")
    add(root, "statistic", extent="5", center=".3 0 1")
    key = world.find("light")
    key.attrib.update(pos="1 -1 2.85", dir="-.15 .1 -1", diffuse=".25 .25 .25",
                      specular=".10 .10 .10", castshadow="true", directional="false", cutoff="75", exponent="2")
    add(world, "light", pos="-2 2 3.1", dir=".2 -.2 -1", diffuse=".25 .25 .25",
        specular="0 0 0", castshadow="false", directional="false", cutoff="85")
