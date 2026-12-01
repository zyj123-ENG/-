"""Render the imported CAD rest pose at several viewing angles."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import bpy
from scene_common import camera, collection, load_robot, pivot, set_shade_workbench


here = Path(__file__).resolve().parent
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
cad = collection("CAD")
views = collection("Views")
root = pivot("Vehicle origin", (0, 0, 0), cad)
objects = load_robot(here / "mesh" / "assembly.json", cad, root)
for index, obj in objects.items():
    if obj.type == "MESH":
        obj.color = (.27, .39, .45, 1) if index <= 3 else (.53, .59, .61, 1)
        if index in (148,149,150,153,154,155,156,157,158,159):
            obj.color = (.83, .25, .07, 1)
        if index == 162:
            obj.color = (.26, .45, .29, 1)
        if index == 184:
            obj.color = (.95, .51, .07, 1)
set_shade_workbench(scene)
scene.world = bpy.data.worlds.new("Inspection backdrop")
scene.world.color = (.22, .27, .33)
scene.render.resolution_x = 1000
scene.render.resolution_y = 850
scene.render.resolution_percentage = 100
scene.render.image_settings.file_format = "PNG"
for label, loc, target, ortho in [
    ("side", (0.0, -2.0, .41), (0.02, 0, .36), 1.05),
    ("hero", (-1.00, -1.8, 1.15), (.03, 0, .30), 1.05),
    ("rear", (1.36, -1.50, 1.40), (.20, 0, .25), .99),
    ("claw", (-.93, -.83, .83), (-.265, -.04, .635), .37),
]:
    scene.camera = camera(label, loc, target, views, ortho=ortho)
    scene.render.filepath = str(here / f"cad_{label}.png")
    bpy.ops.render.render(write_still=True)
