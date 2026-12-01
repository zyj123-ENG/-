"""Render selected steering and obstacle frames for visual checks."""

from pathlib import Path

import bpy

here = Path(__file__).resolve().parent
for scene in sorted(bpy.data.scenes,key=lambda s:s.name):
    bpy.context.window.scene = scene
    is_moving = scene.name.startswith("01")
    for frame in ((10,23,100,135,152,216,249) if is_moving else (100,152,216,249)):
        scene.frame_set(frame)
        scene.render.resolution_x = 1100
        scene.render.resolution_y = 620 if frame<46 else 290
        scene.render.image_settings.file_format="PNG"
        prefix = "mov" if is_moving else "lock"
        scene.render.filepath = str(here/f"rough_review_{prefix}_{frame:03d}.png")
        bpy.ops.render.render(write_still=True)
