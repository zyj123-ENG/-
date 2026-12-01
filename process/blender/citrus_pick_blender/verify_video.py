"""Decode selected frames from the exported MP4 and verify its dimensions."""

import bpy
import sys
from pathlib import Path


options = sys.argv[sys.argv.index("--")+1:]
clip_path = Path(options[0])
frame_count = int(options[1]) if len(options)>1 else 322
sample_frames = [int(frame) for frame in options[2:]] or [58,139,235,251,frame_count]
bpy.ops.wm.read_factory_settings(use_empty=True)
clip = bpy.data.movieclips.load(str(clip_path))
print("MP4 dimensions", list(clip.size), "frames", clip.frame_duration, "fps",clip.fps)
assert tuple(clip.size) == (1280,720)
assert clip.frame_duration == frame_count
assert abs(clip.fps-20)<.01
scene = bpy.context.scene
editor = scene.sequence_editor_create()
available_strips = editor.strips if hasattr(editor,"strips") else editor.sequences
movie = available_strips.new_movie("Export QA",str(clip_path),channel=1,frame_start=1)
assert movie.frame_duration == frame_count
scene.render.use_sequencer = True
scene.render.engine = "BLENDER_WORKBENCH"
scene.render.resolution_x = 1280
scene.render.resolution_y = 720
scene.render.resolution_percentage = 75
scene.render.fps = 20
scene.view_settings.view_transform = "Standard"
scene.render.image_settings.file_format = "PNG"
for frame in sample_frames:
    scene.frame_set(frame)
    scene.render.filepath = str(clip_path.with_name(f"decoded_{frame:04d}.png"))
    bpy.ops.render.render(write_still=True)
