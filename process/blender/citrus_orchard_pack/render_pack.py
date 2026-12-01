"""Render the pack revision as review stills or a self-contained H.264 video."""

import sys
from pathlib import Path

import bpy


arguments = sys.argv[sys.argv.index("--") + 1:]
destination = Path(arguments[0]).resolve()
destination.parent.mkdir(parents=True, exist_ok=True)
scene = bpy.context.scene
render = scene.render
if len(arguments) > 1:
    render.image_settings.file_format = "PNG"
    render.resolution_percentage = 78
    for value in arguments[1:]:
        scene.frame_set(int(value))
        render.filepath = str(destination.parent / f"{destination.name}{int(value):04d}.png")
        bpy.ops.render.render(write_still=True)
else:
    render.image_settings.file_format = "FFMPEG"
    render.ffmpeg.format = "MPEG4"
    render.ffmpeg.codec = "H264"
    render.ffmpeg.constant_rate_factor = "HIGH"
    render.ffmpeg.audio_codec = "NONE"
    render.filepath = str(destination)
    bpy.ops.render.render(animation=True)
