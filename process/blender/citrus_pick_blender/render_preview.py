"""Write the reviewed scene as an H.264 preview."""

import sys
from pathlib import Path

import bpy


scene = bpy.context.scene
scene.render.filepath = str(Path(sys.argv[sys.argv.index("--")+1]).resolve())
scene.render.image_settings.file_format = "FFMPEG"
scene.render.ffmpeg.format = "MPEG4"
scene.render.ffmpeg.codec = "H264"
scene.render.ffmpeg.constant_rate_factor = "PERC_LOSSLESS"
scene.render.ffmpeg.ffmpeg_preset = "GOOD"
scene.render.ffmpeg.audio_codec = "NONE"
bpy.ops.render.render(animation=True)
