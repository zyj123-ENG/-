"""Render the steering clip and the two synchronized comparison panels."""

import sys
from pathlib import Path

import bpy


HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
from rough_kinematics import DRIVE_START, FRAMES
from make_rough_blender import PANEL_HEIGHT


def encode(scene,prefix,first,last,height):
    bpy.context.window.scene = scene
    scene.frame_start = first
    scene.frame_end = last
    scene.render.resolution_x = 1280
    scene.render.resolution_y = height
    scene.render.image_settings.file_format = "FFMPEG"
    scene.render.ffmpeg.format = "MPEG4"
    scene.render.ffmpeg.codec = "H264"
    scene.render.ffmpeg.constant_rate_factor = "PERC_LOSSLESS"
    scene.render.ffmpeg.ffmpeg_preset = "GOOD"
    scene.render.ffmpeg.audio_codec = "NONE"
    scene.render.filepath = str(HERE/prefix)
    bpy.ops.render.render(animation=True,scene=scene.name)


active = next(s for s in bpy.data.scenes if s.name.startswith("01"))
locked = next(s for s in bpy.data.scenes if s.name.startswith("02"))
encode(active,"steering_",1,DRIVE_START-1,720)
encode(active,"moving_panel_",DRIVE_START,FRAMES,PANEL_HEIGHT)
encode(locked,"locked_panel_",DRIVE_START,FRAMES,PANEL_HEIGHT)
