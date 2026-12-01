"""Assemble the steering introduction and aligned side-view comparisons."""

import sys
from pathlib import Path

import bpy


HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
from rough_kinematics import DRIVE_START, FPS, FRAMES
from make_rough_blender import PANEL_HEIGHT


bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.frame_start = 1
scene.frame_end = FRAMES
scene.render.fps = FPS
scene.render.resolution_x = 1280
scene.render.resolution_y = 720
scene.render.resolution_percentage = 100
scene.render.engine = "BLENDER_WORKBENCH"
scene.render.use_sequencer = True
scene.view_settings.view_transform = "Standard"
scene.view_settings.look = "None"
strips = scene.sequence_editor_create().strips


def movie(prefix,first,last,channel,offset):
    clip_path = HERE/f"{prefix}_{first:04d}-{last:04d}.mp4"
    strip = strips.new_movie(prefix,str(clip_path),channel=channel,frame_start=first)
    assert strip.frame_duration == last-first+1, prefix
    strip.blend_type = "ALPHA_OVER"
    strip.transform.offset_y = offset
    return strip


def overlay(name,first,last,channel):
    strip = strips.new_image(name,str(HERE/f"{name}.png"),channel=channel,frame_start=first)
    strip.frame_final_duration = last-first+1
    strip.blend_type = "ALPHA_OVER"
    return strip


movie("steering",1,DRIVE_START-1,1,0)
movie("moving_panel",DRIVE_START,FRAMES,1,360-40-PANEL_HEIGHT/2)
movie("locked_panel",DRIVE_START,FRAMES,2,-360+PANEL_HEIGHT/2)
overlay("steering_title",1,DRIVE_START-1,3)
overlay("comparison_titles",DRIVE_START,FRAMES,4)

output = Path(sys.argv[sys.argv.index("--")+1])
if len(sys.argv) > sys.argv.index("--")+2 and sys.argv[sys.argv.index("--")+2]=="review":
    scene.render.image_settings.file_format = "PNG"
    for frame in (23,100,152,216):
        scene.frame_set(frame)
        scene.render.filepath = str(HERE/f"comparison_review_{frame:03d}.png")
        bpy.ops.render.render(write_still=True)
else:
    scene.render.image_settings.file_format = "FFMPEG"
    scene.render.ffmpeg.format = "MPEG4"
    scene.render.ffmpeg.codec = "H264"
    scene.render.ffmpeg.constant_rate_factor = "PERC_LOSSLESS"
    scene.render.ffmpeg.ffmpeg_preset = "GOOD"
    scene.render.ffmpeg.audio_codec = "NONE"
    scene.render.filepath = str(output)
    bpy.ops.render.render(animation=True)
