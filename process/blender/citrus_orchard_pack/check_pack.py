"""Check the delivered conveyor animation against the orchard and carton in Blender."""

import json
import math
import sys
from pathlib import Path

import bpy
import numpy as np
from mathutils import Vector

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE)]
from assemble_pack import FLOW, FRUIT_NAMES, OLD_DEPART, fruit_hull, on_frame
from packing_geometry import LID_HEIGHT, LOOP_LENGTH, belt_path
from packing_motion import (
    BELT_HALF_WIDTH, BELT_SPEED, BELT_TOP, FPS, FRONT_STOP, PACK_PITCH, PACK_X,
    POCKET_FLOOR, RADIUS, ROLLER_RADIUS, seconds,
)
from route_model import CART_DOCK_X, DRIVE_END, LAST, pick_frame, profile, terrain_surface


scene = bpy.context.scene
cart = bpy.data.objects["接货车移动"]
picker = bpy.data.objects["采摘车车架｜世界基准"]
grip = bpy.data.objects["夹持中心｜果实跟随参考"]
roll = bpy.data.objects["末端旋转轴｜夹紧后扭摘"]
gate = bpy.data.objects["舵机轴｜箱底旋转挡板"]
forward_stop = bpy.data.objects["出口放行｜拨片转轴"]
carrier = bpy.data.objects["三工位果盒｜横向滑台"]
lid = bpy.data.objects["果盒翻盖｜铰轴"]
fruits = [bpy.data.objects[name] for name in FRUIT_NAMES]
marks = [obj for obj in bpy.data.objects if obj.name.startswith("输送带纹路 ")]
roller = bpy.data.objects["头部驱动滚筒"]
wheels = [obj for obj in cart.children if obj.name.startswith("接货车轮轴")]
routes = json.loads((FLOW / "orchard_routes.json").read_text(encoding="utf-8"))
bias = routes["level_bias"]
depart = scene["载果离场起始帧"]
last = scene.frame_end
arrival_frames = list(scene["果盒装载帧"])
assert scene.render.fps == FPS and last == depart + LAST - OLD_DEPART
assert len(marks) == 24 and len(wheels) == 4 and len(bpy.data.libraries) == 0
assert sorted(obj["果盒格位"] for obj in fruits) == [1, 2, 3]

scene.frame_set(1)
assert picker.location.x > 2.5
scene.frame_set(DRIVE_END)
assert picker.location.length < .000005
scene.frame_set(pick_frame(58))
assert (fruits[0].matrix_world.translation - grip.matrix_world.translation).length < .00015
scene.frame_set(pick_frame(92))
assert abs(math.degrees(roll.rotation_axis_angle[0]) - 58.) < .02
scene.frame_set(pick_frame(207))
assert (fruits[0].location - Vector((.247, -.010, .464))).length < .001
scene.frame_set(pick_frame(287))
assert abs(cart.location.x - CART_DOCK_X) < .00001
scene.frame_set(pick_frame(330))
assert math.degrees(gate.rotation_axis_angle[0]) < -108.

for index, obj in enumerate(fruits):
    frame = obj["落带帧"]
    on_frame(scene, frame)
    local = cart.matrix_world.inverted() @ obj.matrix_world
    r_z = fruit_hull(RADIUS[index], local.to_quaternion().normalized(), obj.scale)
    assert abs(local.translation.z - r_z - BELT_TOP) < .0003
    assert local.translation.x < -.078 and abs(local.translation.y) < BELT_HALF_WIDTH - RADIUS[index]

min_gap = 1.
crossings = {}
previous = {}
max_load_step = 0.
for frame in range(645, last + 1):
    scene.frame_set(frame)
    to_cart = cart.matrix_world.inverted()
    locations = {}
    for index, obj in enumerate(fruits):
        if frame + 1. < obj["落带帧"]:
            continue
        local = to_cart @ obj.matrix_world.translation
        locations[index] = local
        if abs(local.x - FRONT_STOP) <= .010 and index not in crossings:
            assert math.degrees(forward_stop.rotation_euler.y) < -78., (frame, index, local)
            assert abs(local.y) < .011
            crossings[index] = frame
        if index in previous and frame > obj["落带帧"] + 2.:
            max_load_step = max(max_load_step, (local - previous[index]).length)
    for index, a in locations.items():
        for second, b in locations.items():
            if index < second:
                min_gap = min(min_gap, (a - b).length - RADIUS[index] - RADIUS[second])
    previous = locations

assert min_gap > -.0009, ("Fruit-to-fruit clearance mm", min_gap * 1000.)
assert max_load_step < .017, ("Maximum per-frame fruit displacement mm", max_load_step * 1000.)
assert len(crossings) == 3 and len(set(crossings.values())) == 3

ordered = sorted(fruits, key=lambda obj: obj["果盒格位"])
for pocket, (obj, frame) in enumerate(zip(ordered, arrival_frames)):
    scene.frame_set(frame + 1)
    expected_x = PACK_X
    box_space = carrier.matrix_world.inverted() @ obj.matrix_world
    r_z = fruit_hull(RADIUS[fruits.index(obj)], box_space.to_quaternion().normalized(), obj.scale)
    assert abs(box_space.translation.x - expected_x) < .00035
    assert abs(box_space.translation.y - (pocket - 1) * PACK_PITCH) < .00035
    assert abs(box_space.translation.z - r_z - POCKET_FLOOR) < .00035
    assert abs(carrier.location.y - (1 - pocket) * PACK_PITCH) < .00035
    assert math.degrees(lid.rotation_euler.y) > 113.

scene.frame_set(depart - 6)
assert abs(cart.location.x - CART_DOCK_X) < .00001
assert abs(lid.rotation_euler.y) < .0001 and abs(carrier.location.y) < .0001
assert abs(gate.rotation_axis_angle[0]) < .0001
packed = [carrier.matrix_world.inverted() @ obj.matrix_world.translation for obj in ordered]

mark_errors = []
for frame in (1, 502, 616, 648, 681, 706, 752, 783, depart - 1, depart + 17, last):
    scene.frame_set(frame)
    assert abs(roller.rotation_euler.y - seconds(frame) * BELT_SPEED / ROLLER_RADIUS) < .0001
    for mark in marks:
        travel = (mark["环带起始弧长 m"] + seconds(frame) * BELT_SPEED) % LOOP_LENGTH
        x, z, _ = belt_path(travel)
        mark_errors.append(math.hypot(mark.location.x - x, mark.location.z - z))
assert max(mark_errors) < .00001

terrain_gap = 0.
module_clearance = 1.
arc = np.linspace(-.033, .033, 241)
circle = np.sqrt(np.maximum(0., .033 ** 2 - arc ** 2))
support_parts = [bpy.data.objects[name] for name in (
    "接货车下车架", "果盒横移传动｜底座", "果盒横移传动｜步进执行器",
    "果盒横移导杆", "果盒横移导杆.001", "防撞保险杠", "防撞保险杠.001",
)]
for frame in range(pick_frame(222), last + 1, 2):
    scene.frame_set(frame)
    for wheel in wheels:
        pos = wheel.matrix_world.translation
        terrain_gap = max(terrain_gap, abs(pos.z - float(max(profile(pos.x + arc) + circle)) - bias))
    for part in support_parts:
        for local in part.bound_box:
            p = part.matrix_world @ Vector(local)
            module_clearance = min(module_clearance, p.z - float(terrain_surface(p.x, p.y, bias)))
assert terrain_gap < .0002
assert module_clearance > .001, ("Ground clearance mm", module_clearance * 1000.)

scene.frame_set(last)
assert cart.location.x > 1.3
assert abs(lid.rotation_euler.y) < .0001
for part, previous in zip(ordered, packed):
    p = carrier.matrix_world.inverted() @ part.matrix_world.translation
    assert (p - previous).length < .00025
    assert p.z < LID_HEIGHT - .028
assert sorted(round(pos.y * 1000.) for pos in packed) == [-61, 0, 61]
print("Conveyor runs at {:.0f} mm/s through the full scene".format(BELT_SPEED * 1000.))
print("All three fruits settled in separate compartments at frames", arrival_frames)
print("Minimum cart body ground clearance {:.2f} mm; checked wheel support and closed-carton departure".format(module_clearance * 1000.))
print("All packing checks passed. Frames", last)
