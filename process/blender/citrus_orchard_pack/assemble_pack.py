"""Extend the approved orchard scene through continuous conveying and carton closure."""

import json
import math
import sys
from pathlib import Path

import bpy
from mathutils import Matrix, Quaternion, Vector

HERE = Path(__file__).resolve().parent
FLOW = HERE.parent / "citrus_orchard_flow"
PICKING = HERE.parent / "citrus_pick_blender"
sys.path[:0] = [str(HERE), str(FLOW), str(PICKING)]
from assemble_flow import FRUIT_NAMES, all_curves, fixed_shot, marker
from packing_geometry import LID_OPEN_ANGLE, LOOP_LENGTH, STOP_SWING, belt_path, build_cart
from packing_motion import (
    BELT_SPEED, BELT_TOP, FPS, PACK_PITCH, PACK_X, POCKET_FLOOR, RADIUS,
    ROLLER_RADIUS, Landing, seconds, simulate,
)
from route_model import LAST as OLD_LAST, pick_frame
from scene_common import frame_key


OLD_DEPART = pick_frame(363)
UP = Vector((0., 0., 1.))


def on_frame(scene, frame):
    whole = math.floor(frame)
    scene.frame_set(whole, subframe=frame - whole)


def fruit_hull(radius, q, scale):
    axis = q.inverted() @ UP
    return radius * Vector((axis.x * scale.x, axis.y * scale.y, axis.z * scale.z)).length


def find_landing(scene, cart, fruit, radius):
    def sample(frame):
        on_frame(scene, frame)
        pose = cart.matrix_world.inverted() @ fruit.matrix_world
        pos = pose.translation
        q = pose.to_quaternion().normalized()
        return pos.z - fruit_hull(radius, q, fruit.scale) - BELT_TOP, pos, q

    lo, hi = 631, 660
    assert sample(lo)[0] > 0. and sample(hi)[0] < .002
    hit = next(frame for frame in range(lo + 1, hi + 1) if sample(frame)[0] <= 0.)
    lo, hi = hit - 1., float(hit)
    for _ in range(18):
        middle = (lo + hi) / 2.
        if sample(middle)[0] > 0.:
            lo = middle
        else:
            hi = middle
    hit = (lo + hi) / 2.
    _, position, rotation = sample(hit)
    earlier = sample(hit - .15)[1]
    speed = (position.x - earlier.x) * FPS / .15
    return Landing(hit, position.x, position.y, max(.018, min(.18, speed))), rotation


def extend_cart_route(cart, depart):
    shift = depart - OLD_DEPART
    wheels = [ob for ob in cart.children if ob.name.startswith("接货车轮轴")]
    for obj in [cart, *wheels]:
        for curve in all_curves(obj.animation_data.action):
            for key in curve.keyframe_points:
                if key.co.x >= OLD_DEPART:
                    left, right = key.handle_left.x, key.handle_right.x
                    key.co.x += shift
                    key.handle_left.x = left + shift
                    key.handle_right.x = right + shift
            curve.update()
    track = json.loads((FLOW / "orchard_routes.json").read_text(encoding="utf-8"))["cart"]
    result = {}
    for frame in range(1, OLD_LAST + shift + 1):
        index = max(OLD_DEPART, frame - shift) if frame >= OLD_DEPART else frame
        row = track[index - 1]
        transform = Matrix.Rotation(-row["pitch"], 4, "Y")
        transform.translation = Vector((row["x"], 0, row["z"]))
        result[frame] = transform, transform.to_quaternion()
    return result


def linear_keys(obj, start=1.):
    for curve in all_curves(obj.animation_data.action):
        for key in curve.keyframe_points:
            if key.co.x >= start - .0001:
                key.interpolation = "LINEAR"
        curve.update()


def bake_conveyor(rollers, marks, rig, moves, last):
    for obj in rollers:
        frame_key(obj, "rotation_euler", 1, (0., 0., 0.))
        frame_key(obj, "rotation_euler", last, (0., BELT_SPEED * seconds(last) / ROLLER_RADIUS, 0.))
        linear_keys(obj)
    for obj in marks:
        start = obj["环带起始弧长 m"]
        for frame in range(1, last + 1):
            travel = start + seconds(frame) * BELT_SPEED
            x, z, angle = belt_path(travel)
            frame_key(obj, "location", frame, (x, 0., z))
            frame_key(obj, "rotation_euler", frame, (0., angle + math.tau * int(travel / LOOP_LENGTH), 0.))
        linear_keys(obj)
    for key, obj in rig.items():
        if key == "tray":
            for frame in range(1, last + 1):
                frame_key(obj, "location", frame, (0., moves[key].at(seconds(frame)), 0.))
        else:
            scale = LID_OPEN_ANGLE if key == "lid" else STOP_SWING
            for frame in range(1, last + 1):
                frame_key(obj, "rotation_euler", frame, (0., scale * moves[key].at(seconds(frame)), 0.))
        linear_keys(obj)


def bake_fruits(fruits, landings, quat, rows, order, cart_route):
    last = max(cart_route)
    for index, (object_, landing, local_q) in enumerate(zip(fruits, landings, quat)):
        pocket = order.index(index)
        object_["果盒格位"] = pocket + 1
        object_["落带帧"] = landing.frame
        for curve in all_curves(object_.animation_data.action):
            if curve.data_path not in ("location", "rotation_quaternion"):
                continue
            for key_index in range(len(curve.keyframe_points) - 1, -1, -1):
                key = curve.keyframe_points[key_index]
                if key.co.x > landing.frame:
                    curve.keyframe_points.remove(key, fast=True)
                else:
                    break
            curve.update()
        radius = RADIUS[index]
        first = math.floor(landing.frame)
        position = Vector((landing.x, landing.y, BELT_TOP))
        table, table_q = cart_route[first]
        frame_key(object_, "location", landing.frame, table @ (position + UP * fruit_hull(radius, local_q, object_.scale)))
        frame_key(object_, "rotation_quaternion", landing.frame, table_q @ local_q)
        previous = position.copy()
        past_frame = landing.frame
        settled = ((PACK_X, (pocket - 1) * PACK_PITCH, POCKET_FLOOR + radius), "packed", pocket)
        for frame in range(first + 1, last + 1):
            if frame in rows and index not in rows[frame]:
                continue
            point, stage, _ = rows.get(frame, {}).get(index, settled)
            position = Vector(point)
            position.z -= radius
            if stage != "packed":
                delta = position - previous
                dt = (frame - past_frame) / FPS
                slip = BELT_SPEED * dt * .82 if stage == "belt" else 0.
                if stage == "belt" and abs(delta.x) < .023 * dt:
                    slip *= .50
                rotation_axis = Vector((-delta.y, delta.x - slip, 0.))
                angle = rotation_axis.length / radius
                if angle > 1e-7:
                    local_q = (Quaternion(rotation_axis.normalized(), angle) @ local_q).normalized()
            table, table_q = cart_route[frame]
            center = position + UP * fruit_hull(radius, local_q, object_.scale)
            frame_key(object_, "location", frame, table @ center)
            frame_key(object_, "rotation_quaternion", frame, table_q @ local_q)
            previous, past_frame = position, frame
        linear_keys(object_, landing.frame)


def timeline(scene, events, depart, last):
    camera_collection = bpy.data.objects["舵机开闸与落果"].users_collection[0]
    for tag in list(scene.timeline_markers):
        if tag.frame >= 614 and tag.camera:
            scene.timeline_markers.remove(tag)
    first_chute = round(next(t for stage, _, t in events if stage == "chute") * FPS + 1)
    packed = [round(t * FPS + 1) for stage, _, t in events if stage == "packed"]
    receive = fixed_shot("箱底开闸｜向运行中的带面落果", camera_collection, 614, 661,
                         (.746, .434, .367), (.415, .009, .133),
                         (.720, .392, .349), (.413, .012, .129), 51)
    marker(scene, receive, "三颗柑橘先后落到连续输送带", 614)
    merge = fixed_shot("俯视｜输送带收窄并成单列", camera_collection, 662, first_chute - 2,
                       (.538, .325, .598), (.477, 0., .077),
                       (.583, .304, .593), (.491, 0., .080), 48)
    marker(scene, merge, "收窄导轨，拨片放行单颗柑橘", 662)
    index = fixed_shot("出口特写｜滑台逐格对准", camera_collection, first_chute - 1, packed[-1] + 3,
                       (.369, .136, .650), (.585, 0., .086),
                       (.384, .108, .630), (.588, 0., .090), 54)
    marker(scene, index, "从同一出口逐颗进入三格果盒", first_chute - 1)
    case = fixed_shot("装满｜横移回中、合上扣盖", camera_collection, packed[-1] + 4, depart - 5,
                      (.735, .077, .560), (.612, 0., .099),
                      (.716, .065, .527), (.622, 0., .098), 64)
    marker(scene, case, "三格装满，果盒回中并扣盖", packed[-1] + 4)
    departing = fixed_shot("两车同框｜果盒装满后离场", camera_collection, depart - 4, last,
                           (.195, -1.65, 1.238), (.315, 0., .262),
                           (.37, -1.72, 1.315), (.622, 0., .253), 33)
    marker(scene, departing, "接货机器人载着封好的果盒驶离", depart - 4)
    for slot, frame in enumerate(packed, 1):
        scene.timeline_markers.new(f"第 {slot} 格到位", frame=frame)


def assemble(destination):
    scene = bpy.context.scene
    assert scene.frame_end == OLD_LAST and scene.render.fps == FPS
    cart = bpy.data.objects["接货车移动"]
    fruits = [bpy.data.objects[n] for n in FRUIT_NAMES]
    detected = [find_landing(scene, cart, obj, radius) for obj, radius in zip(fruits, RADIUS)]
    landings, orientations = zip(*detected)
    rows, moves, events, order, depart = simulate(landings)
    cart_route = extend_cart_route(cart, depart)
    last = max(cart_route)
    scene.frame_end = last
    scene.frame_set(1)
    rollers, marks, rig = build_cart(cart)
    bake_conveyor(rollers, marks, rig, moves, last)
    bake_fruits(fruits, landings, orientations, rows, order, cart_route)
    timeline(scene, events, depart, last)
    scene.name = "果园小道｜越障扭摘、连续输送及分果装盒"
    scene["设备配合"] = "采摘车扭摘入箱。接货小车连续接料输送，经收窄导轨并成单列、拨片分果、横移滑台逐格装盒，合盖后驶离。"
    scene["装盒演示"] = "单列三格果盒。输送带全片持续运转，分果拨片控制放果间隔，果盒每次移动一个格距。"
    scene["输送带线速度 m/s"] = BELT_SPEED
    scene["果盒格距 mm"] = PACK_PITCH * 1000.
    scene["载果离场起始帧"] = depart
    scene["果盒装载帧"] = [round(t * FPS + 1) for tag, _, t in events if tag == "packed"]
    scene.frame_set(1)
    scene.render.filepath = "//果园全流程_传送带分果装盒_"
    bpy.ops.object.select_all(action="DESELECT")
    bpy.context.preferences.filepaths.save_version = 0
    bpy.ops.wm.save_as_mainfile(filepath=str(destination), compress=True)
    print("Landings", [round(item.frame, 3) for item in landings], flush=True)
    print("Packing sequence", [(key, index, round(FPS * t + 1, 2)) for key, index, t in events], flush=True)
    print("Departure and final frames", depart, last, flush=True)


if __name__ == "__main__":
    assemble(Path(sys.argv[sys.argv.index("--") + 1]).resolve())
