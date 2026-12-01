"""Confirm that the Blender controls reproduce the solved suspension motion."""

import json
import math
import sys
from pathlib import Path

import bpy
from mathutils import Vector


HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
from make_rough_blender import GROUP_NAMES, TAGS
from rough_kinematics import AXLE_DIRECTIONS, FORWARD_X, GROUP_PIVOTS, PINS


motion = json.loads((HERE/"rough_motion.json").read_text(encoding="utf-8"))["frames"]
route = [row["x"] for row in motion]
assert FORWARD_X < 0. and all(a>=b for a,b in zip(route,route[1:]))
hinges = {
    "O":("La","Lb"),"U":("Lb","Lc","Ld"),"A":("La","Lh","Li"),
    "AU":("Lc","Li"),"AX":("Li","Lj"),"LT":("Lj","Lk"),"LB":("Lh","Lk"),
    "B":("La","Le"),"BU":("Ld","Le"),"BX":("Le","Lf"),"RT":("Lf","Lg"),
    "RB":("La","Lg"),
}


def get_obj(scene,name):
    return next(obj for obj in scene.objects if obj.name.split(".")[0]==name)


def at_hinge(controls,key,group):
    pin = PINS[key]-PINS[GROUP_PIVOTS[group]]
    return controls[group].matrix_world @ Vector((pin[0],0.,pin[1]))


max_closure, max_center_offset = 0.,0.
for phase in ("moving","locked"):
    scene = next(s for s in bpy.data.scenes if s.name.startswith("01" if phase=="moving" else "02"))
    bpy.context.window.scene = scene
    root = get_obj(scene,"车架运动基准｜Lb 固定在此")
    if phase=="moving":
        scene.frame_set(1)
        for wheel in ("left","right"):
            obj = get_obj(scene,TAGS[wheel]+"｜朝向箭头").evaluated_get(scene.view_layers[0].depsgraph)
            arrow_tip = obj.matrix_world@obj.data.vertices[3].co
            arrow_tail = obj.matrix_world@obj.data.vertices[0].co
            assert arrow_tip.x-arrow_tail.x < -.071
    for side in ("near","far"):
        controls = {k:get_obj(scene,f"{TAGS[side]}｜{v}") for k,v in GROUP_NAMES.items()}
        wheel_controls = {w:get_obj(scene,f"{TAGS[side]}｜{TAGS[w]}滚动轴")
                          for w in ("left","middle","right")}
        steer_controls = {w:get_obj(scene,f"{TAGS[side]}｜{TAGS[w]}舵向轴")
                          for w in ("left","right")}
        for frame in (1,10,23,46,89,108,132,152,193,216,248,281,307,330):
            scene.frame_set(frame)
            row = motion[frame-1]
            depsgraph = scene.view_layers[0].depsgraph
            evaluated_root = root.evaluated_get(depsgraph)
            evaluated_controls = {name:obj.evaluated_get(depsgraph)
                                  for name,obj in controls.items()}
            assert abs(evaluated_root.location.x-row["x"])<.000002, (
                phase,side,frame,root.name,evaluated_root.location.x,row["x"],scene.frame_current
            )
            for key,members in hinges.items():
                position = at_hinge(evaluated_controls,key,members[0])
                for neighbour in members[1:]:
                    distance = (position-at_hinge(evaluated_controls,key,neighbour)).length
                    max_closure = max(max_closure,distance)
            for wheel,obj in wheel_controls.items():
                actual = obj.evaluated_get(depsgraph).matrix_world.translation
                x,z = row[phase]["wheels"][wheel]["center"]
                off = math.hypot(actual.x-x,actual.z-z)
                max_center_offset = max(max_center_offset,off)
            for wheel,obj in steer_controls.items():
                axis = obj.evaluated_get(depsgraph).matrix_basis.to_3x3() @ Vector(AXLE_DIRECTIONS[side])
                if frame>=46:
                    assert abs(axis.x)<.00015 and abs(axis.z)<.00015
        a = steer_controls["left"]
        scene.frame_set(10)
        first_heading = a.evaluated_get(depsgraph).rotation_axis_angle[0]
        scene.frame_set(23)
        last_heading = a.evaluated_get(depsgraph).rotation_axis_angle[0]
        assert math.degrees(last_heading-first_heading)>40
        scene.frame_set(330)
        for obj in wheel_controls.values():
            assert obj.evaluated_get(depsgraph).rotation_axis_angle[0] < -30.
print("Maximum projected hinge closure mismatch (mm)", max_closure*1000)
print("Maximum solved / Blender wheel-center mismatch (mm)",max_center_offset*1000)
assert max_closure < .000004
assert max_center_offset < .00014
print("Both rigged scenes and all steering axes passed")
