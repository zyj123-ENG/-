"""Verify the handoffs and ground contact across the integrated Blender timeline."""

import json
import math
import sys
from pathlib import Path

import bpy
import numpy as np
from mathutils import Vector


HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE),str(HERE.parent/"citrus_chassis_rough")]
from rough_kinematics import WHEELS_MM
from route_model import CART_DOCK_X, DRIVE_END, LAST, pick_frame, profile


scene = bpy.context.scene
picker = bpy.data.objects["采摘车车架｜世界基准"]
cart = bpy.data.objects["接货车移动"]
grip = bpy.data.objects["夹持中心｜果实跟随参考"]
roll = bpy.data.objects["末端旋转轴｜夹紧后扭摘"]
gate = bpy.data.objects["舵机轴｜箱底旋转挡板"]
names = ("本次采摘柑橘","箱内已采果 A","箱内已采果 B")
fruits = [bpy.data.objects[n] for n in names]
routes = json.loads((HERE/"orchard_routes.json").read_text(encoding="utf-8"))
bias = routes["level_bias"]
assert scene.frame_end == LAST
assert len(bpy.data.libraries) == 0


def supported_height(x,r):
    u = np.linspace(-r,r,241)
    return max(profile(x+u)+np.sqrt(np.maximum(0,r*r-u*u)))+bias


def sample_wheels(tracks):
    wheels = {
        key:bpy.data.objects["近侧｜"+title+"滚动轴"]
        for key,title in (("left","车头舵轮"),("middle","中间全向轮"),("right","果箱端舵轮"))
    }
    error = 0.
    for frame in range(1,DRIVE_END+1,4):
        scene.frame_set(frame)
        assert abs(picker.location.x-tracks[frame-1]["x"])<.000002
        for key,obj in wheels.items():
            center = obj.matrix_world.translation
            actual_gap = center.z-supported_height(center.x,WHEELS_MM[key][-1]*.001)
            error = max(error,abs(actual_gap))
    assert error < .0002
    scene.frame_set(DRIVE_END)
    assert picker.location.length < .000005
    assert max(abs(angle) for angle in picker.rotation_euler) < .000005
    return error


ground_error = sample_wheels(routes["picker"])
scene.frame_set(pick_frame(58))
assert (fruits[0].matrix_world.translation-grip.matrix_world.translation).length<.00015
assert (grip.matrix_world.translation-Vector((-.2972,-.0485,.6327))).length < .001
scene.frame_set(pick_frame(92))
assert abs(math.degrees(roll.rotation_axis_angle[0])-58)<.02
scene.frame_set(pick_frame(207))
assert (fruits[0].location-Vector((.247,-.010,.464))).length < .001
assert cart.location.x > 3.3
scene.frame_set(pick_frame(226))
assert .12 < fruits[0].location.z < .19
assert fruits[0].location.x>.29

station = pick_frame(287)
scene.frame_set(station)
assert abs(cart.location.x-CART_DOCK_X)<1e-5
assert abs(cart.location.z-bias)<1e-5
assert abs(cart.rotation_euler.y)<1e-5

wheels = [o for o in cart.children if o.name.startswith("接货车轮轴")]
error_cart = 0.
for frame in range(pick_frame(222),LAST+1,3):
    scene.frame_set(frame)
    for wheel in wheels:
        pos = wheel.matrix_world.translation
        error_cart = max(error_cart,abs(pos.z-supported_height(pos.x,.033)))
assert error_cart < .0002

scene.frame_set(pick_frame(347))
assert math.degrees(gate.rotation_axis_angle[0])<-105.
inverse = cart.matrix_world.inverted()
placed = [inverse @ fruit.matrix_world.translation for fruit in fruits]
for xyz in placed:
    assert abs(xyz.x)<.130 and abs(xyz.y)<.092 and .082<xyz.z<.094
scene.frame_set(LAST)
assert abs(gate.rotation_axis_angle[0])<.0001
assert cart.location.x>1.3
inverse = cart.matrix_world.inverted()
for xyz,fruit in zip(placed,fruits):
    assert (xyz-(inverse@fruit.matrix_world.translation)).length < .0004
print("Picking tires and cart wheels follow the shared terrain within millimetres",
      round(ground_error*1000,5),round(error_cart*1000,5))
print("Pick, stem twist, drop, dock, unload and loaded departure all verified")
