"""Verify the twist, low release pose and transfer in the revised Blender project."""

import math
from itertools import combinations

import bpy
from mathutils import Vector
from mathutils.bvhtree import BVHTree


scene = bpy.context.scene
fruit = bpy.data.objects["本次采摘柑橘"]
grip = bpy.data.objects["夹持中心｜果实跟随参考"]
j0 = bpy.data.objects["J0 回转轴｜树枝与果箱之间转送"]
roll = bpy.data.objects["末端旋转轴｜夹紧后扭摘"]
edge = bpy.data.objects["枝端果柄｜分离端"]
cart = bpy.data.objects["接货车移动"]
gate = bpy.data.objects["舵机轴｜箱底旋转挡板"]
parts = {int(obj.name.split(" | ")[0]): obj for obj in bpy.data.objects
         if "STEP product" in obj and obj.type == "MESH"}


def stem_end():
    return edge.matrix_world @ Vector((0,0,.5))


scene.frame_set(58)
start = fruit.matrix_world.translation.copy()
start_q = fruit.matrix_world.to_quaternion()
for frame in range(58,93):
    scene.frame_set(frame)
    assert (fruit.matrix_world.translation-grip.matrix_world.translation).length < .0001
    assert (fruit.matrix_world.translation-start).length < .003
    if frame < 92:
        assert (stem_end()-(grip.matrix_world @ Vector((.0008,0,.0238)))).length < .0002
assert math.degrees(roll.rotation_axis_angle[0]) > 57.5
assert start_q.rotation_difference(fruit.matrix_world.to_quaternion()).angle > .96
assert (stem_end()-(grip.matrix_world @ Vector((.0008,0,.0238)))).length > .011

scene.frame_set(207)
assert math.degrees(j0.rotation_axis_angle[0]) > 171.0
opening_normal = Vector((-.2489,0.,.9686)).normalized()
opening_origin = gate.matrix_world.translation
fruit_base_height = min((fruit.matrix_world @ v.co - opening_origin).dot(opening_normal)
                        for v in fruit.data.vertices)
release_gap = fruit_base_height - .3022
assert .018 < release_gap < .037, release_gap
print("J0 yaw (deg)",round(math.degrees(j0.rotation_axis_angle[0]),2))
print("End-effector turn at the break (deg)",58)
print("Fruit-to-rim release gap (mm)", round(1000*release_gap,2))

depsgraph = bpy.context.evaluated_depsgraph_get()
edge_parts = tuple(range(112,140)) + tuple(range(141,160)) + (166,170,176,179,180)
trees = {index: BVHTree.FromObject(parts[index],depsgraph) for index in edge_parts}
min_distance=.1
for tick in range(207*4,216*4):
    frame, sub = divmod(tick,4)
    scene.frame_set(frame,subframe=sub/4)
    for index, tree in trees.items():
        local = parts[index].matrix_world.inverted() @ fruit.matrix_world.translation
        _,_,_,distance = tree.find_nearest(local,.035)
        if distance is not None:
            min_distance = min(min_distance,distance)
            if distance < .022 and sub == 0:
                print("Nearby gripper part",frame,index,round(distance*1000,2))
print("Minimum release clearance from gripper surfaces (mm)", min_distance*1000)
assert min_distance >= .022, min_distance


def world_mesh(obj):
    points = [obj.matrix_world@v.co for v in obj.data.vertices]
    obj.data.calc_loop_triangles()
    triangles = [t.vertices[:] for t in obj.data.loop_triangles]
    return BVHTree.FromPolygons(points,triangles,all_triangles=True)


bin_mesh = world_mesh(parts[162])
bin_hits = []
for frame in (166,175,182,186,190,193,196,199,202,205,207,210,216,219,224,232):
    scene.frame_set(frame)
    for index in (*range(112,116),*range(141,160)):
        if bin_mesh.overlap(world_mesh(parts[index])):
            bin_hits.append((frame,index))
print("Sampled wrist/hand intersections with bin",bin_hits)
assert not bin_hits, bin_hits

fruit_names = ("本次采摘柑橘","箱内已采果 A","箱内已采果 B")
for frame in range(207,401,2):
    scene.frame_set(frame)
    for a,b in combinations(fruit_names,2):
        assert (bpy.data.objects[a].location-bpy.data.objects[b].location).length > .044
scene.frame_set(347)
positions = [bpy.data.objects[name].location.copy() for name in fruit_names]
for xyz in positions:
    assert abs(xyz.x-cart.location.x)<.132 and abs(xyz.y)<.091 and .081<xyz.z<.105
scene.frame_set(400)
assert abs(gate.rotation_axis_angle[0]) < .001
for xyz, name in zip(positions,fruit_names):
    target = bpy.data.objects[name].location
    assert abs(target.x-xyz.x-.818) < .0001
    assert abs(target.z-xyz.z) < .0001
print("The picked fruit and two preloaded fruits followed the receiving cart")
