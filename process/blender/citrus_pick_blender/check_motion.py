"""Check sampled clearances and trace the picked fruit through the hand-off."""

import bpy
from mathutils.bvhtree import BVHTree


scene = bpy.context.scene
fruit = bpy.data.objects["本次采摘柑橘"]
cart = bpy.data.objects["接货车移动"]
gate = bpy.data.objects["舵机轴｜箱底旋转挡板"]
parts = {int(obj.name.split(" | ")[0]): obj for obj in bpy.data.objects
         if "STEP product" in obj and obj.type == "MESH"}
depsgraph = bpy.context.evaluated_depsgraph_get()
arm = tuple(range(112,140)) + tuple(range(141,160)) + (166,170,175,176,179,180)
trees = {index: BVHTree.FromObject(parts[index],depsgraph) for index in arm if index in parts}
closest = .1
for tick in range(134*4, 145*4):
    frame, quarter = divmod(tick,4)
    scene.frame_set(frame, subframe=quarter/4)
    fruit_center = fruit.matrix_world.translation
    possible = []
    for index, tree in trees.items():
        world = parts[index].matrix_world
        loc = world.inverted() @ fruit_center
        _, _, _, distance = tree.find_nearest(loc,.026)
        if distance is not None:
            possible.append((index,round(distance*1000,2)))
            if frame >= 135:
                closest=min(closest,distance)
    if quarter == 0:
        print(frame,tuple(round(c,3) for c in fruit_center),possible)
assert closest >= .0219, f"Unexpected arm contact during release: {closest*1000:.2f} mm"
print("Sampled release clearance (mm)", round(closest*1000,2))

scene.frame_set(1)
assert (fruit.location-bpy.data.objects["夹持中心｜果实跟随参考"].matrix_world.translation).length > .07
scene.frame_set(73)
assert (fruit.location-bpy.data.objects["夹持中心｜果实跟随参考"].matrix_world.translation).length < .0001
scene.frame_set(269)
positions = [bpy.data.objects[name].location.copy() for name in
             ("本次采摘柑橘","箱内已采果 A","箱内已采果 B")]
for xyz in positions:
    assert abs(xyz.x-cart.location.x)<.132 and abs(xyz.y)<.091 and .081<xyz.z<.105
scene.frame_set(322)
assert abs(gate.rotation_axis_angle[0]) < .001
for xyz, name in zip(positions,("本次采摘柑橘","箱内已采果 A","箱内已采果 B")):
    target = bpy.data.objects[name].location
    assert abs(target.x-xyz.x-.818) < .0001
    assert abs(target.z-xyz.z) < .0001
print("Pick, loaded tray and final carry assertions passed")
