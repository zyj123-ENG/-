"""Find a release path with clearance around the exact tessellated gripper."""

import math

import bpy
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree


bpy.context.scene.frame_set(135)
grip = bpy.data.objects["夹持中心｜果实跟随参考"]
elbow = bpy.data.objects["J3 肘轴｜采摘机械臂"]
parts = {int(obj.name.split(" | ")[0]): obj for obj in bpy.data.objects
         if "STEP product" in obj and obj.type=="MESH"}
dep = bpy.context.evaluated_depsgraph_get()
indices = tuple(range(112,140)) + tuple(range(141,160)) + (166,170,176,179,180)
trees=[]
for index in indices:
    obj=parts[index]
    trees.append((index, BVHTree.FromObject(obj,dep), obj.matrix_world.inverted()))
center=elbow.matrix_world.translation.copy()
release=grip.matrix_world.translation.copy()
for dx in (0, .08, .15, .23, -.08):
    print("horizontal speed",dx)
    for j in range(1,13):
        t=j/40
        p=release+Vector((dx*t,0,-4.905*t*(t+.005)))
        valid=[]
        for angle in range(77,123):
            rel=Matrix.Rotation(math.radians(105-angle),3,'Y')@(p-center)+center
            nearest = [.026]
            for _, bvh, inv in trees:
                _,_,_,distance=bvh.find_nearest(inv@rel,.025)
                if distance is not None:
                    nearest.append(distance)
            if min(nearest) > .0237:
                valid.append(angle)
        groups=[]
        for angle in valid:
            if groups and groups[-1][-1]+1==angle:
                groups[-1].append(angle)
            else:
                groups.append([angle])
        print(round(t,3), [[g[0],g[-1]] for g in groups])
