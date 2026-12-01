"""Search the imported wrist and elbow geometry for an unobstructed drop."""

import math

import bpy
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree


scene=bpy.context.scene
scene.frame_set(135)
grip=bpy.data.objects["夹持中心｜果实跟随参考"]
elbow=bpy.data.objects["J3 肘轴｜采摘机械臂"]
wrist=bpy.data.objects["腕部俯仰轴｜向果箱放果"]
parts={int(obj.name.split(" | ")[0]):obj for obj in bpy.data.objects
       if "STEP product" in obj and obj.type=="MESH"}
dep=bpy.context.evaluated_depsgraph_get()
hand_ids=tuple(range(112,116)) + tuple(range(141,160))
forearm_ids=tuple(range(116,140)) + (166,170,176,179,180)
def tables(ids):
    return [(BVHTree.FromObject(parts[i],dep), parts[i].matrix_world.inverted()) for i in ids]
hand_trees=tables(hand_ids)
forearm_trees=tables(forearm_ids)
center_e=elbow.matrix_world.translation.copy()
center_w=wrist.matrix_world.translation.copy()
w_axis=elbow.matrix_world.to_3x3() @ Vector((-.086,.943,-.322)).normalized()
p0=grip.matrix_world.translation.copy()

def transform(center, axis, angle):
    return Matrix.Translation(center) @ Matrix.Rotation(math.radians(angle),4,axis) @ Matrix.Translation(-center)

def min_dist(local_point, trees, current):
    for tree, inv in trees:
        _,_,_,distance=tree.find_nearest(inv@local_point,current)
        if distance is not None:
            current=min(current,distance)
    return current

answers=[]
for w in range(-145,111,4):
    tw=transform(center_w,w_axis,w+44)
    inv_w=tw.inverted()
    pw=tw@p0
    for e in range(65,149,2):
        te=transform(center_e,'Y',e-105)
        p=te@pw
        if not (.205<p.x<.305 and -.075<p.y<.075 and .62<p.z<1.04):
            continue
        inv_e=te.inverted()
        for dx,dy in ((0,0),(.055,0),(-.055,0),(0,.065),(0,-.065)):
            t_floor=math.sqrt(2*(p.z-.46)/9.81)
            if not (.19<p.x+dx*t_floor<.312 and abs(p.y+dy*t_floor)<.074):
                continue
            clearance=.05
            for step in range(1,33):
                t=t_floor*step/32
                point=p+Vector((dx*t,dy*t,-4.905*t*t))
                rest=inv_e@point
                clearance=min_dist(inv_w@rest,hand_trees,clearance)
                clearance=min_dist(rest,forearm_trees,clearance)
                if clearance < .018:
                    break
            answers.append((clearance,e,w,dx,dy,tuple(round(v,4) for v in p)))
for result in sorted(answers,reverse=True)[:28]:
    print(result)
