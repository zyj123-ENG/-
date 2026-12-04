import math
import json
from pathlib import Path

import bpy
from mathutils import Vector
from mathutils.bvhtree import BVHTree

wd=Path(__file__).resolve().parent
sc=bpy.context.scene; o=bpy.data.objects

def near(v,target):assert abs(v-target)<.00006,(v,target)
sc.frame_set(63)
near(o['一级架｜沿导轨位移 s'].location.length,.018)
near(o['二级与臂｜绝对位移 2s'].location.length,.036)
for f in (184,201):
    sc.frame_set(f);near(o['满箱｜示例周转箱'].location.z,.151)
sc.frame_set(201);near(o['左侧夹爪闭合位移 +Y'].location.y,0)
sc.frame_set(320);near(o['待更换空箱｜示例周转箱'].location.z,.151)
near(o['左侧夹爪闭合位移 +Y'].location.y,.00839)
sc.frame_set(343);near(o['待更换空箱｜示例周转箱'].location.z,.206)
sc.frame_set(75)
wall=o['软管完整透明壁'];world=wall.matrix_world
outlet=[world@v.co for v in wall.data.vertices[-29:]]
gap=min(v.z for v in outlet)-.348
assert gap>.019,gap

def ab(ob):
    b=[ob.matrix_world@Vector(v) for v in ob.bound_box]
    return [(min(v[i] for v in b),max(v[i] for v in b)) for i in range(3)]

def check_range(a,b):return all(min(x[1],y[1])-max(x[0],y[0])>1e-6 for x,y in zip(a,b))

def tree(obj):
    obj.data.calc_loop_triangles(); M=obj.matrix_world
    return BVHTree.FromPolygons([M@v.co for v in obj.data.vertices],[p.vertices[:] for p in obj.data.loop_triangles],all_triangles=True)

scans=[]
fixed=bpy.data.collections['01 原车底盘、基座与固定导轨'].objects
arm=bpy.data.collections['03 前侧二级｜机械臂平台'].objects
pipe=[x for x in bpy.data.collections['05 固定后置软管与支架'].objects if x.type=='MESH' and not x.name.startswith('固定后立柱安装箍')]
mainparts=[x for x in [*fixed,*arm] if x.type=='MESH' and not x.name.startswith('347 ')]
for f in (1,63,87,117,160,184,201,219,298,320,343,360):
    sc.frame_set(f)
    new=list(pipe)
    for parent in ('满箱｜示例周转箱','待更换空箱｜示例周转箱','同一辆单工位小车｜两次对接'):
        at=o[parent]
        if at.scale.x>.99:new.extend(x for x in at.children_recursive if x.type=='MESH' and x.name.startswith(('箱','小车','承接台','接货小车')))
    reserved={}
    for ass in new:
        bb=ab(ass);tt=None
        for old in mainparts:
            if old not in reserved:reserved[old]=[ab(old),None]
            b,ot=reserved[old]
            if not check_range(bb,b):continue
            if ot is None:ot=tree(old);reserved[old][1]=ot
            if tt is None:tt=tree(ass)
            if tt.overlap(ot):scans.append((f,ass.name,old.name))
info={'frames':12,'contacts':scans,'pipe_lip_clearance_mm':round(gap*1000,1)}
(wd/'swap_verified.json').write_text(json.dumps(info,ensure_ascii=False,indent=2),encoding='utf-8')
print('SWAP2_QA',info,flush=True)
assert not scans,scans
