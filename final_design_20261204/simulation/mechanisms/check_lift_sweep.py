"""Check staged prismatic travel against the actual source-model triangles and rail extents."""
import json
import math
import sys
from pathlib import Path
import bpy
import numpy as np
from mathutils import Vector
from mathutils.bvhtree import BVHTree

WD=Path(__file__).resolve().parent
SAMPLES = [float(v) for v in sys.argv[sys.argv.index('--')+1:]] if '--' in sys.argv else range(0, 141, 2)
AX=np.array((.0103522,0,.9999464));AX/=np.linalg.norm(AX)
s=bpy.context.scene
s.frame_set(1)
group1=s.objects['一级架｜沿导轨位移 s']
group2=s.objects['二级与臂｜绝对位移 2s']
first=set(group1.children_recursive);second=set(group2.children_recursive)
dg=bpy.context.evaluated_depsgraph_get()
objects=[]; scale=[]; bbox=[]; names=[]; ids={}
for o in s.objects:
    if o.type!='MESH' or o.hide_render or o.name.startswith('链节运动标记'):continue
    if any('影棚' in c.name for c in o.users_collection):continue
    if o.matrix_world.to_scale().length < .00001:continue
    ob=o.evaluated_get(dg); bounds=np.asarray([ob.matrix_world@Vector(b) for b in ob.bound_box])
    if min(bounds.max(0)-bounds.min(0))<.000001:continue
    i=len(objects);objects.append(ob);scale.append(1 if o in first else 2 if o in second else 0)
    bbox.append([bounds.min(0),bounds.max(0)]);names.append(o.name)
    if o.name[:3].isdigit():ids[int(o.name[:3])]=i

scale=np.array(scale);bbox=np.array(bbox);orig={};data={}
def geom(i):
    if i not in data:
        o=objects[i];m=o.to_mesh();v=np.empty(len(m.vertices)*3,dtype=np.float32);m.vertices.foreach_get('co',v)
        m.calc_loop_triangles();faces=np.empty(len(m.loop_triangles)*3,np.int32)
        m.loop_triangles.foreach_get('vertices',faces)
        M=np.array(o.matrix_world);data[i]=(v.reshape(-1,3)@M[:3,:3].T+M[:3,3],faces.reshape(-1,3))
        o.to_mesh_clear()
    return data[i]

def tree(cache,i,delta):
    if i not in cache:
        v,f=geom(i)
        cache[i]=BVHTree.FromPolygons(v+(AX*delta),f,all_triangles=True)
    return cache[i]

def mates(i,j,gap):
    a=geom(ids[i])[0]@AX*1000+gap*scale[ids[i]];b=geom(ids[j])[0]@AX*1000+gap*scale[ids[j]]
    return round(float(min(a.max()-b.max(),b.min()-a.min())),3)

def ser(p):
    return '%s | %s'%(names[p[0]],names[p[1]])

baseline=set();results=[]
for mm in SAMPLES:
    gap=mm/1000;bounds=bbox+scale[:,None,None]*AX*gap
    cond=(np.minimum(bounds[:,1,None,:],bounds[None,:,1,:])-np.maximum(bounds[:,0,None,:],bounds[None,:,0,:])>1e-6).all(axis=-1)
    pairs=np.argwhere(cond&(scale[:,None]<scale[None,:]))
    caches={1:{},2:{}};hits=set()
    for i,j in pairs:
        diff=int(scale[j]-scale[i]);a=tree(orig,i,0)
        b=tree(caches[diff],j,gap*diff) if mm else tree(orig,j,0)
        if a.overlap(b):hits.add((i,j))
    if mm==0:baseline=hits
    new=list(sorted(ser(p) for p in hits-baseline))
    pr={'s_mm':mm,'new':new,'all_pairs':sorted(ser(p) for p in hits),'broad_pairs':len(pairs),
        'rail_end_margin_mm':{f'{a}/{b}':mates(a,b,mm) for a,b in ((307,205),(317,203),(204,175),(202,176),(285,194),(268,196),(206,208),(206,210),(207,209),(207,211),(330,332),(337,336))}}
    results.append(pr); print('MOTION',mm, 'pairs',len(pairs),'hits',len(hits),'new',new[:6],flush=True)
    (WD/'lift_sweep.json').write_text(json.dumps(results,ensure_ascii=False,indent=2),'utf-8')
