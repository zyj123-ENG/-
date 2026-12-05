"""Extract obstacle sections from the evaluated static orchard in Blender 4.5."""
from pathlib import Path
from collections import defaultdict
from math import ceil, floor, hypot
import hashlib
import json
import math
import bpy
import numpy as np
from mathutils import Vector

OUT = Path(__file__).resolve().parent
X0, Y0, RES = -8.5, -3.5, .05
W, H = 620, 360
LEVELS = np.array([.260,.337,.420])
layers = np.zeros((3,H,W),dtype=bool)
segments_by_layer = [[] for _ in LEVELS]
records = []
geometry_cache = {}

def mark_cell(grid,x,y):
    j,i=floor((x-X0)/RES),floor((y-Y0)/RES)
    if 0<=j<W and 0<=i<H:
        grid[i,j]=True

def draw_segment(grid,p,q):
    # Split exactly at raster boundary crossings, mark each traversed cell.
    p=np.array(p); d=np.array(q)-p
    t=[0.,1.]
    for axis,offset in enumerate([X0,Y0]):
        if abs(d[axis])<1e-12:
            continue
        lo,hi=sorted(((p[axis]-offset)/RES,(q[axis]-offset)/RES))
        for edge in range(floor(lo)+1,ceil(hi)):
            t.append((offset+edge*RES-p[axis])/d[axis])
    t.sort()
    for a,b in zip(t[:-1],t[1:]):
        if b-a>1e-12:
            mark_cell(grid,*(p+.5*(a+b)*d))
    mark_cell(grid,*p);mark_cell(grid,*q)

def raster_segments(grid,segments):
    # Fill solid interiors by paired crossings at actual cell-centre scanlines.
    # Filling per physical mesh instance avoids cancelling interiors of separate objects.
    crossings=defaultdict(list)
    for p,q in segments:
        draw_segment(grid,p,q)
        if p[1]>q[1]:
            p,q=q,p
        if q[1]-p[1]<1e-12:
            continue
        i0=max(0,ceil((p[1]-Y0)/RES-.5))
        i1=min(H,ceil((q[1]-Y0)/RES-.5))
        for i in range(i0,i1):
            y=Y0+(i+.5)*RES
            x=p[0]+(q[0]-p[0])*(y-p[1])/(q[1]-p[1])
            crossings[i].append(x)
    for i,xx in crossings.items():
        xx.sort()
        if len(xx)%2:
            # Incomplete polyline e.g. an open leaf: perimeter hits already marked.
            continue
        for l,r in zip(xx[::2],xx[1::2]):
            a=max(0,ceil((l-X0)/RES-.5));b=min(W,ceil((r-X0)/RES-.5))
            if a<b:
                grid[i,a:b]=True

def geometry(obj):
    mesh=obj.data
    key=mesh.as_pointer()
    if key not in geometry_cache:
        mesh.calc_loop_triangles()
        verts=np.empty(len(mesh.vertices)*3,dtype=np.float32)
        mesh.vertices.foreach_get('co',verts)
        tris=np.empty(len(mesh.loop_triangles)*3,dtype=np.int32)
        mesh.loop_triangles.foreach_get('vertices',tris)
        geometry_cache[key]=(verts.reshape(-1,3).astype(float),tris.reshape(-1,3))
    return geometry_cache[key]

def paint(obj,matrix,name,group):
    bound=np.array([matrix@Vector(corner) for corner in obj.bound_box])
    lo,hi=bound.min(axis=0),bound.max(axis=0)
    if hi[0]<X0 or lo[0]>=X0+W*RES or hi[1]<Y0 or lo[1]>=Y0+H*RES or hi[2]<LEVELS[0] or lo[2]>LEVELS[-1]:
        return
    v,ix=geometry(obj)
    mat=np.array(matrix)
    world=v@mat[:3,:3].T+mat[:3,3]
    zz=world[ix,2]
    n_segments=[]
    for k,z in enumerate(LEVELS):
        cross=ix[(zz.min(axis=1)<=z)&(zz.max(axis=1)>=z)]
        seg=[]
        for triangle in world[cross]:
            # Rare fully coplanar triangle can intersect the layer over an area.
            if np.max(abs(triangle[:,2]-z))<1e-10:
                edges=[(triangle[i,:2],triangle[(i+1)%3,:2]) for i in range(3)]
                raster_segments(layers[k],edges)
                segments_by_layer[k].extend(np.hstack((p,q)) for p,q in edges)
                continue
            cut=[]
            for a,b in zip(triangle,triangle[[1,2,0]]):
                if (a[2]<=z<b[2]) or (b[2]<=z<a[2]):
                    cut.append(a[:2]+(b[:2]-a[:2])*((z-a[2])/(b[2]-a[2])))
            if len(cut)==2 and np.linalg.norm(cut[0]-cut[1])>1e-10:
                seg.append(cut)
        raster_segments(layers[k],seg)
        segments_by_layer[k].extend(np.hstack((p,q)) for p,q in seg)
        n_segments.append(len(seg))
    if any(n_segments):
        records.append(dict(instance=name,mesh=obj.name,category=group,segment_counts=n_segments))

def main():
    dg=bpy.context.evaluated_depsgraph_get()
    for inst in dg.object_instances:
        obj=inst.object
        if obj.type!='MESH':
            continue
        cat=next((c for c in obj.original.users_collection if c.name.startswith('05 田头工位')),None)
        if inst.is_instance:
            owner=inst.parent
            cat=next((c for c in owner.original.users_collection if c.name.startswith(('02 果树','06 远山与园界'))),None)
            if cat:
                paint(obj,inst.matrix_world,owner.name,cat.name)
        elif cat:
            paint(obj,inst.matrix_world,obj.name,cat.name)
    occupancy=np.any(layers,axis=0)
    assert occupancy.any() and all(a.any() for a in layers)
    npz=OUT/'orchard_lidar_map.npz'
    source=Path(bpy.data.filepath)
    source_hash=hashlib.sha256(source.read_bytes()).hexdigest()
    allseg=[np.asarray(ss,dtype=np.float64).reshape(-1,4) for ss in segments_by_layer]
    np.savez_compressed(npz,occupancy=occupancy,occupancy_layers=layers,
                        heights_m=LEVELS,x0=X0,y0=Y0,resolution=RES,
                        source_blend=str(source),source_sha256=source_hash,
                        kind='static geometry sliced reference occupancy',
                        segments_z260=allseg[0],segments_z337=allseg[1],segments_z420=allseg[2])
    cy,cx=np.where(occupancy);xs=X0+(cx+.5)*RES;ys=Y0+(cy+.5)*RES
    gates={}
    for gate in (-6.2,17.7):
        # Exact distance from the continuous y=0..10.5 line to closed occupied cell rectangles.
        dx=np.maximum(abs(xs-gate)-RES/2,0)
        dy=np.maximum.reduce([np.zeros_like(ys),-(ys+RES/2),ys-RES/2-10.5])
        d=np.hypot(dx,dy)
        p=int(d.argmin())
        gates[str(gate)]=dict(segment_y_m=[0,10.5],minimum_clearance_m=float(d[p]),
                              closest_occupied_cell_center_m=[float(xs[p]),float(ys[p])],
                              corridor_clear_for_0_55m_radius=bool(d[p]>.55))
    s=bpy.context.scene
    metadata=dict(source=str(source),source_sha256=source_hash,blender=bpy.app.version_string,
                  scene=s.name,frame=s.frame_current,shape_yx=[H,W],x0=X0,y0=Y0,
                  resolution_m=RES,z_world_m=LEVELS.tolist(),occupied_cells=int(occupancy.sum()),
                  occupied_by_layer=[int(a.sum()) for a in layers],segments_by_layer=[len(a) for a in allseg],
                  gates=gates,objects_with_intersections=records,
                  included='Evaluated world-space orchard-tree collection instances including branches, foliage and fruit wherever they physically cross a plane; fixed headland station meshes and stationary station props; shelterbelt instances within bounds.',
                  excluded='Vehicle, rolling shuttle and carried goods, sensors, visual terrain, grass, fine gravel, mountain backdrop and camera rigs.',
                  interpretation='Geometry-referenced static obstacle grid at three world Z heights, with no artificial tree walls. Polygons from mesh-plane intersections are rasterized into crossed cells and paired-scanline interiors. This reference is not a SLAM reconstruction or a measured sensor return. Exact cross-section segments on each level are provided for simulated occluded first-return raycasting. Use middle layer for the nominal single-plane scanner.')
    (OUT/'map_metadata.json').write_text(json.dumps(metadata,indent=2,ensure_ascii=False),encoding='utf8')
    print('ORCHARD GRID',npz,metadata['occupied_by_layer'],metadata['occupied_cells'],metadata['segments_by_layer'],gates,flush=True)
main()

