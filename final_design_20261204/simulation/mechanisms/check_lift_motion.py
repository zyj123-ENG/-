from pathlib import Path
import json
import math
import bpy
from mathutils import Vector
from bpy_extras.object_utils import world_to_camera_view

wd=Path(__file__).resolve().parent
s=bpy.context.scene
A=s.objects['一级架｜沿导轨位移 s'];B=s.objects['二级与臂｜绝对位移 2s']
ax=Vector((.0103522,0,.9999464)).normalized()
markers=sorted([o for o in A.children if o.name.startswith('链节运动标记')],key=lambda o:o.name)
r=.0126;z0=.2472;z1=.4988
max_ratio=max_path=max_fixed=max_driven=0
fixed_count=out_count=0
previous=None
for f in range(1,117):
    s.frame_set(f)
    max_ratio=max(max_ratio,(B.location-2*A.location).length)
    now=[]
    for i,o in enumerate(markers):
        sign=(1,-1)[i//74];mid=(.1485,-.2105)[i//74];p=o.location
        yd=(p.y-mid)*sign
        d=abs(math.hypot(yd,p.z-min(z1,max(z0,p.z)))-r)
        max_path=max(max_path,d)
        now.append((yd,p.z,o.matrix_world.translation.z))
        if previous and z0+.0001<min(p.z,previous[i][1])<=max(p.z,previous[i][1])<z1-.0001 and +                 (yd*previous[i][0])>0:
            delta=now[-1][2]-previous[i][2]; expected=B.location.z-last_B
            if yd<0:fixed_count+=1;max_fixed=max(max_fixed,abs(delta))
            else:out_count+=1;max_driven=max(max_driven,abs(delta-expected))
    previous=now;last_B=B.location.z
assert max_ratio<.000001 and max_path<.000001 and max_fixed<.000001 and max_driven<.000001
assert s.objects['臂端｜腕部相机支架'] in B.children_recursive
assert s.objects['前左侧｜3D 雷达托座'] not in A.children_recursive+B.children_recursive
cam=s.objects['低位与高位｜同机位侧视'];shot={}
for f in (1,63,116,184,320,343):
    s.frame_set(f)
    def center(name):return s.objects[name].matrix_world.translation
    def meshpoint(prefix):
        ob=next(o for o in s.objects if o.name.startswith(prefix))
        local=sum((Vector(q) for q in ob.bound_box),Vector())/8
        return ob.matrix_world@local
    p=world_to_camera_view(s,cam,meshpoint('338 '))
    shot[f]={'stage1_mm':round(1000*A.location.length,4),'arm_mm':round(1000*B.location.length,4),
             'wrist_camera_world':list(center('臂端｜腕部相机支架')),
             'front_radar_world':list(center('前左侧｜3D 雷达托座')),
             'platform_image_norm':[float(p.x),float(1-p.y)],
             'rear_stage_z':s.objects['后侧丝杆夹箱滑架｜独立升降'].location.z}
scan=json.loads((wd/'lift_sweep.json').read_text('utf-8'))
assert len(scan)==71 and not any(row['new'] for row in scan)
assert shot[63]['arm_mm']==280 and shot[116]['arm_mm']==0
assert abs(shot[184]['rear_stage_z']+.055)<1e-5 and abs(shot[343]['rear_stage_z'])<1e-5
stats={'poses':shot,'samples':len(scan),'tested_travel_mm':[0,140],'stage_sweep_step_mm':2,
       'base_crossing_pairs':len(scan[0]['all_pairs']),'high_crossing_pairs':len(scan[-1]['all_pairs']),
       'added_crossing_pairs':len(set(p for r in scan for p in r['new'])),
       'high_end_margins_mm':scan[-1]['rail_end_margin_mm'],
       'straight_strand_fixed_intervals':fixed_count,'straight_strand_driven_intervals':out_count,
       'max_fixed_strand_dz_error_mm':max_fixed*1000,'max_driven_strand_dz_error_mm':max_driven*1000,
       'max_wrap_radius_error_mm':max_path*1000,'max_double_speed_position_error_mm':max_ratio*1000}
(wd/'lift_verified.json').write_text(json.dumps(stats,ensure_ascii=False,indent=2),'utf-8')
print('VERIFIED',len(scan),max_ratio,max_path,max_fixed,max_driven,flush=True)
