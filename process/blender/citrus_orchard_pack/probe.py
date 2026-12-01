import math
import bpy
from mathutils import Vector
S = bpy.context.scene
fruit_names = ('本次采摘柑橘', '箱内已采果 A', '箱内已采果 B')
fruits = [bpy.data.objects[n] for n in fruit_names]
cart = bpy.data.objects['接货车移动']
gate = bpy.data.objects['舵机轴｜箱底旋转挡板']
def abc(p):
    return ','.join(str(round(n * 1000, 1)) for n in p)
S.frame_set(645)
for f in fruits:
    print('size', abc(f.dimensions), abc(f.location))
for k in range(620, 684):
    S.frame_set(k)
    inv = cart.matrix_world.inverted()
    xyz = [inv @ f.matrix_world.translation for f in fruits]
    if any(p.z < .2 for p in xyz):
        print(k, round(math.degrees(gate.rotation_axis_angle[0]), 1), *(abc(v) for v in xyz), sep=' | ')
print('Gate and bound children in cart space with gate open')
for x in (gate, *gate.children):
    if x.type in ('MESH','EMPTY'):
        pts = [inv @ (x.matrix_world @ Vector(p)) for p in x.bound_box] if x.type == 'MESH' else [inv @ x.matrix_world.translation]
        print(x.name.encode('ascii','replace'), abc(Vector(tuple(min(p[i] for p in pts) for i in range(3)))), abc(Vector(tuple(max(p[i] for p in pts) for i in range(3)))))
print('Markers', [(x.frame,'CAM' if x.camera else 'EVENT') for x in sorted(S.timeline_markers,key=lambda x:x.frame)])
