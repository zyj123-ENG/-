import bpy
from mathutils import Vector
from mathutils.bvhtree import BVHTree
s = bpy.context.scene
scene_objects = bpy.data.objects
cart = scene_objects['接货车移动']
axis = scene_objects['舵机轴｜箱底旋转挡板']
parts = [o for o in axis.children if o.type == 'MESH']
equipment = [o for o in cart.children_recursive if o.type == 'MESH' and o.name.startswith(('收窄并线导轨','上游分果','出口放行','果盒盖','果盒｜','食品级','输送机侧梁'))]
def evaluated_model(obj, dep):
    ob = obj.evaluated_get(dep)
    mw = ob.matrix_world
    return ob, [mw @ Vector(v) for v in ob.bound_box]
def bounds(points):
    return [(min(v[i] for v in points),max(v[i] for v in points)) for i in range(3)]
def touches(left,right):
    return all(max(a,c)<=min(b,d) for (a,b),(c,d) in zip(left,right))
def bvh(obj):
    mesh = obj.to_mesh()
    out = BVHTree.FromPolygons([obj.matrix_world @ v.co for v in mesh.vertices], [tuple(p.vertices) for p in mesh.polygons])
    obj.to_mesh_clear()
    return out
intersections = []
for f in range(584,693):
    s.frame_set(f)
    dep = bpy.context.evaluated_depsgraph_get()
    for gate in parts:
        gmodel, gbox = evaluated_model(gate, dep)
        gbox = bounds(gbox)
        gtree = None
        for machine in equipment:
            model, bbox = evaluated_model(machine, dep)
            if touches(gbox,bounds(bbox)):
                if gtree is None:
                    gtree = bvh(gmodel)
                overlap=gtree.overlap(bvh(model))
                if overlap:
                    intersections.append((f, gate.name, machine.name,len(overlap)))
print('Gate-to-conveyor geometry intersections:', len(intersections), intersections[:12])
