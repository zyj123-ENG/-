"""Geometry and scene utilities for the Blender preview."""

import json
import math
from pathlib import Path

import bpy
import numpy as np
from mathutils import Matrix, Vector

from inspect_parts import load_assembly


CAD_UP = Matrix(((0, 0, 1, -.190), (1, 0, 0, -.0525), (0, 1, 0, .1782), (0, 0, 0, 1)))


def cad_point(x, y, z):
    return CAD_UP @ Vector((x * .001, y * .001, z * .001))


def collection(name, parent=None):
    coll = bpy.data.collections.new(name)
    (parent or bpy.context.scene.collection).children.link(coll)
    return coll


def pivot(name, loc, coll, parent=None, size=.032):
    obj = bpy.data.objects.new(name, None)
    coll.objects.link(obj)
    obj.empty_display_type = "PLAIN_AXES"
    obj.empty_display_size = size
    obj.parent = parent
    obj.location = loc
    return obj


def cad_mesh(name, path):
    with np.load(path) as buffers:
        points = buffers["points"] * .001
        triangles = buffers["triangles"]
    mesh = bpy.data.meshes.new(name)
    mesh.vertices.add(len(points))
    mesh.vertices.foreach_set("co", points.ravel())
    mesh.loops.add(triangles.size)
    mesh.loops.foreach_set("vertex_index", triangles.ravel())
    mesh.polygons.add(len(triangles))
    starts = np.arange(0, triangles.size, 3, dtype=np.int32)
    mesh.polygons.foreach_set("loop_start", starts)
    mesh.polygons.foreach_set("use_smooth", np.ones(len(triangles), dtype=np.bool_))
    mesh.update(calc_edges=True)
    return mesh


def load_robot(path, coll, root, skip=()):
    path = Path(path)
    components, definitions, _ = load_assembly(path)
    objects = {}
    meshes = {}
    for c in components:
        index = c["id"]
        if index in skip:
            continue
        code = c["part"]
        name = f"{index:03d} | {c['name']}"
        geometry = definitions.get(code)
        if geometry and code not in meshes:
            meshes[code] = cad_mesh(c["name"], path.parent / geometry["mesh"])
        obj = bpy.data.objects.new(name, meshes.get(code))
        coll.objects.link(obj)
        obj.parent = root if c["parent"] is None else objects[c["parent"]]
        mat = Matrix((*c["local"], (0, 0, 0, 1)))
        mat.translation *= .001
        obj.matrix_basis = (CAD_UP @ mat) if c["parent"] is None else mat
        if obj.type == "EMPTY":
            obj.empty_display_type = "PLAIN_AXES"
            obj.empty_display_size = .013
        obj["STEP product"] = c["name"]
        obj["STEP occurrence"] = c["occurrence"]
        obj["STEP entity"] = code
        objects[index] = obj
    bpy.context.view_layer.update()
    return objects


def aim(obj, point):
    obj.rotation_euler = (Vector(point) - obj.location).to_track_quat("-Z", "Y").to_euler()


def camera(name, loc, target, coll, *, lens=49, ortho=None):
    data = bpy.data.cameras.new(name)
    obj = bpy.data.objects.new(name, data)
    coll.objects.link(obj)
    obj.location = loc
    aim(obj, target)
    data.lens = lens
    data.clip_start = .012
    data.clip_end = 120
    if ortho:
        data.type = "ORTHO"
        data.ortho_scale = ortho
    return obj


def color_material(name, rgb, *, metallic=0, roughness=.42):
    mat = bpy.data.materials.new(name)
    mat.diffuse_color = (*rgb, 1)
    mat.use_nodes = True
    shader = mat.node_tree.nodes.get("Principled BSDF")
    shader.inputs["Base Color"].default_value = (*rgb, 1)
    shader.inputs["Metallic"].default_value = metallic
    shader.inputs["Roughness"].default_value = roughness
    return mat


def material(obj, mat):
    if not obj.data.materials:
        obj.data.materials.append(mat)
    obj.material_slots[0].link = "OBJECT"
    obj.material_slots[0].material = mat
    obj.color = mat.diffuse_color


def move_to(obj, coll, name, mat, parent=None):
    for current in list(obj.users_collection):
        current.objects.unlink(obj)
    coll.objects.link(obj)
    obj.name = name
    if mat:
        material(obj, mat)
    obj.parent = parent
    return obj


def box(name, coll, loc, dimensions, mat=None, *, bevel=.004, parent=None):
    bpy.ops.mesh.primitive_cube_add(size=1, location=loc)
    obj = move_to(bpy.context.object, coll, name, mat, parent)
    obj.dimensions = dimensions
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    if bevel:
        rounding = obj.modifiers.new("Rounded edges", "BEVEL")
        rounding.width = bevel
        rounding.segments = 3
        obj.modifiers.new("Face normals", "WEIGHTED_NORMAL")
    return obj


def cylinder(name, coll, loc, radius, depth, mat, *, axis=(0, 0, 1), parent=None, sides=24):
    bpy.ops.mesh.primitive_cylinder_add(vertices=sides, radius=radius, depth=depth, location=loc)
    obj = move_to(bpy.context.object, coll, name, mat, parent)
    obj.rotation_euler = Vector(axis).to_track_quat("Z", "Y").to_euler()
    for poly in obj.data.polygons:
        poly.use_smooth = poly.loop_total == 4
    return obj


def solid_taper(name, coll, start, end, r_start, r_end, mat, sides=10):
    start, end = Vector(start), Vector(end)
    bpy.ops.mesh.primitive_cone_add(vertices=sides, radius1=r_start, radius2=r_end,
                                   depth=(end-start).length, location=(start+end)/2)
    obj = move_to(bpy.context.object, coll, name, mat)
    obj.rotation_euler = (end-start).to_track_quat("Z", "Y").to_euler()
    for poly in obj.data.polygons:
        poly.use_smooth = poly.loop_total == 4
    return obj


def set_shade_workbench(scene):
    scene.render.engine = "BLENDER_WORKBENCH"
    display = scene.display.shading
    display.light = "STUDIO"
    display.studiolight_rotate_z = .3
    display.color_type = "OBJECT"
    display.show_shadows = True
    display.show_cavity = True
    display.cavity_type = "BOTH"
    display.curvature_ridge_factor = 1.05
    display.curvature_valley_factor = 1.1
    display.show_specular_highlight = True
    display.background_type = "WORLD"


def frame_key(obj, prop, frame, value):
    setattr(obj, prop, value)
    obj.keyframe_insert(prop, frame=frame)


def matrix_parent(obj, parent):
    bpy.context.view_layer.update()
    # Retain the imported pose when the rig takes ownership of this component.
    world = obj.matrix_world.copy()
    obj.parent = parent
    obj.matrix_parent_inverse.identity()
    obj.matrix_world = world


def light(name, loc, target, energy, size, coll, rgb=(1, 1, 1)):
    data = bpy.data.lights.new(name, "AREA")
    data.energy = energy
    data.shape = "DISK"
    data.size = size
    data.color = rgb
    obj = bpy.data.objects.new(name, data)
    coll.objects.link(obj)
    obj.location = loc
    aim(obj, target)
    return obj
