"""Orchard, citrus fruit and the low-profile receiving robot."""

import math
import random

import bpy
from mathutils import Vector

from scene_common import (
    box, color_material, cylinder, frame_key, light, material, move_to,
    pivot, solid_taper,
)


def grain(mat, color_a, color_b, noise_scale, distance, strength):
    tree = mat.node_tree
    shader = tree.nodes.get("Principled BSDF")
    noise = tree.nodes.new("ShaderNodeTexNoise")
    noise.inputs["Scale"].default_value = noise_scale
    noise.inputs["Detail"].default_value = 3
    coords = tree.nodes.new("ShaderNodeTexCoord")
    tree.links.new(coords.outputs["Object"], noise.inputs["Vector"])
    ramp = tree.nodes.new("ShaderNodeValToRGB")
    ramp.color_ramp.elements[0].color = (*color_a, 1)
    ramp.color_ramp.elements[1].color = (*color_b, 1)
    tree.links.new(noise.outputs["Fac"], ramp.inputs[0])
    tree.links.new(ramp.outputs["Color"], shader.inputs["Base Color"])
    bump = tree.nodes.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = strength
    bump.inputs["Distance"].default_value = distance
    tree.links.new(noise.outputs["Fac"], bump.inputs["Height"])
    tree.links.new(bump.outputs["Normal"], shader.inputs["Normal"])


def orchard_materials():
    soil = color_material("果园小径｜砂质土", (.21, .145, .075), roughness=.95)
    grain(soil, (.125, .097, .054), (.33, .238, .129), 36, .004, .30)
    grass = color_material("果园地被", (.102, .155, .044), roughness=.9)
    grain(grass, (.075, .104, .027), (.177, .226, .070), 23, .009, .32)
    wood = color_material("柑橘树皮", (.112, .074, .033), roughness=.87)
    grain(wood, (.075, .050, .024), (.186, .125, .061), 100, .002, .24)
    leaves = [
        color_material("柑橘叶｜深绿", (.038, .112, .028), roughness=.57),
        color_material("柑橘叶｜浓绿", (.065, .167, .034), roughness=.53),
        color_material("柑橘叶｜新叶", (.129, .229, .048), roughness=.56),
        color_material("柑橘叶｜橄榄绿", (.087, .154, .025), roughness=.67),
    ]
    peel = color_material("柑橘｜果皮", (.93, .211, .012), roughness=.38)
    grain(peel, (.78, .102, .007), (1.0, .325, .023), 960, .00047, .30)
    stem = color_material("柑橘｜萼片和果柄", (.105, .175, .024), roughness=.68)
    return soil, grass, wood, leaves, peel, stem


def leaf_batch(name, positions, coll, leaves, rng, size_range):
    vertices = []
    faces = []
    indices = []
    for point in positions:
        direction = Vector((rng.uniform(-1, 1), rng.uniform(-1, 1), rng.uniform(-.6, .6)))
        if direction.length < .01:
            continue
        direction.normalize()
        width_dir = direction.cross(Vector((0, 0, 1))).normalized()
        normal = direction.cross(width_dir)
        length = rng.uniform(*size_range)
        width = length * rng.uniform(.26, .43)
        start = len(vertices)
        vertices.extend(
            point + direction * (u * length) + width_dir * (v * width) + normal * w * width
            for u, v, w in ((-.50, 0, 0), (-.20, .43, 0), (.12, .50, 0),
                             (.50, 0, -.07), (.12, -.50, 0), (-.20, -.43, 0),
                             (.01, 0, .12))
        )
        shade = rng.choices(range(4), weights=(3, 6, 2, 2))[0]
        for corner in range(6):
            faces.append((start + 6, start + corner, start + (corner+1) % 6))
            indices.append(shade)
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(vertices, [], faces)
    obj = bpy.data.objects.new(name, mesh)
    coll.objects.link(obj)
    for mat in leaves:
        mesh.materials.append(mat)
    for poly, shade in zip(mesh.polygons, indices):
        poly.material_index = shade
    obj.color = leaves[1].diffuse_color
    return obj


def orange(name, coll, loc, size, peel, stem, parent=None, detail=True):
    bpy.ops.mesh.primitive_uv_sphere_add(segments=32 if detail else 16,
                                        ring_count=16 if detail else 8,
                                        radius=size, location=loc)
    fruit = move_to(bpy.context.object, coll, name, peel, parent)
    fruit.scale = (1.015, .987, .927)
    for poly in fruit.data.polygons:
        poly.use_smooth = True
    if detail:
        cylinder("果萼", coll, (0, 0, size*.979), size*.23, size*.073,
                 stem, parent=fruit, sides=12)
        cylinder("果柄", coll, (size*.035, 0, size*1.096), size*.059, size*.173,
                 stem, axis=(.27, .07, 1), parent=fruit, sides=8)
    return fruit


def crown(name, loc, size, coll, wood, leaves, peel, stem, rng, main=False,
          lane_clearance=0., density=1.):
    base = Vector(loc)
    joints = [base, base + Vector((-.058, .031, size*.29)),
              base + Vector((.019, -.020, size*.62))]
    solid_taper(name + "｜主干", coll, joints[0], joints[1], .044*size, .035*size, wood)
    solid_taper(name + "｜树干", coll, joints[1], joints[2], .035*size, .024*size, wood)
    leaf_positions = []
    fruit_positions = []
    for index in range(8 if main else 6):
        phase = (index + rng.uniform(-.18, .18)) * math.tau / 8
        radial = Vector((math.cos(phase), math.sin(phase), 0))
        tip = base + radial * size * rng.uniform(.30, .48)
        tip.z += size * rng.uniform(.72, 1.08)
        if lane_clearance:
            tip.y = math.copysign(max(abs(tip.y),lane_clearance+.022),base.y)
        branch = joints[1].lerp(joints[2], rng.uniform(.48, 1.00))
        bridge = branch.lerp(tip, .56) + Vector((0, 0, .028))
        solid_taper(name + "｜侧枝", coll, branch, bridge, .016*size, .009*size, wood, sides=8)
        solid_taper(name + "｜嫩枝", coll, bridge, tip, .009*size, .003*size, wood, sides=7)
        for _ in range(round((120 if main else 70)*density)):
            point = tip + Vector((rng.gauss(0, size*.125), rng.gauss(0, size*.118),
                                  rng.gauss(.034, size*.112)))
            if main and point.x > -.47 and point.y < .16 and point.z < .83:
                continue
            if abs(point.y)<lane_clearance:
                continue
            leaf_positions.append(point)
        fruit_positions.append(tip + Vector((-.012, -.038, -.096)))
    leaf_batch(name + "｜树冠", leaf_positions, coll, leaves, rng,
               (size*.067, size*.135))
    for loc in fruit_positions[::2]:
        orange(name + "｜枝上柑橘", coll, loc, rng.uniform(.018, .027), peel, stem,
               detail=False)


def make_orchard(coll, fruit_center, materials):
    soil, grass, wood, leaves, peel, stem = materials
    rng = random.Random(1717)
    ground = box("作业道｜地面", coll, (0, 0, -.016), (17, 13, .03), soil, bevel=0)
    ground.color = (.35, .28, .17, 1)
    # Ground cover sits on both sides of the open aisle.
    box("果树下地被", coll, (0, 2.43, -.014), (17, 3.7, .029), grass, bevel=0)
    box("镜头前地被", coll, (0, -3.2, -.014), (17, 3.0, .029), grass, bevel=0)
    crown("采摘目标树", (-.73, .18, 0), .98, coll, wood, leaves, peel, stem, rng, True)
    for index, (x, y, size) in enumerate((
        (-2.21, .62, 1.03), (.60, .83, .99), (1.91, .87, 1.10),
        (3.35, 1.06, 1.17), (-3.61, 2.13, 1.17), (-1.73, 2.27, 1.19),
        (.06, 2.56, 1.28), (1.67, 2.56, 1.13), (3.34, 2.76, 1.14),
        (-2.91, 3.47, 1.19), (-.77, 3.13, 1.11), (2.5, 3.56, 1.11),
    )):
        crown(f"果园背景树 {index+1}", (x, y, 0), size, coll,
              wood, leaves, peel, stem, rng)

    twig_base = Vector((-.59, .117, .715))
    twig_mid = Vector((-.445, .008, .701))
    twig_tip = Vector((fruit_center.x-.013, fruit_center.y+.007, fruit_center.z+.052))
    solid_taper("采摘枝条", coll, twig_base, twig_mid, .010, .008, wood)
    fruiting_twig = solid_taper("结果短枝", coll, twig_mid, twig_tip, .008, .0028, wood)
    centers = [twig_mid + Vector((rng.uniform(-.094, -.012),
                                  rng.uniform(-.055, .052), rng.uniform(.014, .112)))
               for _ in range(50)]
    leaf_batch("结果短枝｜叶片", centers, coll, leaves, rng, (.045, .086))
    orange("邻果｜保留在枝条", coll, (-.452, .023, .674), .024, peel, stem, detail=True)
    # Low grass tufts are merged into a single light mesh.
    verts, faces = [], []
    for _ in range(310):
        x, y = rng.uniform(-4.2, 4.5), rng.uniform(.62, 2.04)
        for _ in range(3):
            dx, dy = rng.uniform(-.021, .021), rng.uniform(-.021, .021)
            h = rng.uniform(.019, .068)
            i = len(verts)
            verts += [(x+dx-.005, y+dy, 0), (x+dx+.005, y+dy, 0),
                      (x+dx+.014, y+dy+.009, h)]
            faces.append((i, i+1, i+2))
    grass_mesh = bpy.data.meshes.new("地被草叶")
    grass_mesh.from_pydata(verts, [], faces)
    blades = bpy.data.objects.new("小径边缘草叶", grass_mesh)
    coll.objects.link(blades)
    material(blades, grass)
    return fruiting_twig, twig_mid, twig_tip


def make_cart(coll):
    teal = color_material("接货车｜蓝绿喷涂", (.035, .285, .306), metallic=.38)
    enamel = color_material("接货车｜暖白护板", (.75, .81, .77), metallic=.11)
    rubber = color_material("接货车｜轮胎", (.019, .024, .025), roughness=.79)
    track = color_material("接货车｜缓冲垫", (.047, .065, .060), roughness=.82)
    metal = color_material("接货车｜轮毂", (.29, .36, .43), metallic=.68)
    black = color_material("接货车｜感知模块", (.010, .022, .028), metallic=.18, roughness=.25)
    amber = color_material("接货车｜定位灯", (1.0, .39, .044))
    shader = amber.node_tree.nodes.get("Principled BSDF")
    shader.inputs["Emission Color"].default_value = (1.0, .25, .021, 1)
    shader.inputs["Emission Strength"].default_value = .65

    root = pivot("接货车移动", (0, 0, 0), coll)
    box("接货车主车架", coll, (0, 0, .043), (.293, .248, .041), teal, parent=root)
    box("接货缓冲托盘底", coll, (0, 0, .060), (.306, .238, .010), track, parent=root)
    for side in (-1, 1):
        box("接货托盘侧壁", coll, (0, side*.118, .079), (.306, .012, .034),
            teal, bevel=.0045, parent=root)
        box("托盘侧壁包边", coll, (0, side*.118, .097), (.309, .015, .008),
            enamel, bevel=.003, parent=root)
        box("侧面护板", coll, (0, side*.126, .052), (.160, .005, .022),
            enamel, bevel=.003, parent=root)
        for row in range(3):
            box("托盘防滑条", coll, (0, side*(.022+.030*row), .064), (.271, .003, .004),
                track, bevel=.001, parent=root)
    box("托盘前壁", coll, (-.151, 0, .081), (.012, .242, .036), teal,
        bevel=.0032, parent=root)
    box("托盘后壁", coll, (.151, 0, .081), (.012, .242, .036), teal,
        bevel=.0032, parent=root)
    for side in (-1,1):
        box("防撞保险杠", coll, (side*.158, 0, .038), (.020, .255, .032),
            black, bevel=.006, parent=root)
        box("定位距离传感器", coll, (side*.172, 0, .047), (.013, .055, .019),
            black, bevel=.004, parent=root)
        for y in (-.083, .083):
            box("定位状态灯", coll, (side*.170, y, .052), (.006, .034, .008),
                amber, bevel=.002, parent=root)

    wheels = []
    for x in (-.102, .102):
        for side in (-1, 1):
            wheel = pivot("接货车轮轴", (x, .133*side, .033), coll, parent=root, size=.016)
            cylinder("轮胎", coll, (0, 0, 0), .033, .024, rubber,
                     axis=(0, 1, 0), parent=wheel, sides=32)
            cylinder("机加工轮毂", coll, (0, .013*side, 0), .0265, .004, metal,
                     axis=(0, 1, 0), parent=wheel, sides=32)
            cylinder("轮毂盖", coll, (0, .016*side, 0), .014, .006, teal,
                     axis=(0, 1, 0), parent=wheel, sides=24)
            for bolt_index in range(5):
                theta = bolt_index * math.tau / 5
                cylinder("轮毂紧固件", coll, (.019*math.cos(theta), .016*side,
                                          .019*math.sin(theta)),
                         .0026, .003, enamel, axis=(0, 1, 0), parent=wheel, sides=8)
            wheels.append(wheel)
    return root, wheels


def light_orchard(scene, coll):
    world = bpy.data.worlds.new("晴间薄云")
    scene.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    bg.inputs[0].default_value = (.52, .69, .88, 1)
    bg.inputs[1].default_value = .48
    world.color = (.38, .49, .61)
    sun_data = bpy.data.lights.new("果园日光", "SUN")
    sun_data.energy = 2.35
    sun_data.angle = math.radians(13)
    sun_data.color = (1.0, .87, .70)
    sun = bpy.data.objects.new("果园日光", sun_data)
    coll.objects.link(sun)
    sun.rotation_euler = (math.radians(31), math.radians(-22), math.radians(-32))
    light("侧前补光", (-.45, -1.65, 1.65), (0, 0, .42), 86, 1.22, coll, (.90, .96, 1))
    light("设备轮廓光", (.34, 1.1, 1.42), (.2, -.02, .37), 55, .95, coll, (1, .92, .77))
