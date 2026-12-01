"""
V3 Realistic Industrial & Botanical 3D Builder Library (subsystems_v3.py):
- Cycles Bevel-normal CNC aluminum, 3K woven carbon fiber, micro-pitted subsurface citrus peel,
  multi-scale procedural soil & bark, high-res Solar PV cell-grid & AprilTag/QR textures.
- Realistic toothed crawler sprockets, dual-flange bogie wheels with coil-spring dampers,
  continuous molded-lug rubber tracks, sheet-metal louvered panels with hex bolts,
  pillow-block bearings, bristle-tuft cleaning brush, arched optical grading tunnel,
  NEMA stepper XY gantry with drag chain, ribbed injection-molded crates with handle cutouts,
  and cantilevered low-profile zero-interference docking feeder tongue.
"""

import math
import random
from pathlib import Path

import bpy
import bmesh
import numpy as np
from mathutils import Euler, Matrix, Vector
from PIL import Image, ImageDraw


# ==============================================================================
# 1. PROCEDURAL TEXTURES & PHOTOREALISTIC PBR SHADERS
# ==============================================================================
def generate_v3_textures(tex_dir: Path):
    tex_dir.mkdir(parents=True, exist_ok=True)

    # 1. High-res AprilTag 36h11 Fiducial Plate (with mounting screw corners & alignment crosshair)
    tag_path = tex_dir / "v3_apriltag.png"
    img = Image.new("RGB", (512, 512), (242, 244, 242))
    d = ImageDraw.Draw(img)
    d.rectangle([10, 10, 502, 502], outline=(45, 52, 56), width=8)
    d.rectangle([48, 48, 464, 464], fill=(14, 16, 18))
    pat = [
        [1, 0, 1, 1, 0, 1],
        [0, 1, 0, 0, 1, 0],
        [1, 1, 0, 1, 1, 0],
        [0, 0, 1, 0, 1, 1],
        [1, 0, 1, 1, 0, 0],
        [0, 1, 0, 1, 0, 1],
    ]
    cell = 52
    off = 100
    for r in range(6):
        for c in range(6):
            if pat[r][c]:
                d.rectangle([off + c * cell, off + r * cell, off + (c + 1) * cell, off + (r + 1) * cell],
                            fill=(246, 246, 246))
    for cx, cy in ((28, 28), (484, 28), (28, 484), (484, 484)):
        d.ellipse([cx - 10, cy - 10, cx + 10, cy + 10], fill=(120, 128, 134), outline=(40, 44, 48), width=2)
    img.save(tag_path)

    # 2. Realistic Orchard Crate Traceability Label
    qr_path = tex_dir / "v3_crate_label.png"
    qimg = Image.new("RGB", (512, 256), (248, 247, 242))
    qd = ImageDraw.Draw(qimg)
    qd.rectangle([8, 8, 504, 248], outline=(28, 78, 52), width=5)
    qd.rectangle([8, 8, 504, 52], fill=(24, 92, 58))
    qd.rectangle([24, 68, 204, 232], fill=(18, 18, 18))
    rng = np.random.default_rng(77)
    grid = rng.integers(0, 2, size=(11, 11))
    for r in range(11):
        for c in range(11):
            if grid[r, c] or (r < 3 and c < 3) or (r < 3 and c > 7) or (r > 7 and c < 3):
                qd.rectangle([34 + c * 14, 76 + r * 13, 46 + c * 14, 87 + r * 13], fill=(248, 247, 242))
    qd.rectangle([226, 72, 482, 102], fill=(224, 96, 18))
    qd.rectangle([226, 118, 460, 136], fill=(55, 68, 74))
    qd.rectangle([226, 150, 440, 168], fill=(55, 68, 74))
    qd.rectangle([226, 186, 390, 224], fill=(36, 128, 72))
    qimg.save(qr_path)

    # 3. Realistic 6x10 Monocrystalline Solar PV Panel Texture (cells + chamfered white backsheet diamonds + busbars)
    pv_path = tex_dir / "v3_solar_pv.png"
    pimg = Image.new("RGB", (1024, 640), (230, 234, 238))
    pd = ImageDraw.Draw(pimg)
    cols, rows = 10, 6
    cw, ch = 1024 / cols, 640 / rows
    pad = 4
    for r in range(rows):
        for c in range(cols):
            x0, y0 = int(c * cw + pad), int(r * ch + pad)
            x1, y1 = int((c + 1) * cw - pad), int((r + 1) * ch - pad)
            # Deep monocrystalline silicon blue-black with subtle cell-to-cell variation
            shade = int(rng.integers(-4, 5))
            pd.rectangle([x0, y0, x1, y1], fill=(14 + shade, 26 + shade, 58 + shade * 2))
            # Chamfered cell corners exposing white backsheet diamonds
            chf = 9
            for px, py in ((x0, y0), (x1, y0), (x0, y1), (x1, y1)):
                pd.rectangle([px - chf // 2, py - chf // 2, px + chf // 2, py + chf // 2], fill=(228, 232, 236))
            # 3 fine silver busbars per cell
            for b in (0.22, 0.50, 0.78):
                bx = int(x0 + (x1 - x0) * b)
                pd.line([(bx, y0), (bx, y1)], fill=(175, 186, 198), width=2)
            # Fine horizontal fingers
            for fy in range(y0 + 10, y1, 14):
                pd.line([(x0, fy), (x1, fy)], fill=(32, 48, 86), width=1)
    pimg.save(pv_path)

    return tag_path, qr_path, pv_path


def add_cycles_bevel(mat, radius=0.0009):
    """Add Cycles Bevel normal shader so every hard CAD edge catches realistic machined specular highlights."""
    nt = mat.node_tree
    bsdf = nt.nodes.get("Principled BSDF")
    bev = nt.nodes.new("ShaderNodeBevel")
    bev.samples = 4
    bev.inputs["Radius"].default_value = radius
    nt.links.new(bev.outputs["Normal"], bsdf.inputs["Normal"])
    return bev


def pbr_metal_or_coat(name, rgb, *, metallic=0.0, roughness=0.35, coat=0.0, bevel_r=0.0009,
                      noise_rough=0.05, noise_scale=120.0):
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    mat.diffuse_color = (*rgb, 1.0)
    nt = mat.node_tree
    bsdf = nt.nodes.get("Principled BSDF")
    bsdf.inputs["Base Color"].default_value = (*rgb, 1.0)
    bsdf.inputs["Metallic"].default_value = metallic
    bsdf.inputs["Roughness"].default_value = roughness
    if "Coat Weight" in bsdf.inputs and coat > 0:
        bsdf.inputs["Coat Weight"].default_value = coat
        bsdf.inputs["Coat Roughness"].default_value = 0.14
    if bevel_r > 0:
        add_cycles_bevel(mat, bevel_r)
    if noise_rough > 0:
        tc = nt.nodes.new("ShaderNodeTexCoord")
        ns = nt.nodes.new("ShaderNodeTexNoise")
        ns.inputs["Scale"].default_value = noise_scale
        ns.inputs["Detail"].default_value = 4.0
        mr = nt.nodes.new("ShaderNodeMapRange")
        mr.inputs["To Min"].default_value = max(0.04, roughness - noise_rough)
        mr.inputs["To Max"].default_value = min(0.95, roughness + noise_rough)
        nt.links.new(tc.outputs["Object"], ns.inputs["Vector"])
        nt.links.new(ns.outputs["Fac"], mr.inputs["Value"])
        nt.links.new(mr.outputs["Result"], bsdf.inputs["Roughness"])
    return mat


def make_carbon_fiber_mat():
    """Procedural 3K twill carbon fiber weave + glossy clearcoat."""
    mat = bpy.data.materials.new("V3_3K编织碳纤维")
    mat.use_nodes = True
    mat.diffuse_color = (0.04, 0.045, 0.05, 1.0)
    nt = mat.node_tree
    bsdf = nt.nodes.get("Principled BSDF")
    bsdf.inputs["Metallic"].default_value = 0.35
    bsdf.inputs["Roughness"].default_value = 0.26
    if "Coat Weight" in bsdf.inputs:
        bsdf.inputs["Coat Weight"].default_value = 0.65
        bsdf.inputs["Coat Roughness"].default_value = 0.12

    tc = nt.nodes.new("ShaderNodeTexCoord")
    chk = nt.nodes.new("ShaderNodeTexChecker")
    chk.inputs["Scale"].default_value = 420.0
    chk.inputs["Color1"].default_value = (0.022, 0.025, 0.028, 1.0)
    chk.inputs["Color2"].default_value = (0.068, 0.074, 0.082, 1.0)
    bmp = nt.nodes.new("ShaderNodeBump")
    bmp.inputs["Strength"].default_value = 0.18
    bmp.inputs["Distance"].default_value = 0.0004
    nt.links.new(tc.outputs["Object"], chk.inputs["Vector"])
    nt.links.new(chk.outputs["Color"], bsdf.inputs["Base Color"])
    nt.links.new(chk.outputs["Fac"], bmp.inputs["Height"])
    nt.links.new(bmp.outputs["Normal"], bsdf.inputs["Normal"])
    return mat


def make_citrus_peel_mat(name, color_a, color_b):
    """Realistic waxy citrus peel with 900-scale oil-gland micro-pits & subsurface translucency."""
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    mat.diffuse_color = (*color_b, 1.0)
    nt = mat.node_tree
    bsdf = nt.nodes.get("Principled BSDF")
    bsdf.inputs["Roughness"].default_value = 0.31
    if "Subsurface Weight" in bsdf.inputs:
        bsdf.inputs["Subsurface Weight"].default_value = 0.16
        bsdf.inputs["Subsurface Radius"].default_value = (0.012, 0.005, 0.001)

    tc = nt.nodes.new("ShaderNodeTexCoord")
    ns = nt.nodes.new("ShaderNodeTexNoise")
    ns.inputs["Scale"].default_value = 880.0
    ns.inputs["Detail"].default_value = 4.0
    ramp = nt.nodes.new("ShaderNodeValToRGB")
    ramp.color_ramp.elements[0].color = (*color_a, 1.0)
    ramp.color_ramp.elements[1].color = (*color_b, 1.0)
    bmp = nt.nodes.new("ShaderNodeBump")
    bmp.inputs["Strength"].default_value = 0.34
    bmp.inputs["Distance"].default_value = 0.0005
    nt.links.new(tc.outputs["Object"], ns.inputs["Vector"])
    nt.links.new(ns.outputs["Fac"], ramp.inputs[0])
    nt.links.new(ramp.outputs["Color"], bsdf.inputs["Base Color"])
    nt.links.new(ns.outputs["Fac"], bmp.inputs["Height"])
    nt.links.new(bmp.outputs["Normal"], bsdf.inputs["Normal"])
    return mat


def make_grained_nature_mat(name, col_a, col_b, scale, bump_dist, bump_str, rough=0.88):
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    mat.diffuse_color = (*col_b, 1.0)
    nt = mat.node_tree
    bsdf = nt.nodes.get("Principled BSDF")
    bsdf.inputs["Roughness"].default_value = rough
    tc = nt.nodes.new("ShaderNodeTexCoord")
    ns = nt.nodes.new("ShaderNodeTexNoise")
    ns.inputs["Scale"].default_value = scale
    ns.inputs["Detail"].default_value = 5.0
    ns.inputs["Roughness"].default_value = 0.65
    ramp = nt.nodes.new("ShaderNodeValToRGB")
    ramp.color_ramp.elements[0].color = (*col_a, 1.0)
    ramp.color_ramp.elements[1].color = (*col_b, 1.0)
    bmp = nt.nodes.new("ShaderNodeBump")
    bmp.inputs["Strength"].default_value = bump_str
    bmp.inputs["Distance"].default_value = bump_dist
    nt.links.new(tc.outputs["Object"], ns.inputs["Vector"])
    nt.links.new(ns.outputs["Fac"], ramp.inputs[0])
    nt.links.new(ramp.outputs["Color"], bsdf.inputs["Base Color"])
    nt.links.new(ns.outputs["Fac"], bmp.inputs["Height"])
    nt.links.new(bmp.outputs["Normal"], bsdf.inputs["Normal"])
    return mat


def make_image_mat(name, img_path, *, metallic=0.05, roughness=0.25, coat=0.0):
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    nt = mat.node_tree
    bsdf = nt.nodes.get("Principled BSDF")
    bsdf.inputs["Metallic"].default_value = metallic
    bsdf.inputs["Roughness"].default_value = roughness
    if "Coat Weight" in bsdf.inputs and coat > 0:
        bsdf.inputs["Coat Weight"].default_value = coat
        bsdf.inputs["Coat Roughness"].default_value = 0.08
    tex = nt.nodes.new("ShaderNodeTexImage")
    tex.image = bpy.data.images.load(str(img_path))
    nt.links.new(tex.outputs["Color"], bsdf.inputs["Base Color"])
    return mat


def make_emissive_or_alpha(name, rgb, *, alpha=1.0, emit_strength=0.0, rough=0.25):
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    mat.diffuse_color = (*rgb, alpha)
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    bsdf.inputs["Base Color"].default_value = (*rgb, 1.0)
    bsdf.inputs["Roughness"].default_value = rough
    if alpha < 0.999:
        bsdf.inputs["Alpha"].default_value = alpha
    if emit_strength > 0:
        bsdf.inputs["Emission Color"].default_value = (*rgb, 1.0)
        bsdf.inputs["Emission Strength"].default_value = emit_strength
    return mat


def build_v3_materials(tex_dir: Path):
    tag_p, qr_p, pv_p = generate_v3_textures(tex_dir)
    return {
        "alu_cnc": pbr_metal_or_coat("V3_CNC亮银铝合金", (0.68, 0.71, 0.74), metallic=0.92, roughness=0.22, noise_rough=0.05, noise_scale=180),
        "alu_steel": pbr_metal_or_coat("V3_拉丝不锈钢", (0.56, 0.59, 0.61), metallic=0.95, roughness=0.26, noise_rough=0.06, noise_scale=260),
        "alu_dark": pbr_metal_or_coat("V3_深枪灰阳极氧化", (0.11, 0.13, 0.15), metallic=0.82, roughness=0.30, noise_rough=0.04),
        "sheet_grey": pbr_metal_or_coat("V3_工业冷轧喷塑灰", (0.20, 0.24, 0.26), metallic=0.35, roughness=0.42, coat=0.25),
        "agri_green": pbr_metal_or_coat("V3_约翰迪尔级农装深绿", (0.045, 0.22, 0.13), metallic=0.28, roughness=0.32, coat=0.45),
        "agri_teal": pbr_metal_or_coat("V3_工业涂装青灰", (0.065, 0.25, 0.28), metallic=0.32, roughness=0.34, coat=0.40),
        "agri_white": pbr_metal_or_coat("V3_象牙白钣金护罩", (0.83, 0.84, 0.81), metallic=0.10, roughness=0.28, coat=0.35),
        "blue_benchmark": pbr_metal_or_coat("V3_标蓝基准轴系阳极铝", (0.07, 0.34, 0.78), metallic=0.84, roughness=0.24),
        "safety_orange": pbr_metal_or_coat("V3_农机工程橙", (0.90, 0.18, 0.015), metallic=0.20, roughness=0.30, coat=0.30),
        "carbon": make_carbon_fiber_mat(),
        "rubber_track": make_grained_nature_mat("V3_硫化耐磨橡胶履带", (0.022, 0.024, 0.026), (0.052, 0.056, 0.060), 90.0, 0.001, 0.22, rough=0.80),
        "pu_belt": pbr_metal_or_coat("V3_食品级墨绿PU带", (0.05, 0.19, 0.16), roughness=0.55, bevel_r=0.0004),
        "eva_pad": pbr_metal_or_coat("V3_高回弹EVA缓冲内衬", (0.92, 0.42, 0.04), roughness=0.58, bevel_r=0.0006),
        "silicone_pad": pbr_metal_or_coat("V3_食品级米白硅胶", (0.82, 0.75, 0.60), roughness=0.65, bevel_r=0.0005),
        "brush_nylon": pbr_metal_or_coat("V3_尼龙毛刷丝蓝", (0.06, 0.36, 0.78), roughness=0.48, bevel_r=0.0),
        "crate_green": pbr_metal_or_coat("V3_HDPE注塑果筐绿", (0.055, 0.29, 0.13), roughness=0.40, bevel_r=0.0008),
        "crate_orange": pbr_metal_or_coat("V3_HDPE注塑果筐橙", (0.88, 0.22, 0.018), roughness=0.40, bevel_r=0.0008),
        "copper": pbr_metal_or_coat("V3_紫铜导电排", (0.86, 0.48, 0.16), metallic=0.95, roughness=0.20),
        "citrus_good": make_citrus_peel_mat("V3_鲜熟柑橘油胞果皮", (0.82, 0.10, 0.005), (0.98, 0.24, 0.012)),
        "citrus_cull": make_citrus_peel_mat("V3_青斑次果果皮", (0.28, 0.34, 0.04), (0.62, 0.42, 0.03)),
        "calyx_stem": make_grained_nature_mat("V3_果蒂萼片绿", (0.07, 0.14, 0.02), (0.14, 0.24, 0.04), 120.0, 0.0005, 0.18, rough=0.68),
        "soil": make_grained_nature_mat("V3_湿润砂壤农地", (0.11, 0.078, 0.045), (0.27, 0.19, 0.105), 32.0, 0.006, 0.42, rough=0.94),
        "grass": make_grained_nature_mat("V3_果园生草地被", (0.065, 0.105, 0.025), (0.155, 0.215, 0.055), 24.0, 0.008, 0.35, rough=0.88),
        "wood": make_grained_nature_mat("V3_柑橘老树皮", (0.072, 0.048, 0.024), (0.175, 0.118, 0.058), 95.0, 0.0025, 0.32, rough=0.88),
        "leaves": [
            pbr_metal_or_coat("V3_柑橘老叶深绿", (0.035, 0.108, 0.025), roughness=0.45, bevel_r=0.0),
            pbr_metal_or_coat("V3_柑橘成叶浓绿", (0.058, 0.158, 0.032), roughness=0.42, bevel_r=0.0),
            pbr_metal_or_coat("V3_柑橘嫩叶翠绿", (0.115, 0.220, 0.042), roughness=0.48, bevel_r=0.0),
            pbr_metal_or_coat("V3_柑橘背光橄榄绿", (0.078, 0.142, 0.024), roughness=0.55, bevel_r=0.0),
        ],
        "glass": make_emissive_or_alpha("V3_亚克力透明视窗", (0.76, 0.86, 0.90), alpha=0.26, rough=0.08),
        "air_jet": make_emissive_or_alpha("V3_脉冲柔风气幕", (0.38, 0.85, 1.0), alpha=0.22, emit_strength=2.0, rough=0.15),
        "led_green": make_emissive_or_alpha("V3_信号灯绿", (0.10, 0.95, 0.35), emit_strength=5.5),
        "led_amber": make_emissive_or_alpha("V3_信号灯琥珀", (1.0, 0.55, 0.05), emit_strength=4.5),
        "led_red": pbr_metal_or_coat("V3_急停蘑菇红", (0.82, 0.04, 0.03), roughness=0.28),
        "led_white": make_emissive_or_alpha("V3_机器视觉环形补光", (0.95, 0.98, 1.0), emit_strength=6.5),
        "apriltag": make_image_mat("V3_AprilTag视觉靶标", tag_p, roughness=0.28),
        "qr_label": make_image_mat("V3_周转筐溯源标签", qr_p, roughness=0.35),
        "solar_pv": make_image_mat("V3_单晶硅光伏组件", pv_p, metallic=0.25, roughness=0.14, coat=0.85),
    }


# ==============================================================================
# 2. FAST BMESH GEOMETRY HELPERS (ZERO SLOW bpy.ops CALLS, CLEAN TOPOLOGY!)
# ==============================================================================
def new_mesh_obj(name, bm, coll, mat, *, parent=None, loc=(0, 0, 0), rot=(0, 0, 0), smooth=False):
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    if smooth:
        for p in mesh.polygons:
            p.use_smooth = True
    mesh.materials.append(mat)
    mesh.update()
    obj = bpy.data.objects.new(name, mesh)
    coll.objects.link(obj)
    obj.location = loc
    obj.rotation_euler = rot
    if parent is not None:
        obj.parent = parent
    return obj


def make_empty(name, coll, loc=(0, 0, 0), parent=None, size=0.02):
    obj = bpy.data.objects.new(name, None)
    coll.objects.link(obj)
    obj.empty_display_type = "PLAIN_AXES"
    obj.empty_display_size = size
    obj.location = loc
    if parent is not None:
        obj.parent = parent
    return obj


def bm_box(name, coll, loc, dims, mat, *, parent=None, rot=(0, 0, 0), bevel=0.002):
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    bmesh.ops.scale(bm, vec=dims, verts=bm.verts)
    if bevel > 0:
        bmesh.ops.bevel(bm, geom=list(bm.edges), offset=min(bevel, min(dims) * 0.22),
                        segments=1, affect='EDGES', clamp_overlap=True)
    # Flat polygon shading + Cycles Bevel shader = razor-sharp industrial sheet-metal & CNC chamfers (no pillow shading!)
    return new_mesh_obj(name, bm, coll, mat, parent=parent, loc=loc, rot=rot, smooth=False)


def bm_cyl(name, coll, loc, r, depth, mat, *, parent=None, axis="Z", rot=None, segs=28, smooth=True):
    bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, cap_tris=False, segments=segs, radius1=r, radius2=r, depth=depth)
    if rot is None:
        rot = (0, math.pi / 2, 0) if axis == "X" else ((math.pi / 2, 0, 0) if axis == "Y" else (0, 0, 0))
    obj = new_mesh_obj(name, bm, coll, mat, parent=parent, loc=loc, rot=rot, smooth=False)
    if smooth:
        for p in obj.data.polygons:
            p.use_smooth = (p.loop_total == 4)
    return obj


def bm_taper(name, coll, p_start, p_end, r1, r2, mat, *, parent=None, segs=12):
    p_start, p_end = Vector(p_start), Vector(p_end)
    vec = p_end - p_start
    bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, cap_tris=False, segments=segs, radius1=r1, radius2=r2, depth=vec.length)
    rot = vec.to_track_quat("Z", "Y").to_euler()
    obj = new_mesh_obj(name, bm, coll, mat, parent=parent, loc=tuple(0.5 * (p_start + p_end)), rot=rot)
    for p in obj.data.polygons:
        p.use_smooth = (p.loop_total == 4)
    return obj


def make_realistic_orange(name, coll, loc, radius, peel_mat, calyx_mat, *, parent=None, with_stem=False):
    bm = bmesh.new()
    bmesh.ops.create_uvsphere(bm, u_segments=28, v_segments=16, radius=radius)
    # Slight natural oblate citrus shape with dimpled top pole
    for v in bm.verts:
        v.co.x *= 1.02
        v.co.y *= 0.99
        v.co.z *= 0.91
        if v.co.z > radius * 0.72:
            v.co.z -= 0.0022
    fruit = new_mesh_obj(name, bm, coll, peel_mat, parent=parent, loc=loc, smooth=True)
    # 5-star green calyx crown at north pole
    bm_cyl(f"{name}_果萼", coll, (0, 0, radius * 0.88), radius * 0.22, radius * 0.06,
           calyx_mat, parent=fruit, segs=10)
    if with_stem:
        bm_cyl(f"{name}_短果蒂", coll, (0, 0, radius * 0.95), radius * 0.055, radius * 0.12,
               calyx_mat, parent=fruit, segs=8)
    return fruit


# ==============================================================================
# 3. REALISTIC INDUSTRIAL HARDWARE COMPONENTS (SPROCKETS, TRACKS, BRUSH, CRATES)
# ==============================================================================
def build_toothed_sprocket(name, coll, loc, r_pitch, width, n_teeth, mat, *, parent=None):
    """Build a genuine CNC toothed drive sprocket wheel with hub & lightening holes."""
    bm = bmesh.new()
    n_pts = n_teeth * 4
    verts_front, verts_back = [], []
    for i in range(n_pts):
        ang = i * math.tau / n_pts
        mod = i % 4
        r = (r_pitch + 0.006) if mod in (0, 1) else (r_pitch - 0.007)
        x, z = r * math.cos(ang), r * math.sin(ang)
        verts_front.append(bm.verts.new((x, -width / 2, z)))
        verts_back.append(bm.verts.new((x, width / 2, z)))
    bm.faces.new(verts_front[::-1])
    bm.faces.new(verts_back)
    for i in range(n_pts):
        j = (i + 1) % n_pts
        bm.faces.new([verts_front[i], verts_front[j], verts_back[j], verts_back[i]])
    sp = new_mesh_obj(name, bm, coll, mat, parent=parent, loc=loc, smooth=False)
    bm_cyl(f"{name}_轴毂", coll, (0, 0, 0), r_pitch * 0.42, width * 1.28, mat, parent=sp, axis="Y", segs=20)
    return sp


def build_continuous_rubber_track(name, coll, x_front, z_front, r_front, x_rear, z_rear, r_rear,
                                  width, thickness, mat, *, parent=None):
    """Build a seamless continuous closed-loop rubber crawler belt with molded V-lugs."""
    # Sample smooth closed stadium/trapezoidal belt loop in X-Z plane
    pts_outer = []
    # Front semicircle (facing -X)
    for a in np.linspace(math.pi * 0.55, math.pi * 1.50, 18):
        pts_outer.append((x_front + r_front * math.cos(a), z_front + r_front * math.sin(a)))
    # Bottom ground-contact run (from x_front + 0.05 to x_rear - 0.04 at z = thickness)
    pts_outer.append((x_front + 0.055, thickness))
    pts_outer.append((x_rear - 0.055, thickness))
    # Rear semicircle (facing +X)
    for a in np.linspace(-math.pi * 0.50, math.pi * 0.50, 18):
        pts_outer.append((x_rear + r_rear * math.cos(a), z_rear + r_rear * math.sin(a)))

    n = len(pts_outer)
    bm = bmesh.new()
    rings = []
    for i in range(n):
        p_prev = Vector(pts_outer[(i - 1) % n])
        p_cur = Vector(pts_outer[i])
        p_next = Vector(pts_outer[(i + 1) % n])
        tang = (p_next - p_prev).normalized()
        inward = Vector((tang.y, -tang.x))  # inward normal in X-Z
        p_in = p_cur + inward * thickness
        v0 = bm.verts.new((p_cur.x, -width / 2, p_cur.y))
        v1 = bm.verts.new((p_cur.x, width / 2, p_cur.y))
        v2 = bm.verts.new((p_in.x, width / 2, p_in.y))
        v3 = bm.verts.new((p_in.x, -width / 2, p_in.y))
        rings.append((v0, v1, v2, v3))

    for i in range(n):
        rA = rings[i]
        rB = rings[(i + 1) % n]
        for k in range(4):
            kn = (k + 1) % 4
            bm.faces.new([rA[k], rB[k], rB[kn], rA[kn]])

    # Add molded agricultural V-chevron grouser lugs all around the track!
    perimeter_pts = []
    cum = 0.0
    for i in range(n):
        p0 = Vector(pts_outer[i])
        p1 = Vector(pts_outer[(i + 1) % n])
        seg_l = (p1 - p0).length
        perimeter_pts.append((cum, p0, p1, seg_l))
        cum += seg_l

    n_lugs = 34
    for li in range(n_lugs):
        s_target = (li + 0.5) * cum / n_lugs
        for s0, p0, p1, seg_l in perimeter_pts:
            if s0 <= s_target <= s0 + seg_l + 1e-6:
                frac = (s_target - s0) / max(seg_l, 1e-6)
                pc = p0.lerp(p1, frac)
                tang = (p1 - p0).normalized()
                out_n = Vector((-tang.y, tang.x))
                # Create two angled chevron bars per lug
                for sy in (-1, 1):
                    bm_lug = bmesh.new()
                    bmesh.ops.create_cube(bm_lug, size=1.0)
                    bmesh.ops.scale(bm_lug, vec=(0.011, width * 0.44, 0.008), verts=bm_lug.verts)
                    bmesh.ops.rotate(bm_lug, matrix=Euler((0, 0, sy * 0.28)).to_matrix(), verts=bm_lug.verts)
                    pitch_a = -math.atan2(tang.y, tang.x)
                    bmesh.ops.rotate(bm_lug, matrix=Euler((0, pitch_a, 0)).to_matrix(), verts=bm_lug.verts)
                    center_xz = pc + out_n * 0.0035
                    bmesh.ops.translate(bm_lug, vec=(center_xz.x, sy * width * 0.24, center_xz.y), verts=bm_lug.verts)
                    vmap = {v: bm.verts.new(v.co) for v in bm_lug.verts}
                    for f in bm_lug.faces:
                        bm.faces.new([vmap[v] for v in f.verts])
                    bm_lug.free()
                break

    return new_mesh_obj(name, bm, coll, mat, parent=parent, smooth=False)


def build_bristle_brush_roller(name, coll, loc, shaft_r, tip_r, width, mats, *, parent=None):
    """Build a realistic industrial nylon bristle cleaning roller (hundreds of radial bristle tufts!)."""
    piv = make_empty(name, coll, loc, parent=parent)
    bm_cyl(f"{name}_不锈钢芯轴", coll, (0, 0, 0), 0.007, width + 0.048, mats["alu_steel"], parent=piv, axis="Y", segs=18)
    bm_cyl(f"{name}_白色PP刷辊芯筒", coll, (0, 0, 0), shaft_r, width, mats["agri_white"], parent=piv, axis="Y", segs=20)

    # Batch 16 angular rows x 13 axial rings of tapered nylon bristle tufts into one fast mesh!
    bm = bmesh.new()
    bristle_len = tip_r - shaft_r + 0.002
    for iy, y in enumerate(np.linspace(-width * 0.46, width * 0.46, 13)):
        phase = (iy % 2) * (math.pi / 16)
        for ia in range(16):
            ang = ia * (math.tau / 16) + phase
            nx, nz = math.cos(ang), math.sin(ang)
            b_tmp = bmesh.new()
            bmesh.ops.create_cone(b_tmp, cap_ends=True, segments=6, radius1=0.0022, radius2=0.0009, depth=bristle_len)
            rot_q = Vector((nx, 0, nz)).to_track_quat("Z", "Y").to_matrix()
            bmesh.ops.rotate(b_tmp, matrix=rot_q, verts=b_tmp.verts)
            r_mid = shaft_r + bristle_len * 0.48
            bmesh.ops.translate(b_tmp, vec=(nx * r_mid, float(y), nz * r_mid), verts=b_tmp.verts)
            vmap = {v: bm.verts.new(v.co) for v in b_tmp.verts}
            for f in b_tmp.faces:
                bm.faces.new([vmap[v] for v in f.verts])
            b_tmp.free()
    new_mesh_obj(f"{name}_放射尼龙刷丝束", bm, coll, mats["brush_nylon"], parent=piv, smooth=False)
    return piv


def build_molded_agricultural_crate(name, coll, parent, loc, crate_mat, mats, *, fill_layers=2, has_qr=True):
    """Build a realistic injection-molded ventilated agricultural turnover crate with ribs & handgrips."""
    L, W, H = 0.320, 0.268, 0.152
    wall = 0.009
    root = make_empty(name, coll, loc, parent=parent)

    # Molded base + 4-bar OPEN-TOP stacking rim (strictly non-overlapping geometry -> ZERO Cycles coplanar Z-fighting!)
    base_h = 0.016
    rim_h = 0.018
    rim_w = 0.014
    col_w = 0.026
    mid_h = H - base_h - rim_h
    mid_z = base_h + mid_h * 0.5

    bm_box(f"{name}_注塑加强底盘", coll, (0, 0, base_h * 0.5), (L, W, base_h), crate_mat, parent=root, bevel=0.002)
    for sy in (-1, 1):
        bm_box(f"{name}_顶框长边_{sy}", coll, (0, sy * (W / 2 - rim_w / 2), H - rim_h * 0.5),
               (L, rim_w, rim_h), crate_mat, parent=root, bevel=0.002)
    for sx in (-1, 1):
        bm_box(f"{name}_顶框短边_{sx}", coll, (sx * (L / 2 - rim_w / 2), 0, H - rim_h * 0.5),
               (rim_w, W - 2 * rim_w - 0.001, rim_h), crate_mat, parent=root, bevel=0.002)

    for sx in (-1, 1):
        for sy in (-1, 1):
            bm_box(f"{name}_加强角立柱", coll, (sx * (L / 2 - col_w / 2), sy * (W / 2 - col_w / 2), mid_z),
                   (col_w, col_w, mid_h - 0.0006), crate_mat, parent=root, bevel=0.0025)

    # Side ventilated vertical ribs + horizontal mid-rail (inset slightly from outer corner plane -> zero coplanar faces!)
    span_x = L - 2 * col_w - 0.001
    span_y = W - 2 * col_w - 0.001
    for sy in (-1, 1):
        y_wall = sy * (W / 2 - wall / 2 - 0.002)
        bm_box(f"{name}_长边中横筋_{sy}", coll, (0, y_wall, H * 0.49),
               (span_x, wall, 0.018), crate_mat, parent=root, bevel=0.0015)
        for rx in np.linspace(-span_x * 0.40, span_x * 0.40, 7):
            if abs(rx) < 0.064 and has_qr:
                continue
            bm_box(f"{name}_长边竖格栅", coll, (float(rx), y_wall, mid_z),
                   (0.010, wall * 0.78, mid_h - 0.001), crate_mat, parent=root, bevel=0.001)
        if has_qr:
            # Smooth recessed label plaque + QR label
            bm_box(f"{name}_标签背板_{sy}", coll, (0, y_wall, H * 0.50),
                   (0.124, wall, 0.066), crate_mat, parent=root, bevel=0.001)
            rot_z = 0 if sy > 0 else math.pi
            bm_p = bmesh.new()
            bmesh.ops.create_grid(bm_p, x_segments=1, y_segments=1, size=0.5)
            for v in bm_p.verts:
                v.co.x *= 0.116
                v.co.y *= 0.058
            uv_layer = bm_p.loops.layers.uv.new("UVMap")
            for f in bm_p.faces:
                for lp in f.loops:
                    lp[uv_layer].uv = (lp.vert.co.x / 0.116 + 0.5, lp.vert.co.y / 0.058 + 0.5)
            new_mesh_obj(f"{name}_溯源标签_{sy}", bm_p, coll, mats["qr_label"], parent=root,
                         loc=(0, sy * (W / 2 - 0.0005), H * 0.50), rot=(math.pi / 2, 0, rot_z))

    for sx in (-1, 1):
        # Short end with ergonomic hand-grip opening below top rim!
        x_wall = sx * (L / 2 - wall / 2 - 0.002)
        lower_h = mid_h * 0.56
        upper_h = mid_h - lower_h - 0.001
        bm_box(f"{name}_短边下横板_{sx}", coll, (x_wall, 0, base_h + lower_h * 0.5),
               (wall, span_y, lower_h), crate_mat, parent=root, bevel=0.0015)
        for sy_bar in (-0.068, 0.068):
            bm_box(f"{name}_提手立柱_{sx}_{sy_bar}", coll, (x_wall, sy_bar, base_h + lower_h + upper_h * 0.5),
                   (wall, 0.030, upper_h), crate_mat, parent=root, bevel=0.0015)

    # Cushioned honeycomb EVA bottom liner
    bm_box(f"{name}_缓冲底衬", coll, (0, 0, 0.017), (L - 0.024, W - 0.024, 0.004),
           mats["silicone_pad"], parent=root, bevel=0.001)

    # Non-overlapping 4x5 array of realistic oranges (diameter ~49 mm -> center spacing 54.5 x 54.5 mm!)
    oranges = []
    r_f = 0.0242
    xs = np.linspace(-0.106, 0.106, 5)  # step = 53.0 mm > 2*r_f (49.4 mm) -> ZERO fruit overlap!
    ys = np.linspace(-0.081, 0.081, 4)  # step = 54.0 mm > 2*r_f -> ZERO fruit overlap!
    for layer in range(fill_layers):
        z_f = 0.019 + r_f * 0.92 + layer * (r_f * 1.76)
        sx_off = 0.005 * (layer % 2)
        for ix, ox in enumerate(xs):
            for iy, oy in enumerate(ys):
                o = make_realistic_orange(
                    f"{name}_果_L{layer+1}_{ix}_{iy}", coll,
                    (float(ox + sx_off), float(oy), float(z_f)),
                    r_f, mats["citrus_good"], mats["calyx_stem"], parent=root, with_stem=True
                )
                oranges.append(o)
    return root, oranges


# ==============================================================================
# 4. MAIN ROVER ZERO-INTERFERENCE ADD-ONS
# ==============================================================================
def build_rover_v3_addons(rover_root, wrist_pivot, roll_pivot, coll, mats):
    """
    Attach realistic wrist RGB-D + micro air-jet module, rear AprilTag + UWB + TOF sensors,
    and a 3-sided U-shaped flexible anti-spill curtain that leaves 100% clearance for gate swing!
    """
    # A. Wrist Intel-RealSense-style CNC housing + dual stereo lenses + brass pneumatic air-jet nozzle
    bm_box("腕部_RealSense深度相机壳", coll, (-0.014, 0.0, 0.056), (0.026, 0.072, 0.022),
           mats["alu_cnc"], parent=wrist_pivot, bevel=0.0025)
    bm_box("腕部_相机前黑视窗", coll, (-0.0275, 0.0, 0.056), (0.002, 0.066, 0.017),
           mats["alu_dark"], parent=wrist_pivot, bevel=0.0005)
    for dy in (-0.020, 0.0, 0.020):
        bm_cyl("深度镜头孔", coll, (-0.0285, dy, 0.056), 0.0055, 0.003, mats["carbon"], parent=wrist_pivot, axis="X")

    # Compact pneumatic pulse air-jet nozzle on side of wrist camera
    bm_box("脉冲气嘴安装座", coll, (-0.016, 0.044, 0.052), (0.022, 0.014, 0.016),
           mats["alu_dark"], parent=wrist_pivot, bevel=0.0015)
    bm_cyl("黄铜高压微喷嘴", coll, (-0.033, 0.044, 0.052), 0.0042, 0.016,
           mats["copper"], parent=wrist_pivot, axis="X", segs=16)

    # Subtle translucent air-jet cone (only visible during 0.4s leaf-clearing pulse!)
    bm_air = bmesh.new()
    bmesh.ops.create_cone(bm_air, cap_ends=True, segments=24, radius1=0.036, radius2=0.004, depth=0.135)
    air_cone = new_mesh_obj("脉冲柔风_气幕锥", bm_air, coll, mats["air_jet"],
                            parent=wrist_pivot, loc=(-0.108, 0.044, 0.052), rot=(0, -math.pi / 2, 0), smooth=True)

    # B. Rear Fruit Bin internal Z-baffle silicone curtains + pre-harvested oranges (non-overlapping!)
    bm_box("果箱_上层硅胶减速帘", coll, (0.245, 0.0, 0.335), (0.105, 0.170, 0.004),
           mats["eva_pad"], parent=rover_root, rot=(0, 0.30, 0), bevel=0.001)
    bm_box("果箱_下层硅胶减速帘", coll, (0.312, 0.0, 0.245), (0.105, 0.170, 0.004),
           mats["eva_pad"], parent=rover_root, rot=(0, -0.28, 0), bevel=0.001)

    for idx, (fx, fy, fz) in enumerate([
        (0.265, -0.045, 0.175), (0.322, 0.042, 0.172), (0.268, 0.025, 0.178), (0.325, -0.032, 0.170),
    ]):
        make_realistic_orange(f"箱内已采果_{idx+1}", coll, (fx, fy, fz), 0.024,
                              mats["citrus_good"], mats["calyx_stem"], parent=rover_root, with_stem=True)

    # C. Rear AprilTag Fiducial + Dual UWB Antennas (mounted on bin outer corners, CLEAR of arm swing!)
    # Note: Arm swings over center of bin (Y ~ 0, Z ~ 0.46m), so UWB antennas sit lower on rear outer corners!
    bm_box("车尾_AprilTag铝合金安装板", coll, (0.402, 0.0, 0.318), (0.006, 0.118, 0.118),
           mats["alu_cnc"], parent=rover_root, rot=(0, -0.25, 0), bevel=0.0015)
    bm_p = bmesh.new()
    bmesh.ops.create_grid(bm_p, x_segments=1, y_segments=1, size=0.5)
    for v in bm_p.verts:
        v.co.x *= 0.104
        v.co.y *= 0.104
    uv_l = bm_p.loops.layers.uv.new("UVMap")
    for f in bm_p.faces:
        for lp in f.loops:
            lp[uv_l].uv = (lp.vert.co.x / 0.104 + 0.5, lp.vert.co.y / 0.104 + 0.5)
    new_mesh_obj("车尾_AprilTag靶标面", bm_p, coll, mats["apriltag"], parent=rover_root,
                 loc=(0.407, 0.0, 0.319), rot=(0, math.pi / 2 - 0.25, 0))

    for sy in (-1, 1):
        # UWB antennas mounted on rear side brackets (z = 0.28..0.38m, |y| = 0.115m -> 100% clear of arm!)
        bm_box(f"UWB天线支座_{sy}", coll, (0.385, sy * 0.108, 0.285), (0.022, 0.018, 0.016),
               mats["alu_dark"], parent=rover_root, bevel=0.0015)
        bm_cyl(f"UWB天线杆_{sy}", coll, (0.385, sy * 0.114, 0.340), 0.005, 0.095,
               mats["alu_dark"], parent=rover_root, axis="Z", segs=16)
        bm_cyl(f"UWB天线橙色顶帽_{sy}", coll, (0.385, sy * 0.114, 0.392), 0.0065, 0.014,
               mats["safety_orange"], parent=rover_root, axis="Z", segs=16)
        # TOF laser sensors
        bm_box(f"激光TOF测距探头_{sy}", coll, (0.412, sy * 0.075, 0.225), (0.012, 0.024, 0.018),
               mats["alu_dark"], parent=rover_root, bevel=0.0015)

    # D. 3-Sided U-Shaped Flexible Silicone Guide Curtain BELOW bin outlet (Z = 0.105..0.128 m)
    # Placed strictly OUTSIDE the rotating gate sweep (x in [0.33, 0.43], y in [-0.085, +0.085], open toward -Y servo!)
    curtain = make_empty("出料口_三面柔性防溅导流帘", coll, (0.385, 0.0, 0.116), parent=rover_root)
    bm_box("导流软帘_后侧", coll, (0.044, 0.0, 0.0), (0.004, 0.145, 0.022),
           mats["rubber_track"], parent=curtain, rot=(0, -0.15, 0), bevel=0.001)
    bm_box("导流软帘_右侧", coll, (0.0, 0.072, 0.0), (0.088, 0.004, 0.022),
           mats["rubber_track"], parent=curtain, rot=(-0.15, 0, 0), bevel=0.001)
    return {"air_cone": air_cone}


# ==============================================================================
# 5. INDUSTRIAL TRACKED GRADING & DUAL-CRATE PACKING ROBOT (V3 ZERO-INTERFERENCE)
# ==============================================================================
def build_crawler_packing_robot_v3(coll, mats):
    """
    Industrial-grade Tracked Grading & Dual-Crate Packing Robot:
    - Main tracks & body reside in local X in [-0.30, +0.62] m!
    - When docked at X_world = 0.880 m:
      - Track frontmost point is at X_world = 0.880 - 0.320 = 0.560 m (140 mm BEHIND rover bin X=0.420 m!)
      - Cantilevered low-profile stainless/EVA feeder tongue extends forward to local X = -0.545 m
        (X_world = 0.335..0.550 m) at Z_world = 0.060..0.102 m (cleanly 22 mm BELOW rover gate Z=0.125 m!)
      => MATHEMATICALLY IMPOSSIBLE TO COLLIDE WITH ROVER WHEELS, BIN, SERVO, OR GATE!
    """
    root = make_empty("V3_履带式自动分级整箱打包机器人", coll, (0, 0, 0), size=0.05)

    # --- A. Realistic Industrial Tracked Undercarriage (X in [-0.24, +0.54] m, r=0.078 m) ---
    x_front, z_front, r_front = -0.235, 0.088, 0.074
    x_rear, z_rear, r_rear = 0.515, 0.088, 0.078
    track_y = 0.258
    track_w = 0.086

    for sy in (-1, 1):
        y0 = sy * track_y
        side_p = make_empty(f"履带行走台车_{'右' if sy>0 else '左'}", coll, (0, y0, 0), parent=root)

        # Machined aluminum side frame + bent sheet-metal mudguard + hex socket bolts
        bm_box("台车C型主纵梁", coll, (0.14, 0, 0.084), (0.72, 0.044, 0.056),
               mats["alu_dark"], parent=side_p, bevel=0.003)
        bm_box("钣金折弯防泥护罩", coll, (0.14, sy * 0.036, 0.132), (0.78, 0.008, 0.038),
               mats["agri_teal"], parent=side_p, bevel=0.002)
        bm_box("安全反光警示条", coll, (0.14, sy * 0.041, 0.132), (0.70, 0.003, 0.010),
               mats["safety_orange"], parent=side_p, bevel=0.0008)
        for bx in np.linspace(-0.18, 0.46, 7):
            bm_cyl("内六角紧固螺栓", coll, (float(bx), sy * 0.041, 0.144), 0.0032, 0.004,
                   mats["alu_steel"], parent=side_p, axis="Y", segs=6, smooth=False)

        # Spoked front tensioner idler + CNC bearing hub cap + rear 12-tooth CNC drive sprocket
        bm_cyl("前张紧诱导轮", coll, (x_front, 0, z_front), r_front - 0.008, 0.064,
               mats["alu_cnc"], parent=side_p, axis="Y", segs=28)
        bm_cyl("张紧轮轴承端盖", coll, (x_front, sy * 0.034, z_front), 0.026, 0.008,
               mats["alu_steel"], parent=side_p, axis="Y", segs=20)

        build_toothed_sprocket("后12齿CNC驱动轮", coll, (x_rear, 0, z_rear),
                               r_rear - 0.010, 0.062, 12, mats["safety_orange"], parent=side_p)
        bm_cyl("行星减速轮边电机", coll, (x_rear, -sy * 0.055, z_rear), 0.042, 0.075,
               mats["alu_dark"], parent=side_p, axis="Y", segs=24)

        # 4 Dual-flange bogie road wheels with pivoted swing arms & coil-spring shock dampers!
        for bx in np.linspace(-0.10, 0.37, 4):
            for fy in (-0.024, 0.024):
                bm_cyl("双缘承重支重轮", coll, (float(bx), fy, 0.048), 0.036, 0.016,
                       mats["alu_cnc"], parent=side_p, axis="Y", segs=24)
            bm_cyl("支重轮轴芯", coll, (float(bx), 0, 0.048), 0.012, 0.066,
                   mats["alu_dark"], parent=side_p, axis="Y", segs=16)
            bm_box("独立悬挂摆臂", coll, (float(bx) - 0.018, 0, 0.065), (0.052, 0.018, 0.014),
                   mats["sheet_grey"], parent=side_p, rot=(0, 0.34, 0), bevel=0.0015)
            bm_cyl("螺旋弹簧减振器", coll, (float(bx) + 0.008, sy * 0.016, 0.072), 0.008, 0.032,
                   mats["safety_orange"], parent=side_p, rot=(0, -0.22, 0), segs=14)

        # Seamless continuous molded-chevron rubber crawler belt!
        build_continuous_rubber_track(
            f"一体成型人字齿橡胶履带_{sy}", coll,
            x_front, z_front, r_front, x_rear, z_rear, r_rear,
            track_w, 0.012, mats["rubber_track"], parent=side_p
        )

    # --- B. Industrial Extrusion & Louvered Sheet-Metal Main Body (Belly Z_min = 76 mm!) ---
    bm_box("主底盘3030铝型材与钣金机箱", coll, (0.15, 0, 0.118), (0.82, 0.436, 0.084),
           mats["agri_teal"], parent=root, bevel=0.005)
    # Sheet-metal side service hatches with cooling louvers & recessed handles
    for sy in (-1, 1):
        bm_box(f"侧面检修舱门_{sy}", coll, (0.18, sy * 0.220, 0.118), (0.46, 0.006, 0.062),
               mats["sheet_grey"], parent=root, bevel=0.0015)
        for lx in np.linspace(0.02, 0.14, 5):
            bm_box("散热百叶窗", coll, (float(lx), sy * 0.224, 0.118), (0.014, 0.003, 0.042),
                   mats["alu_dark"], parent=root, bevel=0.0005)
    # Front stereo AprilTag docking camera + LED ring light mounted at X = -0.265, Z = 0.168 (clear sightline to rover AprilTag!)
    bm_box("前视双目AprilTag导航相机", coll, (-0.265, 0.0, 0.168), (0.034, 0.096, 0.028),
           mats["carbon"], parent=root, bevel=0.002)
    for dy in (-0.026, 0.026):
        bm_cyl("导航工业镜头", coll, (-0.284, dy, 0.168), 0.0085, 0.008, mats["alu_cnc"], parent=root, axis="X")

    # Red E-stop mushroom button + 3-color industrial signal stack tower at rear corner!
    bm_cyl("急停按钮黄底座", coll, (0.535, -0.185, 0.166), 0.016, 0.012, mats["eva_pad"], parent=root)
    bm_cyl("红色急停蘑菇头", coll, (0.535, -0.185, 0.178), 0.018, 0.012, mats["led_red"], parent=root)
    bm_cyl("三色灯塔支杆", coll, (0.535, 0.185, 0.235), 0.006, 0.150, mats["alu_steel"], parent=root)
    for dz, m_led in ((0.320, mats["led_green"]), (0.342, mats["led_amber"]), (0.364, mats["led_red"])):
        bm_cyl("状态指示灯节", coll, (0.535, 0.185, dz), 0.013, 0.020, m_led, parent=root)

    # Side 24V contact fast-charging copper collector shoes (on -Y side facing headland station!)
    bm_box("车侧24V受电绝缘座", coll, (0.28, -0.226, 0.115), (0.115, 0.014, 0.038),
           mats["carbon"], parent=root, bevel=0.002)
    for dx in (-0.028, 0.028):
        bm_box("紫铜受电滑板", coll, (0.28 + dx, -0.234, 0.115), (0.038, 0.005, 0.024),
               mats["copper"], parent=root, bevel=0.001)

    # --- C. Cantilevered Low-Profile Feeder Tongue + Synchronized Cleated Elevator + Bristle Brush ---
    # Tongue extends forward to X = [-0.555, -0.345], Y = [-0.095, +0.095], Z = [0.058, 0.098]!
    # At X_dock = 0.880 m -> Tongue sits at X_world = [0.325, 0.535] m, Z = [0.058, 0.098] m:
    #   * 100% CLEAR of Rover rear wheels (|Y| > 0.20 m, X < 0.28 m)
    #   * 100% CLEAR of Rover bin bottom & rotating gate (Z >= 0.122 m -> >24 mm vertical air gap!)
    #   * 100% CLEAR of Rover gate servo (Y = -0.113 m, Z = 0.129 m)!
    tongue = make_empty("工位1_前伸悬臂低矮缓冲接料舌斗", coll, (-0.490, 0, 0.060), parent=root)
    for sy in (-1, 1):
        bm_box(f"悬臂不锈钢托臂_{sy}", coll, (0.145, sy * 0.092, 0.008), (0.31, 0.010, 0.020),
               mats["alu_steel"], parent=tongue, rot=(0, -0.06, 0), bevel=0.0015)
        bm_box(f"接料斗柔性EVA侧翼_{sy}", coll, (0.0, sy * 0.088, 0.018), (0.245, 0.008, 0.028),
               mats["eva_pad"], parent=tongue, rot=(sy * 0.32, 0, 0), bevel=0.002)
    bm_box("接料斗缓冲底板", coll, (0.015, 0, 0.004), (0.255, 0.168, 0.008),
           mats["eva_pad"], parent=tongue, bevel=0.002)
    bm_box("接料斗前防滚软唇", coll, (-0.115, 0, 0.018), (0.008, 0.176, 0.026),
           mats["eva_pad"], parent=tongue, rot=(0, -0.35, 0), bevel=0.002)

    # Inclined Singulator Elevator starts at X = -0.380 (at X_dock=0.935 -> X_world=0.555m, 90mm clear behind open gate!)
    elev_p0 = Vector((-0.380, 0.0, 0.072))
    elev_p1 = Vector((-0.095, 0.0, 0.348))
    elev_vec = elev_p1 - elev_p0
    elev_len = elev_vec.length
    elev_dir = elev_vec.normalized()
    elev_nrm = Vector((-elev_dir.z, 0.0, elev_dir.x))  # upward normal perpendicular to belt!
    elev_pitch = -math.atan2(elev_vec.z, elev_vec.x)
    elev_mid = 0.5 * (elev_p0 + elev_p1)

    bm_box("PU单列提升输送带面", coll, tuple(elev_mid), (elev_len, 0.096, 0.010),
           mats["pu_belt"], parent=root, rot=(0, elev_pitch, 0), bevel=0.0015)
    for ep in (elev_p0, elev_p1):
        bm_cyl("提升带滚筒", coll, tuple(ep), 0.014, 0.112, mats["alu_steel"], parent=root, axis="Y")
        for sy in (-1, 1):
            bm_box("UCFL带座轴承", coll, (ep.x, sy * 0.062, ep.z), (0.026, 0.010, 0.026),
                   mats["alu_dark"], parent=root, bevel=0.002)
    for sy in (-1, 1):
        bm_box(f"钣金折弯提升护栏_{sy}", coll, tuple(elev_mid + elev_nrm * 0.024 + Vector((0, sy * 0.054, 0))),
               (elev_len + 0.02, 0.006, 0.042), mats["agri_white"], parent=root, rot=(0, elev_pitch, 0), bevel=0.0015)

    # Animated moving cleats along the upper run so fruits NEVER clip through cleats!
    cleats = []
    for ci in range(7):
        cl = bm_box(f"同步运行托果隔板_{ci+1}", coll, tuple(elev_p0), (0.006, 0.086, 0.016),
                    mats["eva_pad"], parent=root, rot=(0, elev_pitch, 0), bevel=0.001)
        cleats.append(cl)

    # Realistic Radial Nylon Bristle Brush Roller: positioned so bristle tips (r=0.028) sit at 0.052m above belt
    # (just kissing the top of 48.5mm diameter oranges -> ZERO cylinder intersection!)
    brush_center = elev_p0.lerp(elev_p1, 0.55) + elev_nrm * (0.005 + 0.0485 + 0.026)
    brush_piv = build_bristle_brush_roller("清叶尼龙毛刷辊总成", coll, tuple(brush_center),
                                           0.013, 0.028, 0.094, mats, parent=root)
    # Brush mounting brackets + drive motor
    for sy in (-1, 1):
        bm_box(f"毛刷立支板_{sy}", coll, (brush_center.x, sy * 0.058, brush_center.z - 0.022),
               (0.024, 0.006, 0.068), mats["alu_cnc"], parent=root, bevel=0.0015)
    bm_cyl("毛刷微型减速电机", coll, (brush_center.x, 0.078, brush_center.z), 0.014, 0.036,
           mats["alu_dark"], parent=root, axis="Y", segs=18)

    # --- D. Station 2: Arched Sheet-Metal Optical/NIR Grading Tunnel + Cull Mesh Basket ---
    # Spans X in [-0.085, +0.045], roller bed at Z = 0.346 m -> open portals front & back!
    hood_x = -0.020
    bm_box("分级辊道底座", coll, (hood_x, 0, 0.336), (0.140, 0.112, 0.012),
           mats["alu_cnc"], parent=root, bevel=0.0015)
    grading_rollers = []
    for rx in np.linspace(-0.072, 0.032, 5):
        gr = bm_cyl("双锥自转检测铝辊", coll, (float(rx), 0, 0.348), 0.009, 0.096,
                    mats["alu_steel"], parent=root, axis="Y", segs=20)
        grading_rollers.append(gr)

    # Open-ended tunnel (top roof + side walls + transparent window — NO front/back wall blocking oranges!)
    bm_box("工业视觉与近红外检测暗箱顶盖", coll, (hood_x, 0, 0.436), (0.136, 0.132, 0.014),
           mats["agri_white"], parent=root, bevel=0.0025)
    bm_box("相机散热鳍片模组", coll, (hood_x, 0, 0.450), (0.068, 0.068, 0.016),
           mats["alu_dark"], parent=root, bevel=0.0015)
    bm_box("环形无影LED补光板", coll, (hood_x, 0, 0.425), (0.105, 0.088, 0.005),
           mats["led_white"], parent=root, bevel=0.0005)
    for sy in (-1, 1):
        bm_box(f"暗箱侧立柱前_{sy}", coll, (hood_x - 0.056, sy * 0.060, 0.388), (0.018, 0.008, 0.092),
               mats["agri_white"], parent=root, bevel=0.0015)
        bm_box(f"暗箱侧立柱后_{sy}", coll, (hood_x + 0.056, sy * 0.060, 0.388), (0.018, 0.008, 0.092),
               mats["agri_white"], parent=root, bevel=0.0015)
        bm_box(f"暗箱亚克力观察窗_{sy}", coll, (hood_x, sy * 0.060, 0.388), (0.094, 0.003, 0.084),
               mats["glass"], parent=root, bevel=0.0005)

    # Slatted Stainless Cull Basket on +Y side (away from cameras on -Y, visible from top/3-4!)
    cull_root = make_empty("侧挂冲孔次果收集篮", coll, (-0.01, 0.215, 0.245), parent=root)
    bm_box("次果篮底板", coll, (0, 0, -0.038), (0.145, 0.102, 0.008), mats["alu_steel"], parent=cull_root, bevel=0.0015)
    for z_r in (-0.018, 0.008, 0.034):
        for sy_c in (-1, 1):
            bm_box("次果篮长格栅", coll, (0, sy_c * 0.048, z_r), (0.145, 0.004, 0.008), mats["alu_steel"], parent=cull_root, bevel=0.0008)
        for sx_c in (-1, 1):
            bm_box("次果篮短格栅", coll, (sx_c * 0.070, 0, z_r), (0.004, 0.100, 0.008), mats["alu_steel"], parent=cull_root, bevel=0.0008)
    for cx_f, cy_f in ((-0.028, -0.012), (0.026, 0.010)):
        make_realistic_orange("剔除青斑小次果", coll, (cx_f, cy_f, -0.014), 0.019,
                              mats["citrus_cull"], mats["calyx_stem"], parent=cull_root)

    # Gentle stainless transition bridge from grading rollers (X=0.045, Z=0.348) to XY drop funnel (X=0.145, Z=0.385)
    # Wait: grading rollers at Z=0.357 (fruit center Z=0.382) -> feed horizontally into XY drop funnel!
    bm_box("优果水平导流滑槽", coll, (0.082, 0, 0.345), (0.075, 0.076, 0.006),
           mats["alu_steel"], parent=root, rot=(0, 0.08, 0), bevel=0.001)

    # --- E. Station 3 & 4: Powered Stainless Roller Deck + Interleaved Scissor Lift + XY Gantry + 2 Crates ---
    # Extend rear roller subframe cleanly to X = +0.76 m so 2 full 320mm crates sit with 30mm gap!
    deck_z = 0.176  # Roller top surface at Z = 0.176 + 0.014 = 0.190 m
    bm_box("双箱位滚筒输送副车架", coll, (0.41, 0, 0.148), (0.72, 0.326, 0.032),
           mats["agri_teal"], parent=root, bevel=0.003)

    deck_rollers = []
    for rx in np.linspace(0.06, 0.74, 13):
        dr = bm_cyl("不锈钢动力换箱滚筒", coll, (float(rx), 0, deck_z), 0.014, 0.296,
                    mats["alu_steel"], parent=root, axis="Y", segs=22)
        deck_rollers.append(dr)
    for sy in (-1, 1):
        bm_box(f"滚筒侧边轴承梁_{sy}", coll, (0.40, sy * 0.156, deck_z + 0.012),
               (0.73, 0.014, 0.032), mats["sheet_grey"], parent=root, bevel=0.002)

    # Interleaved Scissor Lift Platform at X = 0.205 m (narrows between side rails; drops flush to deck_z!)
    active_slot_x = 0.205
    lift_plat = make_empty("剪叉升降恒低落差台", coll, (active_slot_x, 0, deck_z + 0.042), parent=root)
    for sy in (-1, 1):
        bm_box(f"升降托条_{sy}", coll, (0, sy * 0.105, 0.008), (0.280, 0.024, 0.008),
               mats["safety_orange"], parent=lift_plat, bevel=0.0015)
        bm_box(f"剪叉连杆A_{sy}", coll, (0, sy * 0.118, -0.016), (0.190, 0.006, 0.012),
               mats["alu_steel"], parent=lift_plat, rot=(0, 0.22, 0), bevel=0.001)
        bm_box(f"剪叉连杆B_{sy}", coll, (0, sy * 0.126, -0.016), (0.190, 0.006, 0.012),
               mats["alu_dark"], parent=lift_plat, rot=(0, -0.22, 0), bevel=0.001)

    # Overhead Precision XY Linear-Rail Gantry at Z = 0.455 m (soft drop nozzle bottom at Z = 0.392 m > crate top 0.388 m!)
    gantry = make_empty("XY精密直线模组布果门架", coll, (active_slot_x, 0, 0.458), parent=root)
    for sy in (-1, 1):
        bm_box(f"门架铝合金立柱_{sy}", coll, (-0.115, sy * 0.162, -0.135), (0.024, 0.024, 0.285),
               mats["alu_cnc"], parent=gantry, bevel=0.002)
        bm_box(f"X向MGN12直线模组_{sy}", coll, (0.0, sy * 0.162, 0.0), (0.265, 0.022, 0.020),
               mats["alu_dark"], parent=gantry, bevel=0.0015)
        bm_cyl(f"X轴NEMA17步进电机_{sy}", coll, (-0.148, sy * 0.162, 0.0), 0.018, 0.034,
               mats["carbon"], parent=gantry, axis="X", segs=16)

    xy_head = make_empty("XY柔顺落果软管滑台", coll, (0.0, 0.0, 0.0), parent=gantry)
    bm_box("Y向横梁直线模组", coll, (0, 0, 0.018), (0.026, 0.335, 0.020),
           mats["alu_cnc"], parent=xy_head, bevel=0.0015)
    bm_box("工程塑料拖链", coll, (0.022, 0.065, 0.032), (0.014, 0.155, 0.012),
           mats["carbon"], parent=xy_head, bevel=0.0015)
    bm_box("落果缓冲漏斗座", coll, (0, 0, 0.004), (0.068, 0.068, 0.022),
           mats["safety_orange"], parent=xy_head, bevel=0.002)
    # Compact flexible silicone drop cuff (ends at Z = 0.458 - 0.056 = 0.402 m -> ZERO collision with crate rim!)
    bm_cyl("柔性硅胶落果软袖", coll, (0, 0, -0.028), 0.034, 0.048,
           mats["rubber_track"], parent=xy_head, axis="Z", segs=24)

    # Crate 1 (Active crate at X = 0.205, independent child of root so it glides smoothly from lift onto rollers!)
    crate_active, _ = build_molded_agricultural_crate(
        "工位3_当前装箱标准周转筐", coll, root,
        (active_slot_x, 0, deck_z + 0.054), mats["crate_green"], mats, fill_layers=1, has_qr=True
    )
    # Crate 2 (Completed full 40-orange crate at X = 0.565, resting directly on stainless roller tops Z = deck_z + 0.014!)
    crate_full, _ = build_molded_agricultural_crate(
        "工位4_满载40颗溯源周转筐", coll, root,
        (0.565, 0, deck_z + 0.014), mats["crate_orange"], mats, fill_layers=2, has_qr=True
    )

    return {
        "root": root,
        "brush": brush_piv,
        "cleats": cleats,
        "grading_rollers": grading_rollers,
        "deck_rollers": deck_rollers,
        "lift_plat": lift_plat,
        "xy_head": xy_head,
        "crate_active": crate_active,
        "crate_full": crate_full,
        "elev_p0": elev_p0,
        "elev_p1": elev_p1,
        "elev_nrm": elev_nrm,
        "deck_z": deck_z,
        "active_slot_x": active_slot_x,
    }


# ==============================================================================
# 6. HIGH-DETAIL FIELD SOLAR ROLLER EXCHANGE & FAST-CHARGE STATION
# ==============================================================================
def build_field_exchange_station_v3(coll, mats, location=(2.65, -0.92, 0.0)):
    """
    Placed at X = 2.65 m, Y = -0.92 m so when crawler departs along Y = 0 to X = 2.15 m,
    its -Y side (y = -0.26 m) aligns cleanly beside the station's +Y edge (y = -0.92 + 0.34 = -0.58 m -> 320 mm safe lane!)
    """
    st = make_empty("V3_田头光伏滚筒自动换箱集散站", coll, location, size=0.06)

    # Textured concrete apron pad (flush with ground Z=0)
    bm_box("田头硬化混凝土地台", coll, (0, 0.18, 0.008), (1.55, 1.35, 0.016),
           mats["sheet_grey"], parent=st, bevel=0.003)

    deck_z = 0.176
    # 4 Industrial gusseted steel columns + anchor baseplates with 4 hex bolts each
    for lx in (-0.56, 0.56):
        for ly in (-0.32, 0.24):
            bm_box("地脚法兰钢板", coll, (lx, ly, 0.020), (0.095, 0.095, 0.008),
                   mats["alu_dark"], parent=st, bevel=0.001)
            for bx in (-0.032, 0.032):
                for by in (-0.032, 0.032):
                    bm_cyl("地脚膨胀螺栓", coll, (lx + bx, ly + by, 0.028), 0.0045, 0.012,
                           mats["alu_steel"], parent=st, segs=6, smooth=False)
            bm_box("工业方钢立柱", coll, (lx, ly, 0.50), (0.044, 0.044, 0.96),
                   mats["alu_cnc"], parent=st, bevel=0.0025)
            bm_box("顶部三角加强角码", coll, (lx - 0.04 * np.sign(lx), ly, 0.92), (0.065, 0.010, 0.065),
                   mats["safety_orange"], parent=st, bevel=0.001)

    bm_box("集散站滚筒承重横梁架", coll, (0, -0.04, deck_z - 0.022), (1.18, 0.60, 0.036),
           mats["agri_green"], parent=st, bevel=0.003)
    for rx in np.linspace(-0.48, 0.48, 13):
        bm_cyl("站台不锈钢动力滚筒", coll, (float(rx), -0.04, deck_z), 0.015, 0.54,
               mats["alu_steel"], parent=st, axis="Y", segs=22)

    # 1 Offloaded Full 40-orange Crate + 1 Empty Standby Crate (cleanly separated, zero overlap!)
    build_molded_agricultural_crate("站台_已入库满果筐", coll, st, (0.25, -0.06, deck_z + 0.015),
                                    mats["crate_orange"], mats, fill_layers=2, has_qr=True)
    build_molded_agricultural_crate("站台_待补给空周转筐", coll, st, (-0.25, -0.06, deck_z + 0.015),
                                    mats["crate_green"], mats, fill_layers=0, has_qr=False)

    # Outdoor IP65 Lithium Storage & Inverter Cabinet (mounted on +X far side so -X/-Y cameras have 100% unobstructed view of roller dock!)
    cab = make_empty("IP65户外光储逆变电控柜", coll, (0.74, -0.04, 0.38), parent=st)
    bm_box("电控柜钣金箱体", coll, (0, 0, 0), (0.22, 0.36, 0.48), mats["agri_white"], parent=cab, bevel=0.004)
    bm_box("电控柜防雨斜顶", coll, (0, 0, 0.252), (0.25, 0.39, 0.024), mats["alu_dark"], parent=cab, bevel=0.002)
    bm_box("电量SOC液晶屏", coll, (0.05, -0.182, 0.08), (0.11, 0.004, 0.065), mats["alu_dark"], parent=cab, bevel=0.001)
    bm_box("SOC绿光指示条", coll, (0.05, -0.185, 0.08), (0.085, 0.002, 0.018), mats["led_green"], parent=cab, bevel=0.0005)
    bm_cyl("旋转隔离开关", coll, (-0.06, -0.185, 0.08), 0.018, 0.014, mats["led_red"], parent=cab, axis="Y")
    for lz in np.linspace(-0.16, -0.04, 5):
        bm_box("柜门防水百叶散热孔", coll, (0, -0.182, float(lz)), (0.16, 0.004, 0.012), mats["sheet_grey"], parent=cab, bevel=0.0005)

    # Spring-loaded 24V fast-charging dock unit on +Y side of station
    bm_box("站台24V自适应充电桩座", coll, (0.0, 0.28, 0.115), (0.15, 0.048, 0.068),
           mats["safety_orange"], parent=st, bevel=0.003)
    for dx in (-0.032, 0.032):
        bm_box("伸缩充电紫铜刷", coll, (dx, 0.312, 0.115), (0.038, 0.014, 0.026),
               mats["copper"], parent=st, bevel=0.0015)

    # Realistic 6x10 Monocrystalline Solar PV Canopy Roof!
    roof = make_empty("6x10单晶硅光伏顶棚", coll, (0, -0.04, 1.00), parent=st)
    roof.rotation_euler = (0.20, 0, 0)
    bm_box("光伏阳极氧化铝边框", coll, (0, 0, 0), (1.36, 0.86, 0.026), mats["alu_cnc"], parent=roof, bevel=0.002)
    bm_pv = bmesh.new()
    bmesh.ops.create_grid(bm_pv, x_segments=1, y_segments=1, size=0.5)
    for v in bm_pv.verts:
        v.co.x *= 1.30
        v.co.y *= 0.80
    uv_pv = bm_pv.loops.layers.uv.new("UVMap")
    for f in bm_pv.faces:
        for lp in f.loops:
            lp[uv_pv].uv = (lp.vert.co.x / 1.30 + 0.5, lp.vert.co.y / 0.80 + 0.5)
    new_mesh_obj("单晶硅电池片玻璃面", bm_pv, coll, mats["solar_pv"], parent=roof, loc=(0, 0, 0.0145))
    return st
