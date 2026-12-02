"""
Photorealistic Closed-Loop SLAM + AprilTag Verification + Wrist RGB-D PBVS Picking Operation Simulation (Blender 4.5):
  - Driven by exact 300-frame coupled trajectory (`closedloop_slam_pbvs_trajectory.npz`)
  - Mounts realistic Livox Mid-360 3D LiDAR SLAM + Co-located RGB/AprilTag camera + Open Halo Roll-Cage on Part 35
  - Features dynamic breeze-swaying fruiting twigs, elastic branch rebound upon stem snap (Frame 160),
    mottled green-yellow turn-color mandarin (#2), unripe green fruit (#C), weathered orchard pebbles & fallen leaves,
    and double-sided ROW-03 AprilTag galvanized station post
  - Runs strict BVHTree 3D triangle-mesh zero-interference verification (including Arm vs Part-35 SLAM module!)
  - Renders 6 Full-HD (1920x1080) Cycles OptiX ray-traced keyframes + 2 synchronized 300-frame animation passes
    (1920x1080 Cinema Director View + 640x360 Live Eye-in-Hand Wrist RGB-D Camera Feed!).
"""

from __future__ import annotations
import json
import math
import random
import sys
from pathlib import Path

import bpy
import bmesh
import numpy as np
from mathutils import Euler, Matrix, Vector
from mathutils.bvhtree import BVHTree
from PIL import Image, ImageDraw

REPO = Path(r"C:\Users\Abandon\Desktop\ai factory\zyj3\zyj_repo")
SIM_DIR = REPO / "slam_vision_picking_sim"
KF_DIR = SIM_DIR / "keyframes"
KF_DIR.mkdir(parents=True, exist_ok=True)

BLEND_DIR = Path(r"C:\Users\Abandon\Desktop\ai factory\zyj3\blender_v4")
BLEND_DIR.mkdir(parents=True, exist_ok=True)
CACHE_DIR = BLEND_DIR / "anim_cache"
CACHE_DIR.mkdir(parents=True, exist_ok=True)
BLEND_PATH = BLEND_DIR / "03_SLAM扫码与双级视觉伺服精准摘果写实操作仿真.blend"

V3_DIR = REPO / "v3_system_upgrade/blender_v3"
PICK_DIR = REPO / "process/blender/citrus_pick_blender"
ROUGH_DIR = REPO / "process/blender/citrus_chassis_rough"
sys.path[:0] = [str(V3_DIR), str(PICK_DIR), str(ROUGH_DIR)]

from scene_common import cad_point, collection, frame_key, load_robot, material, matrix_parent, pivot
from make_rough_blender import load_group_assets, make_side, palette, shaft_angle
from rough_kinematics import AXLE_DIRECTIONS, STEER_AXIS, WHEELS_MM, closure, turn, wheel_centers
from subsystems_v3 import (
    add_cycles_bevel, bm_box, bm_cyl, bm_taper, build_crawler_packing_robot_v3,
    build_rover_v3_addons, build_v3_materials, make_emissive_or_alpha, make_empty,
    make_grained_nature_mat, make_image_mat, make_realistic_orange, new_mesh_obj, pbr_metal_or_coat,
)
from build_and_render_v3 import (
    J6_AXES, J6_CENTERS, PICK_ZERO, RAIL_DIR, add_cam, add_curved_leaf_batch,
    build_botanical_tree, build_seamless_tube, bvh_world, collect_meshes, pair_overlaps, setup_lighting_v3,
)

FPS = 24
LAST_FRAME = 300
BUMPS_L = ((0.22, 0.20, 0.032), (0.64, 0.22, -0.018), (1.28, 0.25, 0.035))
BUMPS_R = ((0.18, 0.21, -0.022), (0.58, 0.22, 0.028), (1.24, 0.25, -0.016))


def track_profile_v5(x, bumps):
    x = np.asarray(x, dtype=float)
    z = np.zeros_like(x)
    for cx, hw, amp in bumps:
        u = np.clip((x - cx) / hw, -1.0, 1.0)
        z += 0.5 * amp * (1.0 + np.cos(np.pi * u))
    return z


def ground_height_v5(x, y):
    x = np.asarray(x, dtype=float)
    y = np.asarray(y, dtype=float)
    zL = track_profile_v5(x, BUMPS_L)
    zR = track_profile_v5(x, BUMPS_R)
    w_lr = np.clip((y + 0.25) / 0.50, 0.0, 1.0)
    road_z = zL * (1.0 - w_lr) + zR * w_lr
    bank = np.clip((np.abs(y) - 0.68) / 0.48, 0.0, 1.0)
    bank = bank * bank * (3.0 - 2.0 * bank)
    bed_z = 0.058 + 0.016 * np.sin(x * 1.85 + y * 1.55)
    return road_z * (1.0 - bank) + bed_z * bank


def make_mottled_turncolor_peel_mat():
    """Realistic early-ripening Suzhou Miyagawa mandarin peel: sun-kissed orange blended with chlorophyll green."""
    mat = bpy.data.materials.new("V5_早熟宫川黄绿转色果皮")
    mat.use_nodes = True
    nt = mat.node_tree
    bsdf = nt.nodes.get("Principled BSDF")
    bsdf.inputs["Roughness"].default_value = 0.27
    if "Coat Weight" in bsdf.inputs:
        bsdf.inputs["Coat Weight"].default_value = 0.62
        bsdf.inputs["Coat Roughness"].default_value = 0.14
    if "Subsurface Weight" in bsdf.inputs:
        bsdf.inputs["Subsurface Weight"].default_value = 0.14
        bsdf.inputs["Subsurface Radius"].default_value = (0.010, 0.006, 0.001)

    tc = nt.nodes.new("ShaderNodeTexCoord")
    # Macro mottling noise (patches of ripe gold-orange vs green-yellow calyx zone)
    ns_macro = nt.nodes.new("ShaderNodeTexNoise")
    ns_macro.inputs["Scale"].default_value = 18.0
    ns_macro.inputs["Detail"].default_value = 3.5
    ramp = nt.nodes.new("ShaderNodeValToRGB")
    ramp.color_ramp.elements[0].position = 0.34
    ramp.color_ramp.elements[0].color = (0.10, 0.29, 0.022, 1.0)   # Chlorophyll citrus green patch
    ramp.color_ramp.elements[1].position = 0.66
    ramp.color_ramp.elements[1].color = (0.94, 0.35, 0.014, 1.0)   # Ripe tangerine orange cheek

    # Micro oil-gland pore bump
    ns_pore = nt.nodes.new("ShaderNodeTexNoise")
    ns_pore.inputs["Scale"].default_value = 860.0
    ns_pore.inputs["Detail"].default_value = 4.0
    bmp = nt.nodes.new("ShaderNodeBump")
    bmp.inputs["Strength"].default_value = 0.34
    bmp.inputs["Distance"].default_value = 0.0005

    nt.links.new(tc.outputs["Object"], ns_macro.inputs["Vector"])
    nt.links.new(ns_macro.outputs["Fac"], ramp.inputs[0])
    nt.links.new(ramp.outputs["Color"], bsdf.inputs["Base Color"])
    nt.links.new(tc.outputs["Object"], ns_pore.inputs["Vector"])
    nt.links.new(ns_pore.outputs["Fac"], bmp.inputs["Height"])
    nt.links.new(bmp.outputs["Normal"], bsdf.inputs["Normal"])
    return mat


def make_unripe_green_peel_mat():
    """Immature dark-green citrus peel (rejected by CIELAB ripeness filter)."""
    mat = bpy.data.materials.new("V5_未熟深青果皮")
    mat.use_nodes = True
    nt = mat.node_tree
    bsdf = nt.nodes.get("Principled BSDF")
    bsdf.inputs["Roughness"].default_value = 0.32
    if "Coat Weight" in bsdf.inputs:
        bsdf.inputs["Coat Weight"].default_value = 0.48
        bsdf.inputs["Coat Roughness"].default_value = 0.18
    tc = nt.nodes.new("ShaderNodeTexCoord")
    ns = nt.nodes.new("ShaderNodeTexNoise")
    ns.inputs["Scale"].default_value = 820.0
    ns.inputs["Detail"].default_value = 4.0
    ramp = nt.nodes.new("ShaderNodeValToRGB")
    ramp.color_ramp.elements[0].color = (0.032, 0.125, 0.016, 1.0)
    ramp.color_ramp.elements[1].color = (0.068, 0.205, 0.026, 1.0)
    bmp = nt.nodes.new("ShaderNodeBump")
    bmp.inputs["Strength"].default_value = 0.36
    bmp.inputs["Distance"].default_value = 0.0005
    nt.links.new(tc.outputs["Object"], ns.inputs["Vector"])
    nt.links.new(ns.outputs["Fac"], ramp.inputs[0])
    nt.links.new(ramp.outputs["Color"], bsdf.inputs["Base Color"])
    nt.links.new(ns.outputs["Fac"], bmp.inputs["Height"])
    nt.links.new(bmp.outputs["Normal"], bsdf.inputs["Normal"])
    return mat


def generate_row03_apriltag_plaque(tex_dir: Path) -> Path:
    """Create a crisp industrial aluminum UV-printed AprilTag 36h11 ROW-03 station sign."""
    out_p = tex_dir / "v5_row03_apriltag.png"
    img = Image.new("RGB", (600, 720), (246, 248, 249))
    d = ImageDraw.Draw(img)
    # Dark industrial border + top green header bar
    d.rectangle([10, 10, 590, 710], outline=(24, 32, 38), width=8)
    d.rectangle([18, 18, 582, 118], fill=(18, 92, 54))
    # Header accent stripes (clean geometric industrial badge)
    d.rectangle([34, 42, 168, 94], fill=(238, 128, 18))
    d.rectangle([188, 48, 558, 66], fill=(240, 246, 242))
    d.rectangle([188, 78, 468, 92], fill=(178, 218, 194))

    # Crisp 8x8 AprilTag 36h11 ID #03 fiducial matrix in center!
    tag_x0, tag_y0, cell = 76, 152, 56  # 8 * 56 = 448 px
    # White quiet zone + black outer 1-cell border + 6x6 payload
    bits_8x8 = [
        [1, 1, 1, 1, 1, 1, 1, 1],
        [1, 0, 0, 0, 0, 0, 0, 1],
        [1, 0, 1, 1, 0, 1, 0, 1],
        [1, 0, 1, 0, 0, 0, 0, 1],
        [1, 0, 0, 1, 1, 0, 0, 1],
        [1, 0, 1, 0, 1, 1, 0, 1],
        [1, 0, 0, 0, 0, 0, 0, 1],
        [1, 1, 1, 1, 1, 1, 1, 1],
    ]
    for r in range(8):
        for c in range(8):
            col = (18, 20, 22) if bits_8x8[r][c] == 1 else (248, 249, 250)
            d.rectangle([tag_x0 + c * cell, tag_y0 + r * cell,
                         tag_x0 + (c + 1) * cell, tag_y0 + (r + 1) * cell], fill=col)

    # Bottom status bar + mounting bolt markings
    d.rectangle([42, 626, 558, 682], fill=(30, 41, 52))
    d.rectangle([62, 644, 240, 664], fill=(42, 196, 108))
    d.rectangle([264, 646, 532, 662], fill=(210, 220, 228))
    img.save(out_p)
    return out_p


def build_realistic_slam_unit_v5(coll, parent, loc, mats):
    """
    Build the confirmed industrial Livox Mid-360 3D LiDAR SLAM + Co-Located RGB/AprilTag Camera +
    4x Shore-50A Silicone Dampers + Open Safety-Orange Branch-Deflector Halo on Part 35 (-184, -109, 271.7 mm).
    Returns (unit_empty, solid_meshes_for_bvh, laser_ray_group_and_objs).
    """
    unit = make_empty("V5_35号碳翼_3D_SLAM与扫码融合总成", coll, loc, parent=parent, size=0.025)
    mat_ir_dome = pbr_metal_or_coat("V5_红外透波高光罩", (0.015, 0.018, 0.024), metallic=0.08, roughness=0.045, coat=0.96)
    mat_silicone_iso = pbr_metal_or_coat("V5_50A硅胶减振蓝", (0.08, 0.38, 0.82), roughness=0.52)
    mat_ar_lens = pbr_metal_or_coat("V5_蓝膜镀膜镜头", (0.02, 0.06, 0.16), metallic=0.16, roughness=0.03, coat=1.0)

    solid_meshes = []
    solid_meshes.append(bm_box("SLAM底板_碳纤转接座", coll, (0, 0, 0.003), (0.088, 0.082, 0.005), mats["carbon"], parent=unit, bevel=0.0015))
    for dx in (-0.034, 0.034):
        for dy in (-0.031, 0.031):
            solid_meshes.append(bm_cyl("M4内六角紧固螺钉", coll, (dx, dy, 0.007), 0.0032, 0.004, mats["alu_steel"], parent=unit, segs=6, smooth=False))
            solid_meshes.append(bm_cyl("50A硅胶减振柱", coll, (dx * 0.82, dy * 0.82, 0.012), 0.0065, 0.012, mat_silicone_iso, parent=unit, segs=18))

    head = make_empty("SLAM前倾8度散热云台", coll, (0, 0, 0.020), parent=unit)
    head.rotation_euler = (0.0, -math.radians(8.0), 0.0)
    solid_meshes.append(bm_box("CNC铝合金减振上托盘", coll, (0, 0, 0.003), (0.080, 0.076, 0.006), mats["alu_cnc"], parent=head, bevel=0.002))
    solid_meshes.append(bm_cyl("LiDAR铝合金散热底座", coll, (-0.004, 0, 0.018), 0.0325, 0.024, mats["alu_cnc"], parent=head, segs=32))
    for fi in range(16):
        ang = fi * math.tau / 16.0
        solid_meshes.append(bm_box(f"散热鳍片_{fi}", coll, (-0.004 + 0.033 * math.cos(ang), 0.033 * math.sin(ang), 0.018),
                                   (0.004, 0.0022, 0.020), mats["alu_dark"], parent=head, rot=(0, 0, ang), bevel=0.0004))

    bm_cyl("内部Risley旋转棱镜芯", coll, (-0.004, 0, 0.038), 0.021, 0.014, mats["copper"], parent=head, rot=(0, 0.25, 0), segs=24)
    bm_dome = bmesh.new()
    bmesh.ops.create_uvsphere(bm_dome, u_segments=36, v_segments=20, radius=0.0315)
    for v in list(bm_dome.verts):
        if v.co.z < -0.004:
            bm_dome.verts.remove(v)
        else:
            v.co.z *= 0.92
    solid_meshes.append(new_mesh_obj("LiDAR红外透波球罩", bm_dome, coll, mat_ir_dome, parent=head, loc=(-0.004, 0, 0.032), smooth=True))
    solid_meshes.append(bm_cyl("球罩顶部金属铭牌盖", coll, (-0.004, 0, 0.0605), 0.017, 0.003, mats["alu_dark"], parent=head, segs=24))
    bm_cyl("状态环形绿光LED", coll, (-0.004, 0, 0.0305), 0.0332, 0.0022, mats["led_green"], parent=head, segs=32)

    # Co-located Short-Baseline Global-Shutter RGB & AprilTag Camera
    cam_box = make_empty("共基座短基线扫码与色彩相机", coll, (-0.024, -0.046, 0.022), parent=head)
    cam_box.rotation_euler = (0.0, math.radians(6.0), math.radians(-12.0))  # Slight inward/upward cant toward +Y canopy & ROW-03 tag!
    solid_meshes.append(bm_box("工业色彩相机CNC壳体", coll, (0, 0, 0), (0.032, 0.028, 0.028), mats["alu_dark"], parent=cam_box, bevel=0.0022))
    for cz in (-0.010, 0.010):
        for cy in (-0.010, 0.010):
            bm_cyl("M2.5面板螺钉", coll, (-0.0165, cy, cz), 0.0014, 0.0018, mats["alu_steel"], parent=cam_box, axis="X", segs=6, smooth=False)
    solid_meshes.append(bm_cyl("全局快门镜头筒", coll, (-0.019, 0, 0), 0.0102, 0.009, mats["alu_cnc"], parent=cam_box, axis="X", segs=28))
    solid_meshes.append(bm_cyl("铝合金消光遮光罩", coll, (-0.0235, 0, 0), 0.0108, 0.003, mats["alu_dark"], parent=cam_box, axis="X", segs=28))
    bm_cyl("多层镀膜凸透镜", coll, (-0.0232, 0, 0), 0.0074, 0.0022, mat_ar_lens, parent=cam_box, axis="X", segs=24)
    for li in range(6):
        la = li * math.tau / 6.0
        bm_cyl(f"微型偏振补光灯_{li}", coll, (-0.0246, 0.0088 * math.cos(la), 0.0088 * math.sin(la)),
               0.0009, 0.0012, mats["led_white"], parent=cam_box, axis="X", segs=10)

    # Open-Halo Branch-Deflecting Roll Cage (100% open top for +52 deg canopy rays!)
    for sx, sy in ((-0.036, -0.033), (-0.036, 0.033), (0.030, -0.033), (0.030, 0.033)):
        solid_meshes.append(bm_cyl("防刮枝护笼不锈钢立柱", coll, (sx, sy, 0.037), 0.0022, 0.064, mats["alu_steel"], parent=head, segs=14))
    halo_pts = [(-0.036, -0.033), (-0.043, 0.0), (-0.036, 0.033), (-0.003, 0.038),
                (0.030, 0.033), (0.036, 0.0), (0.030, -0.033), (-0.003, -0.038)]
    for hi in range(len(halo_pts)):
        p1, p2 = halo_pts[hi], halo_pts[(hi + 1) % len(halo_pts)]
        solid_meshes.append(bm_taper(f"镂空导流防撞顶环_{hi}", coll, (p1[0], p1[1], 0.069), (p2[0], p2[1], 0.069),
                                     0.0028, 0.0028, mats["safety_orange"], parent=head, segs=14))
        solid_meshes.append(bm_cyl(f"顶环圆角_{hi}", coll, (p1[0], p1[1], 0.069), 0.0029, 0.003, mats["safety_orange"], parent=head, segs=14))

    # M12 Aviation Waterproof Connector + Braided Harness
    solid_meshes.append(bm_cyl("M12航空防水接头", coll, (0.036, 0, 0.016), 0.0068, 0.022, mats["alu_steel"], parent=head, axis="X", segs=16))
    solid_meshes.append(bm_cyl("高柔屏蔽线束", coll, (0.052, 0.006, 0.012), 0.0044, 0.028, mats["rubber_track"], parent=head, rot=(0, 1.25, 0.3), segs=14))

    # Animated Non-Repetitive Rosette Laser Scan Beams (sweeping during Stage 1 SLAM navigation & AprilTag lock!)
    fan_piv = make_empty("Risley非重复花瓣扫描旋转核", coll, (-0.004, 0, 0.046), parent=head)
    mat_beam = make_emissive_or_alpha("V5_激光扫描青束", (0.10, 0.94, 1.00), alpha=0.52, emit_strength=4.0, rough=0.1)
    ray_dirs = [
        (-0.82,  0.54, 0.42),   # Toward +Y picking tree canopy & target mandarin #1!
        (-0.88,  0.64, 0.56),   # Toward upper canopy turn-color fruit #2!
        (-0.96,  0.52, 0.12),   # Directly onto ROW-03 AprilTag fiducial plaque!
        (-0.98,  0.18, 0.22),   # Forward corridor lookahead
        (-0.92, -0.24, 0.18),   # Left corridor lookahead
        (-0.84,  0.24, -0.18),  # Right wheel-rut obstacle preview
        (-0.84, -0.18, -0.18),  # Left wheel-rut obstacle preview
    ]
    ray_objs = []
    for ri, (rx, ry, rz) in enumerate(ray_dirs):
        beam = bm_taper(f"SLAM采样激光束_{ri}", coll, (0, 0, 0), (rx, ry, rz), 0.0008, 0.0016, mat_beam, parent=fan_piv, segs=8)
        ray_objs.append(beam)

    return unit, solid_meshes, (fan_piv, ray_objs)


def build_orchard_v5(coll, mats):
    """Photorealistic Suzhou dwarf mandarin orchard with weathered pebbles, fallen leaves, ROW-03 AprilTag & dynamic twigs."""
    rng = random.Random(202612)

    # 1. Sculpted wet sandy-loam ruts & grassed inter-row strip
    nx, ny = 156, 114
    xs = np.linspace(-3.2, 4.4, nx)
    ys = np.linspace(-3.0, 3.2, ny)
    XX, YY = np.meshgrid(xs, ys, indexing="ij")
    ZZ = ground_height_v5(XX, YY)
    verts = [Vector((float(XX[i, j]), float(YY[i, j]), float(ZZ[i, j])))
             for i in range(nx) for j in range(ny)]
    faces, mat_idx = [], []
    for i in range(nx - 1):
        for j in range(ny - 1):
            a, b = i * ny + j, (i + 1) * ny + j
            c, d = (i + 1) * ny + (j + 1), i * ny + (j + 1)
            faces.append((a, b, c, d))
            ymid = 0.5 * (ys[j] + ys[j + 1])
            in_track = (0.10 < abs(ymid) < 0.42) and (xs[i] < 2.45)
            mat_idx.append(0 if in_track else 1)

    gmesh = bpy.data.meshes.new("V5_写实湿润砂壤车辙地形")
    gmesh.from_pydata(verts, [], faces)
    gmesh.materials.append(mats["soil"])
    gmesh.materials.append(mats["grass"])
    gmesh.polygons.foreach_set("material_index", mat_idx)
    for p in gmesh.polygons:
        p.use_smooth = True
    gmesh.update()
    coll.objects.link(bpy.data.objects.new("V5_写实湿润砂壤车辙地形", gmesh))

    # 2. Weathered 3D Orchard Stones & Soil Clods + Fallen Autumn/Green Citrus Leaves (huge realism boost!)
    mat_pebble = make_grained_nature_mat("V5_果园风化砾石", (0.20, 0.18, 0.15), (0.38, 0.35, 0.30), 65.0, 0.003, 0.35, rough=0.86)
    mat_dry_leaf = pbr_metal_or_coat("V5_地面枯黄落叶", (0.34, 0.22, 0.045), roughness=0.68, bevel_r=0.0)
    bm_peb = bmesh.new()
    for _ in range(44):
        px = rng.uniform(-2.1, 2.2)
        py = rng.choice([rng.uniform(-1.6, -0.46), rng.uniform(-0.08, 0.08), rng.uniform(0.46, 1.55)])
        pz = float(ground_height_v5(px, py))
        b_tmp = bmesh.new()
        bmesh.ops.create_icosphere(b_tmp, subdivisions=2, radius=rng.uniform(0.010, 0.024))
        for v in b_tmp.verts:
            v.co.x *= rng.uniform(0.85, 1.35)
            v.co.y *= rng.uniform(0.80, 1.25)
            v.co.z *= rng.uniform(0.42, 0.65)
            v.co += Vector((px, py, pz + 0.003))
        vmap = {v: bm_peb.verts.new(v.co) for v in b_tmp.verts}
        for f in b_tmp.faces:
            bm_peb.faces.new([vmap[v] for v in f.verts])
        b_tmp.free()
    new_mesh_obj("果园风化碎石群", bm_peb, coll, mat_pebble, smooth=True)

    fallen_pts = [
        Vector((rx, ry, float(ground_height_v5(rx, ry)) + 0.006))
        for rx, ry in [(rng.uniform(-2.0, 2.1), rng.uniform(-1.5, 1.6)) for _ in range(56)]
        if not (0.14 < abs(ry) < 0.38)
    ]
    add_curved_leaf_batch("果园地面自然落叶层", fallen_pts, coll, [mat_dry_leaf, mats["leaves"][0], mats["leaves"][3], mat_dry_leaf], rng, (0.050, 0.082))

    # 3. Lush Multi-Blade Grass Tufts
    g_verts, g_faces = [], []
    for _ in range(480):
        gx = rng.uniform(-2.6, 3.4)
        gy = rng.choice([rng.uniform(0.50, 2.3), rng.uniform(-2.6, -0.58), rng.uniform(-0.07, 0.07)])
        gz = float(ground_height_v5(gx, gy))
        for _ in range(4):
            dx, dy = rng.uniform(-0.022, 0.022), rng.uniform(-0.022, 0.022)
            gh = rng.uniform(0.026, 0.078)
            idx0 = len(g_verts)
            g_verts.extend([
                (gx + dx - 0.0038, gy + dy, gz),
                (gx + dx + 0.0038, gy + dy, gz),
                (gx + dx + rng.uniform(-0.014, 0.014), gy + dy + 0.009, gz + gh),
            ])
            g_faces.append((idx0, idx0 + 1, idx0 + 2))
    gm = bpy.data.meshes.new("果园生草地被叶片")
    gm.from_pydata(g_verts, [], g_faces)
    gm.materials.append(mats["grass"])
    coll.objects.link(bpy.data.objects.new("果园生草地被叶片", gm))

    # 4. Botanical Citrus Trees along +Y Picking Row & Background Row
    hero_tree_fork = None
    for idx, tx in enumerate((-1.65, -0.58, 0.52, 1.62, 2.75)):
        fk = build_botanical_tree(f"采摘行柑橘树_{idx+1}", (tx, 1.05), 1.02, coll, mats, rng, clear_corridor=(idx == 1))
        if idx == 1:
            hero_tree_fork = fk
    for idx, tx in enumerate((-1.15, 0.12, 1.38)):
        build_botanical_tree(f"后排背景柑橘树_{idx+1}", (tx, 2.25), 1.12, coll, mats, rng)

    # 5. Industrial Galvanized ROW-03 AprilTag 36h11 Station Post at (-0.92, +0.46, 0.0)
    # Angled so +X/-Y faces BOTH the approaching rover on Y=0 AND our cinema cameras on -Y!
    stake = make_empty("果园ROW03_AprilTag工位立柱", coll, (-0.92, 0.46, float(ground_height_v5(-0.92, 0.46))))
    stake.rotation_euler = (0.0, 0.0, -0.58)  # Local +X points toward (+0.84, -0.55) -> directly facing rover & camera!
    stake_post = bm_cyl("热镀锌工位立柱钢管", coll, (0, 0, 0.24), 0.012, 0.48, mats["alu_steel"], parent=stake, segs=20)
    stake_back = bm_box("铝塑耐候工位码背板", coll, (0.015, 0, 0.37), (0.006, 0.146, 0.174), mats["alu_dark"], parent=stake, bevel=0.002)
    for uz in (0.31, 0.43):
        bm_cyl("不锈钢U型抱箍", coll, (0.004, 0, uz), 0.015, 0.008, mats["alu_cnc"], parent=stake, segs=16)
    bm_q = bmesh.new()
    uv_lay = bm_q.loops.layers.uv.new("UVMap")
    for sx, rev in ((0.019, False), (0.011, True)):
        qv = [bm_q.verts.new((sx, -0.068, 0.288)), bm_q.verts.new((sx, 0.068, 0.288)),
              bm_q.verts.new((sx, 0.068, 0.452)), bm_q.verts.new((sx, -0.068, 0.452))]
        if rev:
            qv.reverse()
        qf = bm_q.faces.new(qv)
        for lp, uv in zip(qf.loops, ((0, 0), (1, 0), (1, 1), (0, 1))):
            lp[uv_lay].uv = uv
    stake_face = new_mesh_obj("ROW03_AprilTag双面标牌", bm_q, coll, mats["row03_tag"], parent=stake, smooth=False)

    # 6. Hero Bough + Dynamic Breeze-Swaying Distal Twig Pivot (`twig_piv`) + Secondary Canopy Fruits (#C Unripe, #2 Turn-Color)!
    target_pos = Vector((-0.545, 0.165, 0.675))
    tw_root = hero_tree_fork if hero_tree_fork is not None else Vector((-0.58, 1.02, 0.66))
    tw_mid = Vector((-0.59, 0.68, 0.85))
    tw1 = Vector((-0.585, 0.42, 0.82))
    tw2_world = target_pos + Vector((-0.042, 0.035, 0.096))

    # Rigid proximal mother branch (tw_root -> tw_mid -> tw1)
    sup_prox = build_seamless_tube(
        "目标果母枝近端刚性段",
        [(tw_root, 0.018), (tw_mid, 0.013), (tw1, 0.0086)],
        coll, mats["wood"], segs=10
    )

    # Flexible breeze-swaying distal shoot hinged at tw1!
    twig_piv = make_empty("弹性挂果末梢风摆铰点", coll, tuple(tw1))
    tw2_loc = tw2_world - tw1
    sup_distal = build_seamless_tube(
        "目标果弹性末梢枝",
        [(Vector((0, 0, 0)), 0.0084), (tw2_loc * 0.52 + Vector((0, 0, 0.006)), 0.0056), (tw2_loc, 0.0034)],
        coll, mats["wood"], segs=10
    )
    sup_distal.parent = twig_piv

    # Woody obstacle branch on -X side (requiring +26 deg OctoMap bypass approach!)
    blk_branch = build_seamless_tube(
        "侧方遮挡木质斜枝",
        [(tw_mid, 0.012), (Vector((-0.64, 0.36, 0.76)), 0.0085), (Vector((-0.67, 0.10, 0.66)), 0.0042)],
        coll, mats["wood"], segs=10
    )
    obs_leaf_pts = [
        Vector((-0.67, 0.10, 0.66)) + Vector((rng.uniform(-0.05, -0.01), rng.uniform(-0.04, 0.05), rng.uniform(-0.03, 0.04)))
        for _ in range(8)
    ]
    obs_leaves = add_curved_leaf_batch("侧方遮挡枝叶片", obs_leaf_pts, coll, mats["leaves"], rng, (0.055, 0.085))

    # Two foreground occluding leaves parented to `twig_piv` so they sway with the branch AND blow open under Air-Jet!
    leaves = []
    for li, (dy, rz) in enumerate([(-0.024, 0.18), (0.026, -0.22)]):
        lpiv = make_empty(f"可吹开遮挡叶片铰点_{li+1}", coll,
                          tuple((target_pos + Vector((-0.035, dy, 0.095))) - tw1), parent=twig_piv)
        bm_l = bmesh.new()
        l_verts = [
            bm_l.verts.new((0.0, 0.0, 0.0)),
            bm_l.verts.new((0.012, -0.016, -0.018)),
            bm_l.verts.new((0.016, -0.018, -0.042)),
            bm_l.verts.new((0.008, 0.0, -0.062)),
            bm_l.verts.new((0.016, 0.018, -0.042)),
            bm_l.verts.new((0.012, 0.016, -0.018)),
            bm_l.verts.new((0.004, 0.0, -0.030)),
        ]
        for k in range(5):
            bm_l.faces.new([l_verts[6], l_verts[k + 1], l_verts[k + 2 if k < 4 else 1]])
        bm_l.faces.new([l_verts[0], l_verts[1], l_verts[6]])
        bm_l.faces.new([l_verts[0], l_verts[6], l_verts[5]])
        leaf_obj = new_mesh_obj(f"可吹开前景柑橘叶_{li+1}", bm_l, coll, mats["leaves"][1],
                                parent=lpiv, rot=(0.0, 0.15, rz), smooth=True)
        leaves.append((lpiv, leaf_obj))

    # Flexible green pedicel stem (parented to twig_piv; snaps cleanly at Frame 160 leaving realistic short upper stub!)
    stem_upper_stub = bm_taper("断蒂后残留枝端短柄", coll, tw2_loc, (target_pos + Vector((-0.018, 0.014, 0.056))) - tw1,
                               0.0024, 0.0020, mats["calyx_stem"], parent=twig_piv, segs=8)
    stem_lower = bm_taper("目标果离层果柄段", coll, (target_pos + Vector((-0.018, 0.014, 0.056))) - tw1,
                          (target_pos + Vector((0, 0, 0.021))) - tw1,
                          0.0020, 0.0017, mats["calyx_stem"], parent=twig_piv, segs=8)

    hero_fruit = make_realistic_orange("靶果1_全熟宫川蜜柑", coll, tuple(target_pos), 0.0255,
                                       mats["citrus_good"], mats["calyx_stem"], with_stem=True)

    # Secondary Canopy Fruits (>185 mm clear of gripper!) for CIELAB Ripeness Screening Demonstration:
    #   Fruit #C: Unripe Dark-Green Fruit (-0.485, 0.340, 0.755) -> SKIP!
    #   Fruit #2: Early-Ripening Mottled Turn-Color Mandarin (-0.655, 0.310, 0.765) -> QUEUED #2!
    fc_pos = Vector((-0.485, 0.340, 0.755))
    f2_pos = Vector((-0.655, 0.310, 0.765))
    twig_c = build_seamless_tube("未熟青果挂枝", [(tw1, 0.0068), (fc_pos + Vector((0.0, 0.03, 0.055)), 0.0028)], coll, mats["wood"], segs=8)
    bm_taper("未熟青果果柄", coll, fc_pos + Vector((0.0, 0.03, 0.055)), fc_pos + Vector((0, 0, 0.018)), 0.0020, 0.0016, mats["calyx_stem"], segs=8)
    fruit_c = make_realistic_orange("候选果C_未熟深青果_拒采", coll, tuple(fc_pos), 0.0205,
                                    mats["citrus_unripe"], mats["calyx_stem"], with_stem=False)

    twig_2 = build_seamless_tube("转色次摘果挂枝", [(tw_mid, 0.0080), (f2_pos + Vector((0.0, 0.04, 0.065)), 0.0032)], coll, mats["wood"], segs=8)
    bm_taper("转色次摘果果柄", coll, f2_pos + Vector((0.0, 0.04, 0.065)), f2_pos + Vector((0, 0, 0.022)), 0.0022, 0.0017, mats["calyx_stem"], segs=8)
    fruit_2 = make_realistic_orange("靶果2_早熟黄绿转色蜜柑_次摘", coll, tuple(f2_pos), 0.0248,
                                    mats["citrus_turncolor"], mats["calyx_stem"], with_stem=True)

    return {
        "target_pos": target_pos,
        "tw1": tw1,
        "tw2_world": tw2_world,
        "twig_piv": twig_piv,
        "hero_fruit": hero_fruit,
        "fruit_c": fruit_c,
        "fruit_2": fruit_2,
        "stem_lower": stem_lower,
        "leaves": leaves,
        "branch_meshes": [sup_prox, sup_distal, blk_branch, obs_leaves, twig_c, twig_2, fruit_c, fruit_2, stake_post, stake_back, stake_face],
    }


def build_rover_with_slam_and_wristcam(coll, cam_coll, mats):
    """Load CAD rover + 6-wheel coaxial suspension + Part-35 SLAM assembly + 6-DOF arm + Eye-in-Hand wrist camera."""
    rover_root = make_empty("V5_采摘主车基准", coll, (0, 0, 0), size=0.05)
    objects = load_robot(PICK_DIR / "mesh/assembly.json", coll, rover_root, skip=(1, 2))

    blue_ids = {185, 195, 197, 198, 199, 200}
    for idx, obj in objects.items():
        if obj.type != "MESH":
            continue
        nm = obj["STEP product"]
        if idx in blue_ids:
            m = mats["blue_benchmark"]
        elif idx == 162:
            m = mats["agri_green"]
        elif idx == 184:
            m = mats["safety_orange"]
        elif idx in (149, 153):
            m = mats["silicone_pad"]
        elif idx in (154, 157):
            m = mats["safety_orange"]
        elif any(k in nm for k in ("碳", "电机", "壳", "图传", "滑环")):
            m = mats["carbon"]
        elif idx in (3, 141):
            m = mats["alu_dark"]
        else:
            m = mats["alu_cnc"]
        material(obj, m)

    susp_coll = collection("01A_六轮同轴解耦悬架", coll)
    pal = palette()
    pal["Lb"] = mats["blue_benchmark"]
    pal["metal"] = mats["alu_cnc"]
    pal["mount"] = mats["alu_cnc"]
    pal["yaw"] = mats["alu_dark"]
    pal["stator"] = mats["carbon"]
    pal["rubber"] = mats["rubber_track"]
    for k in ("La", "Lc", "Ld", "Le", "Lf", "Lg", "Lh", "Li", "Lj", "Lk"):
        add_cycles_bevel(pal[k], 0.0007)
    assets = load_group_assets(pal)
    rigs = {side: make_side(side, rover_root, susp_coll, assets, pal, False) for side in ("near", "far")}

    c1, c2, c3, c4, c5, c6 = [Vector(c) for c in J6_CENTERS]
    j1 = pivot("J1_基座回转轴", c1, coll, rover_root)
    matrix_parent(objects[44], j1)
    j2 = pivot("J2_大臂双8009俯仰轴", c2 - c1, coll, j1)
    for idx in (59, 60, 61, 62, 63, 64, 65, 68, 79, 80, 81, 82, 83, 103, 104, 109):
        matrix_parent(objects[idx], j2)
    j3 = pivot("J3_肘部4340俯仰轴", c3 - c2, coll, j2)
    for idx in (66, 67, 69, 70, 71, 72, 73, 74, 84, 85, 86, 87, 88, 89, 90,
                91, 92, 93, 94, 95, 96, 97, 98, 99, 100, 101, 105, 163):
        matrix_parent(objects[idx], j3)
    j4 = pivot("J4_小臂4310滚转轴", c4 - c3, coll, j3)
    for idx in (106, 107, 111):
        matrix_parent(objects[idx], j4)
    j5 = pivot("J5_腕部5010俯仰轴", c5 - c4, coll, j4)
    for idx in (112, 113):
        matrix_parent(objects[idx], j5)
    j6 = pivot("J6_末端4005旋扭轴", c6 - c5, coll, j5)
    for idx in (114, 115, 140):
        matrix_parent(objects[idx], j6)

    grip_tcp = pivot("夹持果心TCP", Vector(PICK_ZERO) - c6, coll, j6, 0.012)
    high = pivot("夹爪上滑块", (0, 0, 0), coll, j6, 0.012)
    low = pivot("夹爪下滑块", (0, 0, 0), coll, j6, 0.012)
    for idx in (148, 149, 154, 156, 159):
        matrix_parent(objects[idx], high)
    for idx in (150, 153, 155, 157, 158):
        matrix_parent(objects[idx], low)
    gear = pivot("夹爪36齿圆柱齿轮轴", cad_point(38.22, 465.22, -62.97) - c6, coll, j6, 0.010)
    matrix_parent(objects[142], gear)

    outlet = cad_point(-60.75, -43.07, 557.72)
    gate = pivot("箱底旋转闸板舵机轴", outlet, coll, rover_root, 0.018)
    for idx in (183, 184):
        matrix_parent(objects[idx], gate)

    addons = build_rover_v3_addons(rover_root, j5, j6, coll, mats)

    # Mount Confirmed Realistic SLAM + Co-Located RGB/AprilTag Unit on Part 35 (-0.184, -0.109, 0.2717)!
    slam_unit, slam_meshes, slam_rays = build_realistic_slam_unit_v5(coll, rover_root, (-0.184, -0.109, 0.2717), mats)

    # Mount True 3D Eye-in-Hand Wrist RGB-D Optical Camera on J5 clear of vertical slider rail 140!
    wrist_cd = bpy.data.cameras.new("Cam_Wrist_EyeInHand")
    wrist_cd.lens = 21.0
    wrist_cd.clip_start = 0.010
    wrist_cd.clip_end = 25.0
    wrist_cam = bpy.data.objects.new("Cam_Wrist_EyeInHand", wrist_cd)
    cam_coll.objects.link(wrist_cam)
    wrist_cam.parent = j5
    wrist_loc = Vector((-0.046, -0.062, 0.044))  # Clear of center slider rail 140, unobstructed view into jaws & fruit!
    wrist_tgt = Vector((-0.132, -0.036, -0.018))
    wrist_cam.location = wrist_loc
    wrist_cam.rotation_euler = (wrist_tgt - wrist_loc).to_track_quat("-Z", "Y").to_euler()

    return {
        "root": rover_root,
        "objects": objects,
        "rigs": rigs,
        "joints": (j1, j2, j3, j4, j5, j6),
        "high": high,
        "low": low,
        "gear": gear,
        "gate": gate,
        "grip_tcp": grip_tcp,
        "addons": addons,
        "slam_unit": slam_unit,
        "slam_meshes": slam_meshes,
        "slam_rays": slam_rays,
        "wrist_cam": wrist_cam,
    }


def animate_closedloop_scene(rover, orchard, crawler, traj):
    """Apply exact 300-frame coupled closed-loop trajectory from NPZ."""
    root = rover["root"]
    rigs = rover["rigs"]
    steer_ax = Vector(STEER_AXIS).normalized()
    spins = {"near": {k: 0.0 for k in WHEELS_MM}, "far": {k: 0.0 for k in WHEELS_MM}}
    prev_centers = {"near": None, "far": None}

    frames = traj["frames"]
    rover_x = traj["rover_x"]
    rover_z = traj["rover_z"]
    rover_roll = traj["rover_roll"]
    rover_pitch = traj["rover_pitch"]
    susp_q = traj["susp_q"]
    q_traj = traj["q_traj"]
    fruit1_w = traj["fruit1_world"]
    fruit2_w = traj["fruit2_world"]
    fruitC_w = traj["fruitC_world"]
    branch_off = traj["branch_tip_off"]

    # 1. Rover 6-wheel coaxial terrain adaptation + Risley laser scan sweep (Frames 1..66)
    fan_piv, ray_objs = rover["slam_rays"]
    for i, f in enumerate(frames):
        fn = int(f)
        x = float(rover_x[i])
        pitch, aL, bL, bR, zL, zR = susp_q[i]
        frame_key(root, "location", fn, (x, 0.0, float(rover_z[i])))
        frame_key(root, "rotation_euler", fn, (float(rover_roll[i]), float(rover_pitch[i]), 0.0))

        for side, (a_s, b_s, z_s) in (("near", (aL, bL, zL)), ("far", (-aL, bR, zR))):
            links, _ = closure(float(a_s), float(b_s))
            ctrs = {k: turn(pos, float(pitch)) + np.array([x, float(z_s)]) for k, pos in wheel_centers(links).items()}
            controls, origins = rigs[side]
            for gname, (center, ang) in links.items():
                frame_key(controls[gname], "location", fn, (float(center[0]), origins[gname].y, float(center[1])))
                frame_key(controls[gname], "rotation_euler", fn, (0.0, -float(ang), 0.0))
            for sname in ("left", "right"):
                frame_key(controls[sname + "_yaw"], "rotation_axis_angle", fn, (shaft_angle(side), *steer_ax))
            for wname, pos in ctrs.items():
                if prev_centers[side] is not None:
                    d = pos - prev_centers[side][wname]
                    if abs(d[0]) > 1e-9:
                        spins[side][wname] += np.sign(d[0]) * float(np.linalg.norm(d)) / (WHEELS_MM[wname][-1] * 0.001)
                axle = (0.0, 1.0, 0.0) if wname == "middle" else AXLE_DIRECTIONS[side]
                frame_key(controls[wname + "_spin"], "rotation_axis_angle", fn, (spins[side][wname], *axle))
            prev_centers[side] = ctrs

        # Subtle Risley prism non-repetitive scan oscillation during Stage 1 & Stage 5
        frame_key(fan_piv, "rotation_euler", fn,
                  (0.06 * math.sin(fn * 0.55), 0.05 * math.cos(fn * 0.42), 0.14 * math.sin(fn * 0.31)))

    for ro in ray_objs:
        for fn, hide in ((1, False), (66, False), (67, True), (244, True), (245, False), (300, False)):
            frame_key(ro, "hide_render", fn, hide)
            frame_key(ro, "hide_viewport", fn, hide)

    # 2. 6-DOF Arm PBVS Joint Trajectory (every frame keyed for exact servo tracking!)
    for j_idx, j_obj in enumerate(rover["joints"]):
        j_obj.rotation_mode = "AXIS_ANGLE"
        ax = Vector(J6_AXES[j_idx]).normalized()
        for i, f in enumerate(frames):
            frame_key(j_obj, "rotation_axis_angle", int(f), (math.radians(float(q_traj[i, j_idx])), *ax))

    # 3. Three-Finger Silicone Jaw Stroke + Air-Jet Leaf Clearing Pulse (Frames 94..108)
    slide = Vector(RAIL_DIR)
    grip_keys = [(1, 0.022), (112, 0.030), (136, 0.030), (142, 0.0105),
                 (225, 0.0105), (231, 0.030), (248, 0.020), (300, 0.024)]
    for fn, st in grip_keys:
        frame_key(rover["high"], "location", fn, slide * st)
        frame_key(rover["low"], "location", fn, -slide * st)
    rover["gear"].rotation_mode = "AXIS_ANGLE"
    for fn, st in grip_keys:
        frame_key(rover["gear"], "rotation_axis_angle", fn, (-st / 0.018, *J6_AXES[5]))

    air_cone = rover["addons"]["air_cone"]
    for fn, hide in ((1, True), (93, True), (94, False), (108, False), (109, True), (300, True)):
        frame_key(air_cone, "hide_render", fn, hide)
        frame_key(air_cone, "hide_viewport", fn, hide)

    for li, (lpiv, _) in enumerate(orchard["leaves"]):
        sgn = -1 if li == 0 else 1
        for fn, ang in ((1, 0.0), (93, 0.0), (101, 1.24), (168, 1.18), (182, 0.0), (300, 0.0)):
            frame_key(lpiv, "rotation_euler", fn, (sgn * ang * 0.30, ang * 1.06, sgn * ang * 0.24))

    # 4. Dynamic Fruiting Twig Breeze Sway + Frame-160 Elastic Detachment Rebound + Fruit Trajectories!
    twig_piv = orchard["twig_piv"]
    lever_nom = orchard["target_pos"] - orchard["tw1"]  # ~ (0.040, -0.255, -0.145), length ~0.296 m
    L_lev = lever_nom.length
    u_nom = lever_nom.normalized()

    for fn, hide in ((1, False), (159, False), (160, True), (300, True)):
        frame_key(orchard["stem_lower"], "hide_render", fn, hide)
        frame_key(orchard["stem_lower"], "hide_viewport", fn, hide)

    for i, f in enumerate(frames):
        fn = int(f)
        off = Vector(branch_off[i])
        u_cur = (lever_nom + off).normalized()
        q_rot = u_nom.rotation_difference(u_cur)
        frame_key(twig_piv, "rotation_euler", fn, q_rot.to_euler())

        # Before detachment (fn <= 142), lock hero_fruit directly to the swaying twig tip so zero stem gap occurs;
        # during grasp/carry/drop (fn >= 143), follow exact TCP & cushioned bin roll!
        if fn <= 142:
            p_sway = orchard["tw1"] + (q_rot @ lever_nom)
            frame_key(orchard["hero_fruit"], "location", fn, tuple(p_sway))
        else:
            frame_key(orchard["hero_fruit"], "location", fn, tuple(fruit1_w[i]))

        # Subtle independent breeze micro-sway on secondary canopy fruits (#2 and #C)
        frame_key(orchard["fruit_2"], "location", fn, tuple(fruit2_w[i]))
        frame_key(orchard["fruit_c"], "location", fn, tuple(fruitC_w[i]))

    # 5. Companion Tracked Grading & Dual-Crate Packing Robot approaching smoothly in Stage 4-5!
    c_root = crawler["root"]
    for i, f in enumerate(frames):
        fn = int(f)
        if fn < 175:
            cx = 2.15
        elif fn <= 278:
            u = (fn - 175) / 103.0
            u_s = u * u * (3.0 - 2.0 * u)
            cx = 2.15 - 1.07 * u_s  # Stops cleanly at cx = 1.08 m (tongue at 0.50 m -> >100 mm clear of rover!)
        else:
            cx = 1.08
        cz = 0.5 * (float(track_profile_v5(cx, BUMPS_L)) + float(track_profile_v5(cx, BUMPS_R)))
        cpitch = math.atan2(float(track_profile_v5(cx - 0.28, BUMPS_L) - track_profile_v5(cx + 0.28, BUMPS_L)), 0.56)
        frame_key(c_root, "location", fn, (cx, 0.0, cz))
        frame_key(c_root, "rotation_euler", fn, (0.0, -cpitch, 0.0))
        frame_key(crawler["brush"], "rotation_euler", fn, (0.0, -fn * 0.20, 0.0))


def audit_zero_collisions_v5(scene, rover, orchard, crawler):
    """Strict BVHTree 3D triangle-mesh intersection check across all motion stages (including Part-35 SLAM!)."""
    print("=== RUNNING V5 BVHTREE ZERO-INTERFERENCE AUDIT (ARM + PART-35 SLAM + ORCHARD + CRAWLER) ===")
    arm_moving_ids = [59, 60, 66, 67, 106, 107, 111, 112, 113, 114, 115, 140, 142, 148, 149, 150, 153, 154, 155, 156, 157]
    arm_moving_meshes = [rover["objects"][i] for i in arm_moving_ids if i in rover["objects"]]
    arm_distal_ids = [112, 113, 114, 115, 142, 148, 149, 150, 153, 154, 155, 156, 157]
    arm_distal_meshes = [rover["objects"][i] for i in arm_distal_ids if i in rover["objects"]]

    slam_meshes = rover["slam_meshes"]
    rover_static = [rover["objects"][i] for i in (3, 162, 166, 170, 176, 179, 180) if i in rover["objects"]]
    orchard_obs = orchard["branch_meshes"] + [lf for _, lf in orchard["leaves"]]
    crawler_meshes = [o for o in collect_meshes(crawler["root"]) if "柑橘" not in o.name and "_果_" not in o.name]
    rover_rear = [rover["objects"][i] for i in (3, 162, 182, 184) if i in rover["objects"]]

    hits = []
    check_frames = [1, 42, 68, 92, 100, 118, 142, 152, 160, 174, 194, 212, 228, 260, 284, 300]
    for fn in check_frames:
        scene.frame_set(fn)
        bpy.context.view_layer.update()

        bvh_arm_all = [(o.name, bvh_world(o)) for o in arm_moving_meshes]
        bvh_arm_dist = [(o.name, bvh_world(o)) for o in arm_distal_meshes]
        bvh_slam = [(o.name, bvh_world(o)) for o in slam_meshes]
        bvh_rstat = [(o.name, bvh_world(o)) for o in rover_static]
        bvh_orch = [(o.name, bvh_world(o)) for o in orchard_obs]

        # 1. Moving Arm vs Part-35 SLAM Module & Open Halo!
        for na, ea in bvh_arm_all:
            for nb, eb in bvh_slam:
                if pair_overlaps(ea, eb):
                    hits.append((fn, "ARM_VS_SLAM", na, nb))

        # 2. Distal Arm/Gripper vs Rover Chassis/Bin & Orchard Branches/Secondary Fruits/AprilTag!
        for na, ea in bvh_arm_dist:
            for nb, eb in bvh_rstat + bvh_orch:
                if pair_overlaps(ea, eb):
                    hits.append((fn, "GRIPPER_VS_ENV", na, nb))

        # 3. Rover Rear vs Approaching Companion Crawler!
        if fn >= 175:
            bvh_rr = [(o.name, bvh_world(o)) for o in rover_rear]
            bvh_cr = [(o.name, bvh_world(o)) for o in crawler_meshes]
            for na, ea in bvh_rr:
                for nb, eb in bvh_cr:
                    if pair_overlaps(ea, eb):
                        hits.append((fn, "ROVER_VS_CRAWLER", na, nb))

    print(f"=== V5 BVHTREE AUDIT RESULT: {len(hits)} INTERFERENCES ACROSS {len(check_frames)} CRITICAL PHASES ===")
    return hits


def build_keyframe_and_director_cameras(cam_coll):
    """6 Photorealistic Cycles Still Cameras + 4 Smooth Cinema Director Video Cameras."""
    kf_cams = {
        "kf_01_slam_rut_and_apriltag_scan": (
            add_cam("KF01_SLAM越障与行首扫码核验", cam_coll, (-1.45, -1.18, 0.88), (-0.18, 0.14, 0.42), lens=34),
            42,
        ),
        "kf_02_canopy_cielab_screening": (
            add_cam("KF02_气幕吹叶与三果成熟度甄别", cam_coll, (-0.98, -0.44, 0.82), (-0.54, 0.24, 0.71), lens=45),
            98,
        ),
        "kf_03_pbvs_wind_tracking_grasp": (
            add_cam("KF03_腕部视觉伺服追随风摆合爪", cam_coll, (-0.86, -0.36, 0.76), (-0.54, 0.16, 0.67), lens=54),
            142,
        ),
        "kf_04_bend_twist_branch_rebound": (
            add_cam("KF04_旋扭断蒂与果枝弹性回弹特写", cam_coll, (-0.88, -0.38, 0.77), (-0.54, 0.17, 0.68), lens=54),
            161,
        ),
        "kf_05_high_arch_slam_clearance": (
            add_cam("KF05_高拱无干涉越过SLAM模组回摆", cam_coll, (-0.82, -0.96, 0.72), (-0.05, -0.10, 0.46), lens=38),
            190,
        ),
        "kf_06_crawler_dock_and_fruit2_preaim": (
            add_cam("KF06_履带车协同扫码与转色次果预瞄", cam_coll, (-0.95, -1.68, 1.04), (0.24, 0.08, 0.42), lens=32),
            284,
        ),
    }

    # 4 Cinema Director Cameras with subtle dolly motion for the 300-frame 1080p main video!
    v1 = add_cam("VCam1_SLAM越障扫码进场", cam_coll, (-1.42, -1.24, 0.90), (-0.12, 0.12, 0.42), lens=33)
    v2 = add_cam("VCam2_吹叶球拟合与视觉伺服切柄", cam_coll, (-0.94, -0.42, 0.80), (-0.53, 0.19, 0.68), lens=44)
    v3 = add_cam("VCam3_高拱避让SLAM与柔顺入筐", cam_coll, (-0.68, -1.08, 0.78), (0.04, -0.04, 0.44), lens=36)
    v4 = add_cam("VCam4_双车协同核验与次果连续预瞄", cam_coll, (-0.92, -1.62, 1.02), (0.22, 0.08, 0.42), lens=32)

    director = [(1, "S1_SLAM越障扫码", v1), (70, "S2_S3_吹叶与视觉伺服切柄", v2),
                (170, "S4_高拱避让SLAM入筐", v3), (242, "S5_双车核验次果预瞄", v4)]
    return kf_cams, director


def main():
    mode = sys.argv[sys.argv.index("--") + 1] if "--" in sys.argv else "build_and_stills"

    if mode in ("build_and_stills", "fix_kf04_and_anim"):
        bpy.ops.wm.read_factory_settings(use_empty=True)
        scene = bpy.context.scene
        scene.name = "月球车3D_SLAM扫码与双级视觉伺服写实摘果仿真"
        scene.frame_start = 1
        scene.frame_end = LAST_FRAME
        scene.render.fps = FPS

        tex_dir = V3_DIR / "textures_v3"
        mats = build_v3_materials(tex_dir)
        row_tag_p = generate_row03_apriltag_plaque(tex_dir)
        mats["row03_tag"] = make_image_mat("V5_ROW03工位AprilTag牌", row_tag_p, roughness=0.26, coat=0.35)
        mats["citrus_turncolor"] = make_mottled_turncolor_peel_mat()
        mats["citrus_unripe"] = make_unripe_green_peel_mat()

        c_orch = collection("01_高写实微风柑橘园与碎石农地")
        c_rov = collection("02_采摘主车与35号碳翼SLAM模组")
        c_crw = collection("03_履带分级装箱协同转运车")
        c_cam = collection("04_电影灯光与多维机位")

        orchard = build_orchard_v5(c_orch, mats)
        rover = build_rover_with_slam_and_wristcam(c_rov, c_cam, mats)
        crawler = build_crawler_packing_robot_v3(c_crw, mats)

        traj = np.load(SIM_DIR / "closedloop_slam_pbvs_trajectory.npz")
        animate_closedloop_scene(rover, orchard, crawler, traj)

        hits = audit_zero_collisions_v5(scene, rover, orchard, crawler)
        if hits:
            raise RuntimeError(f"V5 BVHTree Collision Audit Failed ({len(hits)} hits)! First: {hits[0]}")

        setup_lighting_v3(scene, c_cam, samples=38)
        kf_cams, director = build_keyframe_and_director_cameras(c_cam)

        scene.render.resolution_x = 1920
        scene.render.resolution_y = 1080
        scene.render.resolution_percentage = 100
        scene.render.image_settings.file_format = "PNG"

        keys_to_render = list(kf_cams.keys()) if mode == "build_and_stills" else ["kf_04_bend_twist_branch_rebound"]
        for key in keys_to_render:
            cam_obj, fn = kf_cams[key]
            scene.frame_set(fn)
            scene.camera = cam_obj
            out_p = KF_DIR / f"{key}.png"
            scene.render.filepath = str(out_p)
            bpy.ops.render.render(write_still=True)
            print("Rendered Cycles 1080p Keyframe:", out_p)

        scene.timeline_markers.clear()
        for fn, mname, cm in director:
            mk = scene.timeline_markers.new(mname, frame=fn)
            mk.camera = cm
        scene.camera = director[0][2]

        bpy.ops.wm.save_as_mainfile(filepath=str(BLEND_PATH), compress=True)
        b1 = Path(str(BLEND_PATH) + "1")
        if b1.exists():
            b1.unlink()
        print("SAVED COMPRESSED V5 BLEND:", BLEND_PATH)

    if mode in ("render_anim_passes", "fix_kf04_and_anim"):
        if mode == "render_anim_passes":
            bpy.ops.wm.open_mainfile(filepath=str(BLEND_PATH))
        scene = bpy.context.scene
        engines = [i.identifier for i in scene.render.bl_rna.properties["engine"].enum_items]
        scene.render.engine = "BLENDER_EEVEE_NEXT" if "BLENDER_EEVEE_NEXT" in engines else "BLENDER_EEVEE"
        if hasattr(scene, "eevee"):
            if hasattr(scene.eevee, "taa_render_samples"):
                scene.eevee.taa_render_samples = 28
            if hasattr(scene.eevee, "use_raytracing"):
                scene.eevee.use_raytracing = True

        scene.render.image_settings.file_format = "FFMPEG"
        scene.render.ffmpeg.format = "MPEG4"
        scene.render.ffmpeg.codec = "H264"
        scene.render.ffmpeg.constant_rate_factor = "HIGH"
        scene.render.ffmpeg.ffmpeg_preset = "GOOD"
        scene.render.ffmpeg.audio_codec = "NONE"

        # Pass 1: Full-HD 1920x1080 Main Cinema Director Animation (300 frames @ 24 fps)
        scene.render.resolution_x = 1920
        scene.render.resolution_y = 1080
        scene.render.resolution_percentage = 100
        main_mp4 = CACHE_DIR / "raw_main_1080p.mp4"
        scene.render.filepath = str(main_mp4)
        bpy.ops.render.render(animation=True)
        print("Rendered Main 1080p Pass:", main_mp4)

        # Pass 2: Live 3D Eye-in-Hand Wrist RGB-D Feed (640x360, 300 frames locked to Cam_Wrist_EyeInHand!)
        scene.timeline_markers.clear()
        scene.camera = bpy.data.objects["Cam_Wrist_EyeInHand"]
        scene.render.resolution_x = 640
        scene.render.resolution_y = 360
        wrist_mp4 = CACHE_DIR / "raw_wrist_pip.mp4"
        scene.render.filepath = str(wrist_mp4)
        bpy.ops.render.render(animation=True)
        print("Rendered Eye-in-Hand Wrist PiP Pass:", wrist_mp4)


    elif mode == "render_wrist_pip_only":
        bpy.ops.wm.open_mainfile(filepath=str(BLEND_PATH))
        scene = bpy.context.scene
        wcam = bpy.data.objects["Cam_Wrist_EyeInHand"]
        wloc = Vector((-0.046, -0.062, 0.044))
        wtgt = Vector((-0.132, -0.036, -0.018))
        wcam.location = wloc
        wcam.rotation_euler = (wtgt - wloc).to_track_quat("-Z", "Y").to_euler()
        bpy.ops.wm.save_as_mainfile(filepath=str(BLEND_PATH), compress=True)
        b1 = Path(str(BLEND_PATH) + "1")
        if b1.exists():
            b1.unlink()

        engines = [i.identifier for i in scene.render.bl_rna.properties["engine"].enum_items]
        scene.render.engine = "BLENDER_EEVEE_NEXT" if "BLENDER_EEVEE_NEXT" in engines else "BLENDER_EEVEE"
        if hasattr(scene, "eevee"):
            if hasattr(scene.eevee, "taa_render_samples"):
                scene.eevee.taa_render_samples = 24
            if hasattr(scene.eevee, "use_raytracing"):
                scene.eevee.use_raytracing = True
        scene.timeline_markers.clear()
        scene.camera = wcam
        scene.render.resolution_x = 640
        scene.render.resolution_y = 360
        scene.render.resolution_percentage = 100
        scene.render.image_settings.file_format = "FFMPEG"
        scene.render.ffmpeg.format = "MPEG4"
        scene.render.ffmpeg.codec = "H264"
        scene.render.ffmpeg.constant_rate_factor = "HIGH"
        scene.render.ffmpeg.ffmpeg_preset = "GOOD"
        scene.render.ffmpeg.audio_codec = "NONE"
        wrist_mp4 = CACHE_DIR / "raw_wrist_pip.mp4"
        scene.render.filepath = str(wrist_mp4)
        bpy.ops.render.render(animation=True)
        print("Re-rendered Unobstructed Eye-in-Hand Wrist PiP Pass:", wrist_mp4)


if __name__ == "__main__":
    main()
