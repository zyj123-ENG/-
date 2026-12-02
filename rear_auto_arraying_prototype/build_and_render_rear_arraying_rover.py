"""
Blender 4.5 Full-Rover Mechanical Prototype & Working-Principle Animation (V6 Integrated L3+M2 Design):
  - Front-Shifted (-48 mm to X=-185.7 mm) Two-Stage Synchronous Telescopic Lift Tower (+450 mm stroke)
  - Side Flip-Down Electric Micro-Outriggers (+95 mm/side when parked, folded flush when driving)
  - Unaltered 6-DOF CAD Arm reaching Z = 1.42 m High-Canopy Mandarin #20 & Z = 1.29 m Mandarin #21
  - Shoulder-Mounted EVA Catching Funnel + 16-Ring Dynamic Stretching Corrugated Translucent Silicone Chute
  - Rear Transparent 3-Layer x (4-Lane x 5-Seat = 20-Pocket) Gravity Self-Queueing Auto-Arraying Magazine:
      * 1-DOF Servo 4-Lane Swing Diverter Nozzle
      * 6.0-deg Cushioned Lanes with 20 White Silicone Cup Rings per Tray (60 Mandarins Total!)
      * Vertical T8 Lead-Screw + 4-Shaft Step-Elevator (+68 mm upward layer indexing live in animation!)
      * Hinged Rear Quick-Swap Polycarbonate Door + Minimalist 180 mm Flat Roller Shuttle AGV!

Outputs:
  - 5 Full-HD (1920x1080) Cycles OptiX Ray-Traced Cutaway/Overview Stills
  - 288-frame (12.0s @ 24fps) 1920x1080 EEVEE-Next Raytraced Animation
  - Compressed .blend in `zyj3/blender_v4/`.
"""

from __future__ import annotations
import math
import random
import sys
from pathlib import Path

import bpy
import bmesh
import numpy as np
from mathutils import Euler, Matrix, Vector
from scipy.optimize import least_squares

REPO = Path(r"C:\Users\Abandon\Desktop\ai factory\zyj3\zyj_repo")
OUT_DIR = REPO / "rear_auto_arraying_prototype"
STILL_DIR = OUT_DIR / "renders"
STILL_DIR.mkdir(parents=True, exist_ok=True)

BLEND_DIR = Path(r"C:\Users\Abandon\Desktop\ai factory\zyj3\blender_v4")
CACHE_DIR = BLEND_DIR / "anim_cache"
CACHE_DIR.mkdir(parents=True, exist_ok=True)
BLEND_PATH = BLEND_DIR / "04_整车前移二级抬升与后方三层自排定格果匣原理样机.blend"

V3_DIR = REPO / "v3_system_upgrade/blender_v3"
PICK_DIR = REPO / "process/blender/citrus_pick_blender"
ROUGH_DIR = REPO / "process/blender/citrus_chassis_rough"
SLAM_DIR = REPO / "slam_vision_picking_sim"
sys.path[:0] = [str(SLAM_DIR), str(V3_DIR), str(PICK_DIR), str(ROUGH_DIR)]

from scene_common import cad_point, collection, frame_key, load_robot, material, matrix_parent, pivot
from make_rough_blender import load_group_assets, make_side, palette, shaft_angle
from rough_kinematics import AXLE_DIRECTIONS, STEER_AXIS, WHEELS_MM, closure, turn, wheel_centers
from subsystems_v3 import (
    add_cycles_bevel, bm_box, bm_cyl, bm_taper, build_v3_materials,
    make_emissive_or_alpha, make_empty, make_realistic_orange, new_mesh_obj, pbr_metal_or_coat,
)
from build_and_render_v3 import (
    J6_AXES, J6_CENTERS, PICK_ZERO, RAIL_DIR, TOOL_OUT_ZERO, add_cam,
    add_curved_leaf_batch, build_botanical_tree, build_seamless_tube, fk6, rot_mat, setup_lighting_v3,
)
from build_and_render_slam_picking import (
    BUMPS_L, BUMPS_R, build_realistic_slam_unit_v5, ground_height_v5,
    make_mottled_turncolor_peel_mat, track_profile_v5,
)

FPS = 24
LAST_FRAME = 288
Q6_MIN = np.array([-135., -86.,   2., -135., -100., -240.])
Q6_MAX = np.array([ 165.,  35.,  90.,  135.,   95.,  240.])

LANE_YS = [-0.096, -0.032, 0.032, 0.096]
SEAT_XS = [0.146, 0.194, 0.242, 0.290, 0.338]
SLOPE_RAD = math.radians(6.0)
Z_TRAY_L1 = 0.478   # Top tray front mouth baseline Z (m)
DZ_LAYER = 0.068    # Vertical step pitch between layers (m)


def smootherstep(u: float) -> float:
    u = max(0.0, min(1.0, float(u)))
    return u * u * u * (u * (u * 6.0 - 15.0) + 10.0)


def ease(u: float) -> float:
    u = max(0.0, min(1.0, float(u)))
    return u * u * (3.0 - 2.0 * u)


def solve_ik6_v6(target_xyz: np.ndarray, desired_dir: np.ndarray, seed: np.ndarray, j6_deg: float = 0.0) -> np.ndarray:
    desired_dir = np.asarray(desired_dir, dtype=float)
    desired_dir /= np.linalg.norm(desired_dir)

    def res(q5):
        p, d, _ = fk6(np.r_[q5, j6_deg])
        return np.r_[(p - target_xyz) * 320.0, (d - desired_dir) * 3.2, (q5 - seed[:5]) * 0.035]

    fit = least_squares(res, np.clip(seed[:5], Q6_MIN[:5], Q6_MAX[:5]),
                        bounds=(Q6_MIN[:5], Q6_MAX[:5]), max_nfev=180)
    return np.r_[fit.x, j6_deg]


def seat_local_z(x_m: float, z_mouth_m: float) -> float:
    """Exact orange center Z on a 6-deg rearward-sloping tray whose front mouth (X=0.122m) is at z_mouth_m."""
    return z_mouth_m - (x_m - 0.122) * math.tan(SLOPE_RAD) + 0.018


def trim_old_bin_uprights_on_chassis(chassis_obj):
    """Trim the two rear vertical brackets (X > +55mm, Z > 299mm) that held old bulk bin 162."""
    mw = chassis_obj.matrix_basis.copy()
    mw_inv = mw.inverted()
    bm = bmesh.new()
    bm.from_mesh(chassis_obj.data)
    for v in list(bm.verts):
        pw = mw @ v.co
        if pw.x > 0.055 and pw.z > 0.2985:
            pw.z = 0.2980
            v.co = mw_inv @ pw
    bm.to_mesh(chassis_obj.data)
    bm.free()
    chassis_obj.data.update()


def build_tall_orchard_v6(coll, mats):
    """Build Suzhou DB3205 standard orchard (tree height ~1.85m) with High Fruit #20 (Z=1.42m) & Mid Fruit #21 (Z=1.29m)."""
    rng = random.Random(202606)
    nx, ny = 140, 100
    xs = np.linspace(-3.0, 4.0, nx)
    ys = np.linspace(-2.8, 3.0, ny)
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
            mat_idx.append(0 if (0.10 < abs(ymid) < 0.42 and xs[i] < 2.2) else 1)

    gmesh = bpy.data.meshes.new("V6_农地车辙与草皮")
    gmesh.from_pydata(verts, [], faces)
    gmesh.materials.append(mats["soil"])
    gmesh.materials.append(mats["grass"])
    gmesh.polygons.foreach_set("material_index", mat_idx)
    for p in gmesh.polygons:
        p.use_smooth = True
    gmesh.update()
    coll.objects.link(bpy.data.objects.new("V6_农地车辙与草皮", gmesh))

    g_verts, g_faces = [], []
    for _ in range(360):
        gx = rng.uniform(-2.4, 3.0)
        gy = rng.choice([rng.uniform(0.52, 2.1), rng.uniform(-2.4, -0.62)])
        gz = float(ground_height_v5(gx, gy))
        for _ in range(4):
            dx, dy = rng.uniform(-0.02, 0.02), rng.uniform(-0.02, 0.02)
            gh = rng.uniform(0.028, 0.072)
            idx0 = len(g_verts)
            g_verts.extend([(gx + dx - 0.004, gy + dy, gz), (gx + dx + 0.004, gy + dy, gz),
                            (gx + dx + rng.uniform(-0.012, 0.012), gy + dy + 0.008, gz + gh)])
            g_faces.append((idx0, idx0 + 1, idx0 + 2))
    gm = bpy.data.meshes.new("V6_草丛")
    gm.from_pydata(g_verts, [], g_faces)
    gm.materials.append(mats["grass"])
    coll.objects.link(bpy.data.objects.new("V6_草丛", gm))

    hero_fork = None
    for idx, tx in enumerate((-1.68, -0.58, 0.56, 1.68)):
        fk = build_botanical_tree(f"标准开心形蜜柑树_{idx+1}", (tx, 1.12), 1.18, coll, mats, rng, clear_corridor=(idx == 1))
        if idx == 1:
            hero_fork = fk
    for idx, tx in enumerate((-1.15, 0.15, 1.45)):
        build_botanical_tree(f"背景蜜柑树_{idx+1}", (tx, 2.30), 1.22, coll, mats, rng)

    f20_pos = Vector((-0.545, 0.235, 1.415))
    f21_pos = Vector((-0.615, 0.255, 1.285))
    root_fk = hero_fork if hero_fork is not None else Vector((-0.58, 1.08, 0.78))

    bough_hi = Vector((-0.57, 0.62, 1.54))
    tip20 = f20_pos + Vector((-0.025, 0.035, 0.075))
    build_seamless_tube("高冠结果母枝_1", [(root_fk, 0.019), (bough_hi, 0.012), (tip20, 0.0038)], coll, mats["wood"], segs=10)
    stem20 = bm_taper("高冠果20果柄", coll, tip20, f20_pos + Vector((0, 0, 0.022)), 0.0022, 0.0017, mats["calyx_stem"], segs=8)
    fruit20 = make_realistic_orange("动态柑橘_20_补齐L1满托", coll, tuple(f20_pos), 0.0235, mats["citrus_good"], mats["calyx_stem"], with_stem=True)

    bough_mid = Vector((-0.63, 0.60, 1.40))
    tip21 = f21_pos + Vector((-0.025, 0.035, 0.072))
    build_seamless_tube("中高冠结果母枝_2", [(root_fk, 0.017), (bough_mid, 0.011), (tip21, 0.0036)], coll, mats["wood"], segs=10)
    stem21 = bm_taper("中高冠果21果柄", coll, tip21, f21_pos + Vector((0, 0, 0.022)), 0.0022, 0.0017, mats["calyx_stem"], segs=8)
    fruit21 = make_realistic_orange("动态柑橘_21_换层首入L2", coll, tuple(f21_pos), 0.0235, mats["citrus_turncolor"], mats["calyx_stem"], with_stem=True)

    upper_leaves = [
        tip20 + Vector((rng.uniform(-0.08, 0.08), rng.uniform(0.05, 0.16), rng.uniform(0.01, 0.09)))
        for _ in range(18)
    ] + [
        tip21 + Vector((rng.uniform(-0.08, 0.08), rng.uniform(0.05, 0.16), rng.uniform(0.01, 0.09)))
        for _ in range(16)
    ]
    add_curved_leaf_batch("高层果枝伴生叶片", upper_leaves, coll, mats["leaves"], rng, (0.065, 0.098))

    return {
        "f20_pos": f20_pos,
        "f21_pos": f21_pos,
        "fruit20": fruit20,
        "fruit21": fruit21,
        "stem20": stem20,
        "stem21": stem21,
    }


def build_two_stage_telescopic_tower(coll, rover_root, mats):
    """Build the Two-Stage Synchronous Telescopic Lift Tower (shifted to X = -0.048 m right after CAD matrix_parent!)."""
    tower_root = make_empty("V6_前移48mm_二级同步套筒升降塔", coll, (0.0, 0.0, 0.0), parent=rover_root)
    cx = -0.138

    bm_box("升降塔_底部加强法兰板", coll, (cx, 0.0, 0.302), (0.118, 0.128, 0.008), mats["alu_dark"], parent=tower_root, bevel=0.002)
    for sx in (-0.050, 0.050):
        for sy in (-0.054, 0.054):
            bm_box("外固定井道立柱", coll, (cx + sx, sy, 0.415), (0.016, 0.016, 0.220), mats["alu_dark"], parent=tower_root, bevel=0.0015)
    for sy in (-0.054, 0.054):
        bm_box("外井道顶部联梁", coll, (cx, sy, 0.522), (0.116, 0.018, 0.014), mats["safety_orange"], parent=tower_root, bevel=0.0015)
        bm_box("一级MGN15H直线导轨", coll, (cx, sy * 0.86, 0.415), (0.012, 0.008, 0.216), mats["alu_steel"], parent=tower_root, bevel=0.0005)

    bm_box("升降驱动NEMA17抱闸电机", coll, (cx + 0.032, 0.0, 0.326), (0.042, 0.042, 0.048), mats["carbon"], parent=tower_root, bevel=0.002)
    lead_screw = bm_cyl("一级T10自锁梯形丝杠", coll, (cx + 0.032, 0.0, 0.440), 0.0055, 0.215, mats["alu_steel"], parent=tower_root, segs=18)

    stage1 = make_empty("升降塔_一级中套筒", coll, (0.0, 0.0, 0.0), parent=tower_root)
    for sx in (-0.038, 0.038):
        for sy in (-0.042, 0.042):
            bm_box("一级滑筒立柱", coll, (cx + sx, sy, 0.422), (0.014, 0.014, 0.232), mats["alu_cnc"], parent=stage1, bevel=0.0015)
    for sy in (-0.042, 0.042):
        bm_box("一级滑筒顶梁", coll, (cx, sy, 0.536), (0.090, 0.016, 0.014), mats["alu_cnc"], parent=stage1, bevel=0.0015)
        bm_cyl("倍速同步带惰轮", coll, (cx - 0.038, sy, 0.546), 0.013, 0.010, mats["copper"], parent=stage1, axis="Y", segs=20)
        bm_box("二级内导轨", coll, (cx - 0.018, sy * 0.85, 0.425), (0.010, 0.007, 0.228), mats["alu_steel"], parent=stage1, bevel=0.0005)

    stage2 = make_empty("升降塔_二级倍速顶平台", coll, (0.0, 0.0, 0.0), parent=tower_root)
    bm_box("二级内芯立柱筒", coll, (cx - 0.005, 0.0, 0.398), (0.062, 0.064, 0.190), mats["blue_benchmark"], parent=stage2, bevel=0.002)
    bm_box("机械臂随动承重碳板", coll, (cx + 0.025, 0.0, 0.298), (0.185, 0.132, 0.008), mats["carbon"], parent=stage2, bevel=0.002)

    funnel = make_empty("随动胸前EVA缓冲接果斗", coll, (-0.035, 0.182, 0.485), parent=stage2)
    bm_box("接果斗碳纤悬臂支座", coll, (-0.035, -0.065, -0.018), (0.055, 0.095, 0.008), mats["carbon"], parent=funnel, bevel=0.0015)
    bm_f = bmesh.new()
    bmesh.ops.create_cone(bm_f, cap_ends=False, segments=28, radius1=0.036, radius2=0.064, depth=0.072)
    new_mesh_obj("EVA高回弹喇叭接果口", bm_f, coll, mats["eva_pad"], parent=funnel, loc=(0, 0, 0.018), smooth=True)
    bm_cyl("接果口防撞硅胶软圈", coll, (0, 0, 0.054), 0.065, 0.007, mats["silicone_pad"], parent=funnel, segs=28)

    return {
        "root": tower_root,
        "lead_screw": lead_screw,
        "stage1": stage1,
        "stage2": stage2,
        "funnel": funnel,
    }


def build_side_micro_outriggers(coll, rover_root, mats):
    outriggers = []
    for sy, nm in ((-1, "左侧"), (1, "右侧")):
        bm_box(f"{nm}微驻锄舵机座", coll, (-0.095, sy * 0.154, 0.168), (0.044, 0.026, 0.034),
               mats["alu_dark"], parent=rover_root, bevel=0.0015)
        piv = make_empty(f"{nm}翻转微驻锄铰轴", coll, (-0.095, sy * 0.164, 0.164), parent=rover_root)
        bm_taper(f"{nm}微驻锄铝合金支腿", coll, (0, 0, 0), (0, sy * 0.092, -0.148),
                 0.009, 0.007, mats["alu_cnc"], parent=piv, segs=12)
        bm_cyl(f"{nm}微驻锄橡胶抓地垫", coll, (0, sy * 0.095, -0.152), 0.024, 0.010,
               mats["safety_orange"], parent=piv, segs=20)
        outriggers.append((sy, piv))
    return outriggers


def build_corrugated_bellows_chute(coll, rover_root, mats, n_rings: int = 16):
    mat_tpu = make_emissive_or_alpha("V6_食品级半透明波纹硅胶管", (0.96, 0.62, 0.18), alpha=0.28, emit_strength=0.12, rough=0.22)
    rings = []
    for k in range(n_rings):
        r_out = 0.035 if k % 2 == 0 else 0.030
        ring = bm_cyl(f"伸缩波纹溜果管节_{k:02d}", coll, (0, 0, 0), r_out, 0.026, mat_tpu, parent=rover_root, segs=22)
        rings.append(ring)
    return rings


def build_single_honeycomb_tray(name, coll, parent, z_mouth_m: float, tray_mat, mats, *, preload_19: bool = False):
    """Build one 4-lane x 5-seat (20-pocket) 6-deg tilted gravity self-queueing tray + optional 19 pre-loaded oranges."""
    x_f, x_r = 0.122, 0.366
    xc = 0.5 * (x_f + x_r)
    zc = z_mouth_m - (xc - x_f) * math.tan(SLOPE_RAD)
    tray_piv = make_empty(name, coll, (xc, 0.0, zc), parent=parent)
    tray_piv.rotation_euler = (0.0, SLOPE_RAD, 0.0)  # +SLOPE_RAD around +Y tilts +X downward by 6.0 deg!

    Lx, Wy = x_r - x_f, 0.260
    # Ventilated floor + 5 smooth lane divider ribs + rear cushioned stop bar (open front mouth for fruit entry!)
    bm_box(f"{name}_托盘底板", coll, (0, 0, -0.004), (Lx, Wy, 0.005), tray_mat, parent=tray_piv, bevel=0.001)
    bm_box(f"{name}_后侧缓冲挡坎", coll, (Lx / 2 - 0.005, 0, 0.011), (0.009, Wy, 0.026), mats["eva_pad"], parent=tray_piv, bevel=0.0015)
    for dy_rib in (-0.128, -0.064, 0.0, 0.064, 0.128):
        bm_box(f"{name}_分道导流隔筋", coll, (0, dy_rib, 0.008), (Lx, 0.005, 0.020), tray_mat, parent=tray_piv, bevel=0.001)

    # 4 x 5 = 20 soft white silicone dimple cup rings!
    for li, ly in enumerate(LANE_YS):
        for si, sx in enumerate(SEAT_XS):
            dx_loc = sx - xc
            bm_cyl(f"{name}_硅胶定格软圈_{li}_{si}", coll, (dx_loc, ly, 0.001), 0.0205, 0.004,
                   mats["silicone_pad"], parent=tray_piv, segs=18)
            # Pre-load 19 oranges on Top Tray L1 (all except Lane 3 index=3, Seat 0 index=0 at front X=0.146, Y=+0.096!)
            if preload_19 and not (li == 3 and si == 0):
                make_realistic_orange(
                    f"{name}_已排定格果_{li}_{si}", coll, (dx_loc, ly, 0.022), 0.0228,
                    mats["citrus_good"], mats["calyx_stem"], parent=tray_piv, with_stem=True
                )
    return tray_piv


def build_rear_auto_arraying_magazine(coll, rover_root, mats):
    """Build the Transparent 3-Layer x 20-Pocket Gravity Self-Queueing Magazine (`X=+0.032..+0.388m`, `Z=0.298..0.636m`)."""
    mag = make_empty("V6_后方三层四道重力自排定格果匣总成", coll, (0.0, 0.0, 0.0), parent=rover_root)
    mat_clear_pc = make_emissive_or_alpha("V6_高透防刮聚碳酸酯视窗", (0.82, 0.93, 0.98), alpha=0.12, rough=0.05)
    mat_tray_1 = pbr_metal_or_coat("V6_果托翠绿PP", (0.06, 0.36, 0.18), roughness=0.38, bevel_r=0.0008)
    mat_tray_2 = pbr_metal_or_coat("V6_果托湖蓝PP", (0.07, 0.32, 0.48), roughness=0.38, bevel_r=0.0008)

    x0, x1 = 0.032, 0.388
    xc = 0.5 * (x0 + x1)
    Lx = x1 - x0
    Wy = 0.296
    z_bot, z_top = 0.298, 0.636
    Hz = z_top - z_bot

    bm_box("果匣_CNC铝合金底板", coll, (xc, 0.0, z_bot + 0.004), (Lx, Wy, 0.008), mats["alu_dark"], parent=mag, bevel=0.002)
    for sx in (x0 + 0.008, x1 - 0.008):
        for sy in (-Wy / 2 + 0.008, Wy / 2 - 0.008):
            bm_box("果匣_四角承重铝立柱", coll, (sx, sy, 0.5 * (z_bot + z_top)), (0.013, 0.013, Hz), mats["alu_cnc"], parent=mag, bevel=0.0015)
    for sy in (-Wy / 2 + 0.008, Wy / 2 - 0.008):
        bm_box("果匣_顶部纵梁", coll, (xc, sy, z_top - 0.007), (Lx, 0.013, 0.013), mats["alu_cnc"], parent=mag, bevel=0.0015)
        bm_box(f"果匣_高透亚克力侧视窗_{sy:+.2f}", coll, (xc, sy, 0.5 * (z_bot + z_top)),
               (Lx - 0.026, 0.003, Hz - 0.026), mat_clear_pc, parent=mag, bevel=0.0)
    for sx in (x0 + 0.008, x1 - 0.008):
        bm_box("果匣_顶部横梁", coll, (sx, 0.0, z_top - 0.007), (0.013, Wy - 0.026, 0.013), mats["alu_cnc"], parent=mag, bevel=0.0015)
    bm_box("果匣_顶部高透观察天窗", coll, (xc + 0.045, 0.0, z_top - 0.003), (Lx - 0.115, Wy - 0.026, 0.003), mat_clear_pc, parent=mag, bevel=0.0)

    # Hinged Rear Quick-Swap Cartridge Door
    rear_door = make_empty("果匣_电动快开后舱门铰轴", coll, (x1 - 0.004, 0.0, z_top - 0.010), parent=mag)
    bm_box("后舱门_橙色密封边框上", coll, (0.0, 0.0, -0.010), (0.010, Wy - 0.020, 0.014), mats["safety_orange"], parent=rear_door, bevel=0.0015)
    bm_box("后舱门_橙色密封边框下", coll, (0.0, 0.0, -(Hz - 0.024)), (0.010, Wy - 0.020, 0.016), mats["safety_orange"], parent=rear_door, bevel=0.0015)
    bm_box("后舱门_透明观察门板", coll, (0.0, 0.0, -0.5 * Hz), (0.004, Wy - 0.032, Hz - 0.040), mat_clear_pc, parent=rear_door, bevel=0.0)

    # Top-Front Inlet Hopper (at X=0.058, Y=0.0, Z=0.642) + Vertical Drop Sleeve to Swing Diverter (Z=0.496)!
    bm_cyl("果匣_顶部缓冲接果口", coll, (0.058, 0.0, z_top + 0.008), 0.042, 0.024, mats["eva_pad"], parent=mag, segs=24)
    bm_cyl("内部缓冲导果竖筒", coll, (0.058, 0.0, 0.578), 0.034, 0.095, mat_clear_pc, parent=mag, segs=20)
    bm_box("分道舵机安装横梁", coll, (0.058, -0.068, 0.538), (0.030, 0.090, 0.010), mats["alu_dark"], parent=mag, bevel=0.001)
    bm_box("四工位分道数字舵机", coll, (0.058, -0.095, 0.558), (0.024, 0.036, 0.030), mats["carbon"], parent=mag, bevel=0.0015)

    # 1-DOF Swing Diverter Pivot at (X = 0.058, Y = 0.0, Z = 0.496) -> exits at X=0.122, Z=0.478!
    div_piv = make_empty("单舵机四道摆动分流拨嘴", coll, (0.058, 0.0, 0.496), parent=mag)
    bm_cyl("分流黄铜转轴", coll, (0, 0, 0.022), 0.009, 0.038, mats["copper"], parent=div_piv, segs=18)
    chute_body = make_empty("分流U型滑槽体", coll, (0.036, 0.0, -0.004), parent=div_piv)
    chute_body.rotation_euler = (0.0, math.radians(18.0), 0.0)
    bm_box("分流滑槽底板", coll, (0, 0, -0.012), (0.078, 0.052, 0.005), mats["safety_orange"], parent=chute_body, bevel=0.001)
    for sy_w in (-0.025, 0.025):
        bm_box("分流滑槽护翼", coll, (0, sy_w, 0.002), (0.078, 0.005, 0.026), mats["safety_orange"], parent=chute_body, bevel=0.001)
    bm_cyl("光电计果传感横梁", coll, (0.032, 0, 0.016), 0.0035, 0.054, mats["led_green"], parent=chute_body, axis="Y", segs=12)

    # Internal 4x Chrome Guide Shafts + Rear T8 Lead-Screw!
    for gx, gy in ((0.126, -0.136), (0.126, 0.136), (0.372, -0.136), (0.372, 0.136)):
        bm_cyl("换层导向镀铬光轴", coll, (gx, gy, 0.5 * (z_bot + z_top)), 0.0042, Hz - 0.016, mats["alu_steel"], parent=mag, segs=16)
    bm_box("换层NEMA17步进电机", coll, (0.372, 0.0, z_bot + 0.024), (0.036, 0.036, 0.036), mats["carbon"], parent=mag, bevel=0.0015)
    t8_screw = bm_cyl("三层步进T8精密丝杠", coll, (0.372, 0.0, 0.472), 0.0048, 0.285, mats["copper"], parent=mag, segs=18)

    # Elevator Carriage + 3 Stacked 4x5 Trays (`L1 = 0.478m`, `L2 = 0.410m`, `L3 = 0.342m`)!
    elev_carr = make_empty("三层果托步进升降架", coll, (0.0, 0.0, 0.0), parent=mag)
    bm_cyl("丝杠黄铜法兰螺母", coll, (0.372, 0.0, 0.410), 0.011, 0.022, mats["copper"], parent=elev_carr, segs=18)
    tray_l1 = build_single_honeycomb_tray("L1_顶层4x5定格果托", coll, elev_carr, Z_TRAY_L1, mat_tray_1, mats, preload_19=True)
    tray_l2 = build_single_honeycomb_tray("L2_中层4x5定格果托", coll, elev_carr, Z_TRAY_L1 - DZ_LAYER, mat_tray_2, mats, preload_19=False)
    tray_l3 = build_single_honeycomb_tray("L3_底层4x5定格果托", coll, elev_carr, Z_TRAY_L1 - 2 * DZ_LAYER, mat_tray_1, mats, preload_19=False)

    return {
        "root": mag,
        "div_piv": div_piv,
        "elev_carr": elev_carr,
        "t8_screw": t8_screw,
        "rear_door": rear_door,
        "inlet_local": Vector((0.058, 0.0, z_top + 0.016)),
        "tray_l1": tray_l1,
        "tray_l2": tray_l2,
    }


def build_minimalist_shuttle_agv(coll, mats):
    """Build the 180mm-low Minimalist Flat Roller Cassette-Swap Shuttle AGV (replaces the old bulky factory crawler!)."""
    agv = make_empty("V6_180mm超薄极简滚筒换匣跑腿小车", coll, (1.45, 0.0, 0.0))
    bm_box("跑腿车_扁平铝合金车架", coll, (0, 0, 0.105), (0.520, 0.340, 0.068), mats["agri_teal"], parent=agv, bevel=0.004)
    for sx in (-0.185, 0.185):
        for sy in (-0.182, 0.182):
            bm_cyl("跑腿车_越野橡胶轮", coll, (sx, sy, 0.068), 0.068, 0.042, mats["rubber_track"], parent=agv, axis="Y", segs=26)
            bm_cyl("跑腿车_铝合金轮毂", coll, (sx, sy * 1.02, 0.068), 0.036, 0.044, mats["alu_cnc"], parent=agv, axis="Y", segs=20)
    # Powered stainless steel cassette-transfer rollers on top deck (Z = 0.156 m) + Empty standby tray!
    for rx in np.linspace(-0.21, 0.21, 9):
        bm_cyl("换匣动力不锈钢滚筒", coll, (float(rx), 0, 0.152), 0.012, 0.295, mats["alu_steel"], parent=agv, axis="Y", segs=18)
    for sy in (-0.156, 0.156):
        bm_box("换匣导向护边", coll, (0, sy, 0.165), (0.500, 0.010, 0.024), mats["safety_orange"], parent=agv, bevel=0.0015)
    bm_box("前向AprilTag对接牌", coll, (-0.262, 0, 0.108), (0.004, 0.082, 0.056), mats["apriltag"], parent=agv)
    return agv


def build_rover_v6(coll, mats):
    """Assemble full V6 Integrated Rover."""
    rover_root = make_empty("V6_采排存一体月球车基准", coll, (0, 0, 0), size=0.05)
    # Skip old bulk bin (162) & old bottom gate servo/flap (181..184)!
    objects = load_robot(PICK_DIR / "mesh/assembly.json", coll, rover_root, skip=(1, 2, 162, 181, 182, 183, 184))
    trim_old_bin_uprights_on_chassis(objects[3])

    blue_ids = {185, 195, 197, 198, 199, 200}
    for idx, obj in objects.items():
        if obj.type != "MESH":
            continue
        nm = obj["STEP product"]
        if idx in blue_ids:
            m = mats["blue_benchmark"]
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

    susp_coll = collection("02A_六轮同轴解耦悬架", coll)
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

    # Build Two-Stage Telescopic Lift Tower at (0,0,0) first so matrix_parent preserves exact CAD assembly offsets,
    # then shift the entire `tower["root"]` (tower + J0/J1 + 6-DOF arm) forward by -48 mm as one rigid unit!
    tower = build_two_stage_telescopic_tower(coll, rover_root, mats)
    stage2 = tower["stage2"]

    for idx in (21, 22, 23, 24, 25, 26, 27, 28, 29, 32):
        if idx in objects:
            matrix_parent(objects[idx], stage2)

    c1, c2, c3, c4, c5, c6 = [Vector(c) for c in J6_CENTERS]
    j1 = pivot("J1_基座回转轴", c1, coll, stage2)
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

    # Now shift the entire rigged telescopic tower + J0/J1 + 6-DOF arm forward by -48 mm!
    tower["root"].location = (-0.048, 0.0, 0.0)
    bpy.context.view_layer.update()

    # Wrist RealSense RGB-D housing on J5
    bm_box("腕部_RealSense深度相机壳", coll, (-0.014, 0.0, 0.056), (0.026, 0.072, 0.022), mats["alu_cnc"], parent=j5, bevel=0.0025)
    bm_box("腕部_相机前黑视窗", coll, (-0.0275, 0.0, 0.056), (0.002, 0.066, 0.017), mats["alu_dark"], parent=j5, bevel=0.0005)

    # Part-35 Front-Left SLAM Unit (placed cleanly at Y=-0.118m on Part 35 wing, >28mm clear of shifted tower!)
    slam_unit, _, slam_rays = build_realistic_slam_unit_v5(coll, rover_root, (-0.188, -0.118, 0.2717), mats)

    outriggers = build_side_micro_outriggers(coll, rover_root, mats)
    bellows = build_corrugated_bellows_chute(coll, rover_root, mats, n_rings=16)
    magazine = build_rear_auto_arraying_magazine(coll, rover_root, mats)

    return {
        "root": rover_root,
        "rigs": rigs,
        "tower": tower,
        "joints": (j1, j2, j3, j4, j5, j6),
        "high": high,
        "low": low,
        "gear": gear,
        "grip_tcp": grip_tcp,
        "slam_rays": slam_rays,
        "outriggers": outriggers,
        "bellows": bellows,
        "magazine": magazine,
    }


def bezier_point_and_tangent(p0: Vector, p1: Vector, p2: Vector, p3: Vector, t: float) -> tuple[Vector, Vector]:
    u = 1.0 - t
    pt = (u**3) * p0 + 3 * (u**2) * t * p1 + 3 * u * (t**2) * p2 + (t**3) * p3
    tg = 3 * (u**2) * (p1 - p0) + 6 * u * t * (p2 - p1) + 3 * (t**2) * (p3 - p2)
    return pt, tg


def animate_v6_prototype(scene, rover, orchard, shuttle):
    """
    288-Frame Full-Cycle Working Principle Choreography:
      F001-F036: Rover drives in (x=+0.58->0.0m) with tower stowed (0mm) & micro-outriggers folded up.
      F037-F050: Side micro-outriggers flip down 90 deg to stabilize 488mm chassis (+95mm/side -> 678mm!).
      F051-F080: Two-Stage Synchronous Telescopic Lift Tower extends +450 mm (`J1` rises 300 -> 750 mm!),
                 stretching the 16-ring corrugated translucent chute!
      F081-F136: Original 6-DOF arm picks Z=1.42m High-Canopy Mandarin #20, turns 45 deg & drops into Shoulder Funnel!
      F137-F162: Mandarin #20 glides visibly down translucent bellows chute -> 4-Lane Servo Diverter (aimed at Lane 4)
                 -> settles into Front Pocket (Lane 4, #5), completing 20/20 full matrix on Top Tray L1!
      F165-F188: T8 Lead-Screw spins & steps the 3-Tray Elevator UP +68 mm (storing full L1 above, aligning empty L2!),
                 while Servo Diverter swings across from Lane 4 (+54 deg) to Lane 1 (-54 deg)!
      F150-F232: Arm picks Z=1.29m Mandarin #21 -> drops into Shoulder Funnel (F202) -> glides down chute ->
                 swung Diverter sends Mandarin #21 down empty L2 Lane 1 all the way into Rear Pocket (Lane 1, #1)!
      F236-F288: Lift tower retracts to 0mm, outriggers fold flush, Rear Door opens 88 deg, and 180mm Minimalist
                 Roller Shuttle AGV docks behind rover ready for 10-second cassette swap!
    """
    root = rover["root"]
    rigs = rover["rigs"]
    steer_ax = Vector(STEER_AXIS).normalized()
    spins = {"near": {k: 0.0 for k in WHEELS_MM}, "far": {k: 0.0 for k in WHEELS_MM}}
    prev_centers = {"near": None, "far": None}
    seed6 = np.zeros(6)

    def wheel_sup_v6(x_m: float, wname: str, bumps) -> float:
        r = WHEELS_MM[wname][-1] * 0.001
        offs = np.linspace(-r, r, 81)
        return float(np.max(track_profile_v5(x_m + offs, bumps) + np.sqrt(np.maximum(0.0, r * r - offs * offs))))

    # 1. Rover Chassis Motion + Micro-Outriggers + Two-Stage Telescopic Lift + Corrugated Bellows Chute!
    fan_piv, ray_objs = rover["slam_rays"]
    for ro in ray_objs:
        for fn, hide in ((1, False), (40, False), (41, True), (288, True)):
            frame_key(ro, "hide_render", fn, hide)
            frame_key(ro, "hide_viewport", fn, hide)

    lift_vals = np.zeros(LAST_FRAME)
    for f in range(1, LAST_FRAME + 1):
        i = f - 1
        x = 0.56 * (1.0 - smootherstep((f - 1) / 35.0)) if f <= 36 else 0.0

        def res6(q):
            pitch, aL, bL, bR, zL, zR = q
            lL, _ = closure(aL, bL)
            lR, _ = closure(-aL, bR)
            cL = {k: turn(pos, pitch) + np.array([x, 0.0]) for k, pos in wheel_centers(lL).items()}
            cR = {k: turn(pos, pitch) + np.array([x, 0.0]) for k, pos in wheel_centers(lR).items()}
            gL = [pos[1] + zL - wheel_sup_v6(pos[0], k, BUMPS_L) for k, pos in cL.items()]
            gR = [pos[1] + zR - wheel_sup_v6(pos[0], k, BUMPS_R) for k, pos in cR.items()]
            return np.array(gL + gR) * 1000.0

        fit = least_squares(res6, seed6, bounds=([-0.3, -0.4, -0.5, -0.5, -0.12, -0.12],
                                                 [ 0.3,  0.4,  0.5,  0.5,  0.12,  0.12]))
        seed6 = fit.x
        pitch, aL, bL, bR, zL, zR = seed6
        roll = math.atan2(zL - zR, 0.488)
        z_body = 0.5 * (zL + zR)

        frame_key(root, "location", f, (x, 0.0, z_body))
        frame_key(root, "rotation_euler", f, (-roll, -pitch, 0.0))
        frame_key(fan_piv, "rotation_euler", f, (0.05 * math.sin(f * 0.5), 0.0, 0.12 * math.cos(f * 0.4)))

        for side, (a_s, b_s, z_s) in (("near", (aL, bL, zL)), ("far", (-aL, bR, zR))):
            links, _ = closure(float(a_s), float(b_s))
            ctrs = {k: turn(pos, float(pitch)) + np.array([x, float(z_s)]) for k, pos in wheel_centers(links).items()}
            controls, origins = rigs[side]
            for gname, (center, ang) in links.items():
                frame_key(controls[gname], "location", f, (float(center[0]), origins[gname].y, float(center[1])))
                frame_key(controls[gname], "rotation_euler", f, (0.0, -float(ang), 0.0))
            for sname in ("left", "right"):
                frame_key(controls[sname + "_yaw"], "rotation_axis_angle", f, (shaft_angle(side), *steer_ax))
            for wname, pos in ctrs.items():
                if prev_centers[side] is not None:
                    d = pos - prev_centers[side][wname]
                    if abs(d[0]) > 1e-9:
                        spins[side][wname] += np.sign(d[0]) * float(np.linalg.norm(d)) / (WHEELS_MM[wname][-1] * 0.001)
                axle = (0.0, 1.0, 0.0) if wname == "middle" else AXLE_DIRECTIONS[side]
                frame_key(controls[wname + "_spin"], "rotation_axis_angle", f, (spins[side][wname], *axle))
            prev_centers[side] = ctrs

        # Side Micro-Outriggers: folded up (+82 deg inward/up) while driving, deployed (0 deg) at F048..F242!
        if f <= 36:
            u_out = 0.0
        elif f <= 48:
            u_out = smootherstep((f - 36) / 12.0)
        elif f <= 242:
            u_out = 1.0
        elif f <= 254:
            u_out = 1.0 - smootherstep((f - 242) / 12.0)
        else:
            u_out = 0.0
        fold_ang = (1.0 - u_out) * math.radians(102.0)
        for sy, opiv in rover["outriggers"]:
            frame_key(opiv, "rotation_euler", f, (-sy * fold_ang, 0.0, 0.0))

        # Two-Stage Synchronous Telescopic Lift Stroke `lift_z` (0.0 -> +0.450 m at F050..F078, retract F236..F258)
        if f <= 50:
            lz = 0.0
        elif f <= 78:
            lz = 0.450 * smootherstep((f - 50) / 28.0)
        elif f <= 236:
            lz = 0.450
        elif f <= 258:
            lz = 0.450 * (1.0 - smootherstep((f - 236) / 22.0))
        else:
            lz = 0.0
        lift_vals[i] = lz
        frame_key(rover["tower"]["stage1"], "location", f, (0.0, 0.0, 0.5 * lz))
        frame_key(rover["tower"]["stage2"], "location", f, (0.0, 0.0, lz))
        frame_key(rover["tower"]["lead_screw"], "rotation_euler", f, (0.0, 0.0, lz * 160.0))

        # Dynamic 16-Ring Corrugated Silicone Chute stretching smoothly from Funnel Bottom to Magazine Top Inlet!
        # Funnel bottom in `rover_root` coords: (-0.048 - 0.035, +0.182, 0.485 + lz - 0.022) = (-0.083, +0.182, 0.463 + lz)
        p0 = Vector((-0.083, 0.182, 0.463 + lz))
        p3 = rover["magazine"]["inlet_local"]  # (0.058, 0.0, 0.652)
        p1 = p0 + Vector((0.035, -0.045, -0.105 - 0.08 * (lz / 0.45)))
        p2 = p3 + Vector((-0.045, 0.055, 0.095))
        n_b = len(rover["bellows"])
        for bi, ring in enumerate(rover["bellows"]):
            tb = (bi + 0.5) / n_b
            pt_b, tg_b = bezier_point_and_tangent(p0, p1, p2, p3, tb)
            frame_key(ring, "location", f, tuple(pt_b))
            frame_key(ring, "rotation_euler", f, tg_b.to_track_quat("Z", "Y").to_euler())

    # 2. Compute Parked World->Shifted-Arm Transform at Frame 80 (`lift_z = +0.450 m`) & Solve 6-DOF Arm Keyframes!
    scene.frame_set(80)
    bpy.context.view_layer.update()
    stage2_inv = rover["tower"]["stage2"].matrix_world.inverted()

    f20_arm = np.array(stage2_inv @ orchard["f20_pos"])
    f21_arm = np.array(stage2_inv @ orchard["f21_pos"])
    # Drop pose right over Shoulder EVA Funnel mouth: (-0.035, +0.182, 0.585) in `stage2` space!
    p_fun_arm = np.array([-0.035, 0.182, 0.585])

    az1 = math.radians(180.0 - 28.0)
    dir_up = np.array([math.cos(az1) * 0.91, math.sin(az1) * 0.91, 0.41])
    dir_mid = np.array([math.cos(az1) * 0.97, math.sin(az1) * 0.97, 0.22])
    dir_fun = np.array([0.32, 0.68, -0.66])

    q_stowed = np.array([0.0, -34.0, 48.0, 0.0, -14.0, 0.0])
    q_stand20 = solve_ik6_v6(f20_arm - dir_up / np.linalg.norm(dir_up) * 0.125, dir_up, q_stowed, 0.0)
    q_pick20 = solve_ik6_v6(f20_arm, dir_up, q_stand20, 0.0)
    q_twist20 = solve_ik6_v6(f20_arm + np.array([0.008, -0.005, -0.010]), dir_up, q_pick20, 180.0)
    q_ret20 = np.r_[q_stand20[:5] + np.array([-10.0, -4.0, 6.0, 0.0, 0.0]), 90.0]
    q_drop_fun = solve_ik6_v6(p_fun_arm, dir_fun, np.array([-58.0, -24.0, 46.0, 18.0, 34.0, 45.0]), 45.0)

    q_stand21 = solve_ik6_v6(f21_arm - dir_mid / np.linalg.norm(dir_mid) * 0.125, dir_mid, q_stowed, 0.0)
    q_pick21 = solve_ik6_v6(f21_arm, dir_mid, q_stand21, 0.0)
    q_twist21 = solve_ik6_v6(f21_arm + np.array([0.008, -0.005, -0.010]), dir_mid, q_pick21, 180.0)
    q_ret21 = np.r_[q_stand21[:5] + np.array([-10.0, -4.0, 6.0, 0.0, 0.0]), 90.0]

    arm_kf = [
        (1, q_stowed), (76, q_stowed),
        (92, q_stand20), (104, q_pick20), (115, q_twist20), (122, q_ret20),
        (134, q_drop_fun), (140, q_drop_fun),
        (158, q_stand21), (172, q_pick21), (183, q_twist21), (190, q_ret21),
        (202, q_drop_fun), (208, q_drop_fun),
        (232, q_stowed), (288, q_stowed),
    ]
    for j_idx, j_obj in enumerate(rover["joints"]):
        j_obj.rotation_mode = "AXIS_ANGLE"
        ax = Vector(J6_AXES[j_idx]).normalized()
        for f in range(1, LAST_FRAME + 1):
            for k in range(len(arm_kf) - 1):
                f0, q0 = arm_kf[k]
                f1, q1 = arm_kf[k + 1]
                if f0 <= f <= f1:
                    u = smootherstep((f - f0) / max(1, f1 - f0))
                    qv = (1.0 - u) * q0 + u * q1
                    frame_key(j_obj, "rotation_axis_angle", f, (math.radians(float(qv[j_idx])), *ax))
                    break

    # Gripper jaw stroke
    slide = Vector(RAIL_DIR)
    grip_kf = [
        (1, 0.020), (92, 0.030), (104, 0.0105), (134, 0.0105), (138, 0.030),
        (158, 0.030), (172, 0.0105), (202, 0.0105), (206, 0.030), (232, 0.018), (288, 0.018),
    ]
    for fn, st in grip_kf:
        frame_key(rover["high"], "location", fn, slide * st)
        frame_key(rover["low"], "location", fn, -slide * st)
        rover["gear"].rotation_mode = "AXIS_ANGLE"
        frame_key(rover["gear"], "rotation_axis_angle", fn, (-st / 0.018, *J6_AXES[5]))

    # 3. Rear Magazine Internal Actuation:
    #    - 1-DOF Servo Diverter: aimed at Lane 4 (+0.096m -> yaw = +52 deg) for Fruit #20,
    #      then swings cleanly at F168..F186 to Lane 1 (-0.096m -> yaw = -52 deg) for Fruit #21!
    #    - 3-Tray T8 Lead-Screw Elevator: steps UP by +DZ_LAYER (+68 mm) at F166..F190!
    #    - Hinged Rear Door: swings open +86 deg upward at F252..F268 while Shuttle AGV docks!
    div_piv = rover["magazine"]["div_piv"]
    elev_carr = rover["magazine"]["elev_carr"]
    t8_screw = rover["magazine"]["t8_screw"]
    rear_door = rover["magazine"]["rear_door"]

    for f in range(1, LAST_FRAME + 1):
        # Diverter yaw
        if f <= 166:
            dyaw = math.radians(52.0)
        elif f <= 186:
            u_d = smootherstep((f - 166) / 20.0)
            dyaw = math.radians(52.0 * (1.0 - u_d) + (-52.0) * u_d)
        else:
            dyaw = math.radians(-52.0)
        frame_key(div_piv, "rotation_euler", f, (0.0, 0.0, dyaw))

        # Elevator step (+0.068 m at F166..F190)
        if f <= 166:
            ez = 0.0
        elif f <= 190:
            ez = DZ_LAYER * smootherstep((f - 166) / 24.0)
        else:
            ez = DZ_LAYER
        frame_key(elev_carr, "location", f, (0.0, 0.0, ez))
        frame_key(t8_screw, "rotation_euler", f, (0.0, 0.0, ez * 280.0))

        # Rear quick-swap door opens at F252..F268
        if f <= 252:
            dang = 0.0
        elif f <= 268:
            dang = -math.radians(86.0) * smootherstep((f - 252) / 16.0)
        else:
            dang = -math.radians(86.0)
        frame_key(rear_door, "rotation_euler", f, (0.0, dang, 0.0))

        # Minimalist 180mm Roller Shuttle AGV glides in from X=1.42m to X=0.68m at F238..F276!
        if f <= 238:
            sx = 1.42
        elif f <= 276:
            sx = 1.42 - 0.74 * smootherstep((f - 238) / 38.0)
        else:
            sx = 0.68
        sz = 0.5 * (float(track_profile_v5(sx, BUMPS_L)) + float(track_profile_v5(sx, BUMPS_R)))
        frame_key(shuttle, "location", f, (sx, 0.0, sz))

    # 4. Exact Fruit #20 & Fruit #21 Trajectories (Tree -> Gripper -> Bellows Chute -> Diverter -> Tray Seat!)
    for fn, hide in ((1, False), (112, False), (113, True), (288, True)):
        frame_key(orchard["stem20"], "hide_render", fn, hide)
        frame_key(orchard["stem20"], "hide_viewport", fn, hide)
    for fn, hide in ((1, False), (180, False), (181, True), (288, True)):
        frame_key(orchard["stem21"], "hide_render", fn, hide)
        frame_key(orchard["stem21"], "hide_viewport", fn, hide)

    scene.frame_set(80)
    bpy.context.view_layer.update()
    rmat_park = rover["root"].matrix_world.copy()

    # Bezier curve endpoints at full lift (+0.450m) in rover_root coords:
    p_b0 = Vector((-0.083, 0.182, 0.463 + 0.450))
    p_b3 = rover["magazine"]["inlet_local"]
    p_b1 = p_b0 + Vector((0.035, -0.045, -0.185))
    p_b2 = p_b3 + Vector((-0.045, 0.055, 0.095))

    for f in range(1, LAST_FRAME + 1):
        scene.frame_set(f)
        bpy.context.view_layer.update()
        tcp_pos = rover["grip_tcp"].matrix_world.translation.copy()
        ez_cur = rover["magazine"]["elev_carr"].location.z

        # --- Fruit #20: Tree -> TCP (F104..F136) -> Bellows (F137..F149) -> Diverter -> L1 Seat (Lane 4, Front X=0.146)! ---
        if f <= 104:
            p20 = orchard["f20_pos"].copy()
        elif f <= 136:
            p20 = tcp_pos
        elif f <= 149:
            tb = ease((f - 136) / 13.0)
            pt_loc, _ = bezier_point_and_tangent(p_b0, p_b1, p_b2, p_b3, tb)
            p20 = rmat_park @ pt_loc
        elif f <= 155:
            # Drop through vertical hopper sleeve into diverter & exit into Lane 4 mouth (0.122, +0.096, Z_TRAY_L1+0.02)
            u_dv = ease((f - 149) / 6.0)
            pt_loc = p_b3.lerp(Vector((0.122, LANE_YS[3], Z_TRAY_L1 + 0.020)), u_dv)
            p20 = rmat_park @ pt_loc
        else:
            # Settle into Lane 4 Front Seat #5 (X = SEAT_XS[0] = 0.146 m) AND ride UP +68mm with `elev_carr`!
            u_s = ease(min(1.0, (f - 155) / 7.0))
            x_s = 0.122 + (SEAT_XS[0] - 0.122) * u_s
            z_s = seat_local_z(x_s, Z_TRAY_L1) + ez_cur
            p20 = rover["root"].matrix_world @ Vector((x_s, LANE_YS[3], z_s))
        frame_key(orchard["fruit20"], "location", f, tuple(p20))

        # --- Fruit #21: Tree -> TCP (F172..F204) -> Bellows (F205..F217) -> Diverter -> Rolls ALL THE WAY down L2 Lane 1 to Rear Seat (X=0.338)! ---
        if f <= 172:
            p21 = orchard["f21_pos"].copy()
        elif f <= 204:
            p21 = tcp_pos
        elif f <= 217:
            tb = ease((f - 204) / 13.0)
            pt_loc, _ = bezier_point_and_tangent(p_b0, p_b1, p_b2, p_b3, tb)
            p21 = rmat_park @ pt_loc
        elif f <= 223:
            u_dv = ease((f - 217) / 6.0)
            pt_loc = p_b3.lerp(Vector((0.122, LANE_YS[0], Z_TRAY_L1 + 0.020)), u_dv)
            p21 = rmat_park @ pt_loc
        else:
            # Roll smoothly down the full 6-deg length of empty Tray L2 Lane 1 (Y=-0.096) to Rear Seat #1 (X=0.338)!
            u_r = smootherstep(min(1.0, (f - 223) / 14.0))
            x_s = 0.122 + (SEAT_XS[4] - 0.122) * u_r
            # Note: Tray L2 baseline + DZ_LAYER == Z_TRAY_L1!
            z_s = seat_local_z(x_s, Z_TRAY_L1 - DZ_LAYER) + ez_cur
            p21 = rover["root"].matrix_world @ Vector((x_s, LANE_YS[0], z_s))
        frame_key(orchard["fruit21"], "location", f, tuple(p21))


def build_v6_cameras(cam_coll):
    stills = {
        "v6_01_full_rover_elevated_142cm_pick": (
            add_cam("Cam01_整车微驻锄与二级升塔142cm高冠采摘", cam_coll, (-1.42, -1.48, 1.08), (-0.16, 0.10, 0.78), lens=31),
            106,
        ),
        "v6_02_shoulder_funnel_and_bellows_drop": (
            add_cam("Cam02_随动胸前软斗快投与伸缩波纹溜管", cam_coll, (-0.52, -0.78, 1.02), (-0.06, 0.08, 0.72), lens=42),
            138,
        ),
        "v6_03_rear_magazine_cutaway_diverter": (
            add_cam("Cam03_透明果匣内部单舵机摆动拨嘴与20格满托特写", cam_coll, (-0.12, -0.62, 0.76), (0.20, 0.01, 0.48), lens=46),
            162,
        ),
        "v6_04_lead_screw_layer_step_and_roll": (
            add_cam("Cam04_T8丝杠步进换层与次层滑道重力滚入特写", cam_coll, (0.02, -0.64, 0.74), (0.22, -0.02, 0.48), lens=46),
            234,
        ),
        "v6_05_stowed_compact_and_shuttle_dock": (
            add_cam("Cam05_整车668mm紧凑收拢开尾门与超薄跑腿车对接", cam_coll, (-0.58, -1.46, 0.88), (0.28, 0.0, 0.34), lens=34),
            280,
        ),
    }

    vc1 = add_cam("VCam1_进场展驻锄与二级套筒升塔高采", cam_coll, (-1.46, -1.52, 1.08), (-0.16, 0.10, 0.76), lens=30)
    vc2 = add_cam("VCam2_随动软斗波纹管与果匣内部分道换层特写", cam_coll, (-0.18, -0.76, 0.84), (0.16, 0.02, 0.52), lens=38)
    vc3 = add_cam("VCam3_收塔开尾门与极简平板跑腿小车对接", cam_coll, (-0.55, -1.48, 0.88), (0.26, 0.0, 0.35), lens=33)

    director = [(1, "S1_展驻锄升塔高采", vc1), (130, "S2_波纹溜管与三层步进自排特写", vc2), (238, "S3_收塔与极简换匣小车对接", vc3)]
    return stills, director


def main():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.name = "V6_前移二级升降塔与后方三层重力自排定格果匣整车样机"
    scene.frame_start = 1
    scene.frame_end = LAST_FRAME
    scene.render.fps = FPS

    mats = build_v3_materials(V3_DIR / "textures_v3")
    mats["citrus_turncolor"] = make_mottled_turncolor_peel_mat()

    c_orch = collection("01_苏州185cm标准开心形柑橘园")
    c_rov = collection("02_前移二级升降与后方自排果匣一体月球车")
    c_agv = collection("03_180mm超薄极简滚筒换匣跑腿AGV")
    c_cam = collection("04_灯光与剖视特写机位")

    orchard = build_tall_orchard_v6(c_orch, mats)
    rover = build_rover_v6(c_rov, mats)
    shuttle = build_minimalist_shuttle_agv(c_agv, mats)

    animate_v6_prototype(scene, rover, orchard, shuttle)

    setup_lighting_v3(scene, c_cam, samples=38)
    stills, director = build_v6_cameras(c_cam)

    # 1. Render 5 Full-HD (1920x1080) Cycles OptiX Stills!
    scene.render.resolution_x = 1920
    scene.render.resolution_y = 1080
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"

    for key, (cam_obj, fn) in stills.items():
        scene.frame_set(fn)
        scene.camera = cam_obj
        out_p = STILL_DIR / f"{key}.png"
        scene.render.filepath = str(out_p)
        bpy.ops.render.render(write_still=True)
        print("Rendered V6 Cycles 1080p Still:", out_p)

    # 2. Save Compressed .blend!
    scene.timeline_markers.clear()
    for fn, mname, cm in director:
        mk = scene.timeline_markers.new(mname, frame=fn)
        mk.camera = cm
    scene.camera = director[0][2]

    bpy.ops.wm.save_as_mainfile(filepath=str(BLEND_PATH), compress=True)
    b1 = Path(str(BLEND_PATH) + "1")
    if b1.exists():
        b1.unlink()
    print("SAVED V6 BLEND:", BLEND_PATH)

    # 3. Render 288-Frame Full-HD 1920x1080 EEVEE-Next Raytraced Animation!
    engines = [i.identifier for i in scene.render.bl_rna.properties["engine"].enum_items]
    scene.render.engine = "BLENDER_EEVEE_NEXT" if "BLENDER_EEVEE_NEXT" in engines else "BLENDER_EEVEE"
    if hasattr(scene, "eevee"):
        if hasattr(scene, "eevee") and hasattr(scene.eevee, "taa_render_samples"):
            scene.eevee.taa_render_samples = 26
        if hasattr(scene.eevee, "use_raytracing"):
            scene.eevee.use_raytracing = True

    scene.render.image_settings.file_format = "FFMPEG"
    scene.render.ffmpeg.format = "MPEG4"
    scene.render.ffmpeg.codec = "H264"
    scene.render.ffmpeg.constant_rate_factor = "HIGH"
    scene.render.ffmpeg.ffmpeg_preset = "GOOD"
    scene.render.ffmpeg.audio_codec = "NONE"

    raw_mp4 = CACHE_DIR / "v6_raw_1080p.mp4"
    scene.render.filepath = str(raw_mp4)
    bpy.ops.render.render(animation=True)
    print("RENDERED V6 RAW 1080P ANIMATION:", raw_mp4)


if __name__ == "__main__":
    main()
