"""
Blender 4.5 V4 Multi-Condition & Exception-Recovery Verification Builder:
- Mode 'lift_comparison': Renders kf_01_lift_comparison_0_200_300mm.png (+0 / +200 / +300 mm side-by-side)
- Mode 'workflow_stills': Builds full V4 Rover (200mm lift screw+rails+drag-chain, service shells, rear bin brackets+M6 bolts,
  flared guide + polyurethane bumper rollers) + V4 Tray Cart (floating 4-bar height-compensating tongue, 65mm width-limiter,
  star-wheel single-fruit escapement, dual 4x5 20-pocket cushioned trays for 39-59mm mandarins) + V4 Headland Checkweigh/Seal/Recycle Station;
  animates 300-frame full workflow INCLUDING injected docking failure (dy=+92.4mm -> gate locked + red alarm -> back-off 0.48m ->
  AprilTag relocalize -> successful re-dock -> singulated tray fill -> gate close -> headland weigh & seal),
  saves compressed .blend and renders kf_02..kf_06 (1920x1080 Cycles OptiX).
- Mode 'workflow_video': Renders 300 frames (1280x720 EEVEE Next), burns crisp Chinese event-log HUD telemetry onto each frame,
  and encodes full_workflow_with_docking_recovery.mp4.
"""

import math
import os
import random
import shutil
import subprocess
import sys
from pathlib import Path

import bpy
import bmesh
import numpy as np
from mathutils import Euler, Matrix, Vector
from scipy.optimize import least_squares

REPO = Path(r"C:\Users\Abandon\Desktop\ai factory\zyj3\zyj_repo")
V3_DIR = REPO / "v3_system_upgrade/blender_v3"
PICK_DIR = REPO / "process/blender/citrus_pick_blender"
ROUGH_DIR = REPO / "process/blender/citrus_chassis_rough"
sys.path[:0] = [str(V3_DIR), str(PICK_DIR), str(ROUGH_DIR)]

from scene_common import cad_point, collection, frame_key, load_robot, material, matrix_parent, pivot
from make_rough_blender import load_group_assets, make_side, palette, shaft_angle
from rough_kinematics import AXLE_DIRECTIONS, STEER_AXIS, WHEELS_MM, closure, turn, wheel_centers
from subsystems_v3 import (
    add_cycles_bevel, bm_box, bm_cyl, build_bristle_brush_roller,
    build_continuous_rubber_track, build_toothed_sprocket, build_v3_materials,
    make_empty, make_realistic_orange, new_mesh_obj,
)
from build_and_render_v3 import (
    BUMPS_L, BUMPS_R, J6_AXES, J6_CENTERS, PICK_ZERO, RAIL_DIR, TOOL_OUT_ZERO,
    add_cam, build_orchard_v3, ease, fk6, ground_height_xy, rot_mat, setup_lighting_v3, track_profile, wheel_sup,
)

OUT_P2 = REPO / "verification_2026/p2_crawler_tray_and_exception_workflow"
KF_DIR = OUT_P2 / "keyframes"
BLEND_V4_DIR = Path(r"C:\Users\Abandon\Desktop\ai factory\zyj3\blender_v4")
BLEND_V4_PATH = BLEND_V4_DIR / "00_柑橘采收全流程与异常恢复验证_V4多工况版.blend"
FPS = 20
LAST_F = 300

Q6_MIN_V4 = np.array([-180., -86., -95., -165., -105., -240.])
Q6_MAX_V4 = np.array([ 221.,  35.,  92.,  165.,  113.,  240.])


def solve_ik6_v4(target_local, desired_dir, seed, j6_deg=0.0):
    desired_dir = np.asarray(desired_dir, dtype=float)
    desired_dir /= np.linalg.norm(desired_dir)

    def res(q5):
        p, d, _ = fk6(np.r_[q5, j6_deg])
        return np.r_[(p - target_local) * 280.0, (d - desired_dir) * 2.8, (q5 - seed[:5]) * 0.010]

    fit = least_squares(res, np.clip(seed[:5], Q6_MIN_V4[:5], Q6_MAX_V4[:5]),
                        bounds=(Q6_MIN_V4[:5], Q6_MAX_V4[:5]), max_nfev=140)
    return np.r_[fit.x, j6_deg]


# ==============================================================================
# 1. BUILD V4 MAIN ROVER WITH LIFT STAGE, SERVICE SHELLS & FLARED BIN BRACKETS
# ==============================================================================
def build_rover_v4(coll, mats, prefix="V4", base_xy=(0.0, 0.0)):
    root = make_empty(f"{prefix}_采摘主车基准", coll, (base_xy[0], base_xy[1], 0.0), size=0.05)
    manifest = PICK_DIR / "mesh/assembly.json"
    objects = load_robot(manifest, coll, root, skip=(1, 2))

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

    susp_coll = collection(f"{prefix}_六轮悬架", coll)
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
    rigs = {side: make_side(side, root, susp_coll, assets, pal, False) for side in ("near", "far")}

    # --- A. Quick-Release Side Maintenance Enclosure Shells (X in [-0.142, +0.066], |Y| = 0.123, Z in [0.178, 0.270]) ---
    for sy in (-1, 1):
        shell = bm_box(f"{prefix}_方管间快拆检修壳_{sy}", coll, (-0.038, sy * 0.124, 0.224),
                       (0.204, 0.004, 0.088), mats["agri_white"], parent=root, bevel=0.0015)
        bm_box(f"{prefix}_检修壳内凹扣手_{sy}", coll, (-0.038, sy * 0.127, 0.224),
               (0.048, 0.003, 0.018), mats["alu_dark"], parent=root, bevel=0.0008)
        for bx in (-0.125, 0.048):
            for bz in (0.190, 0.258):
                bm_cyl(f"{prefix}_快拆手拧螺钉", coll, (bx, sy * 0.127, bz), 0.004, 0.004,
                       mats["alu_steel"], parent=root, axis="Y", segs=12)

    # --- B. Electric Lift Guide Rails + T10 Lead Screw + Lift Carriage under J1 ---
    # Fixed outer guide columns + central screw motor on root; moving carriage lifts J1..J6!
    for sy in (-1, 1):
        bm_box(f"{prefix}_MGN15升降导轨立柱_{sy}", coll, (-0.115, sy * 0.108, 0.295),
               (0.024, 0.018, 0.220), mats["alu_cnc"], parent=root, bevel=0.0015)
    bm_cyl(f"{prefix}_T10自锁梯形丝杠", coll, (-0.085, 0.0, 0.310), 0.007, 0.260,
           mats["alu_steel"], parent=root, axis="Z", segs=18)
    bm_cyl(f"{prefix}_升降丝杠步进电机", coll, (-0.085, 0.0, 0.195), 0.024, 0.048,
           mats["alu_dark"], parent=root, axis="Z", segs=20)
    # O-axis electromagnetic parking lock solenoids
    for sy in (-1, 1):
        bm_cyl(f"{prefix}_O轴驻停电磁锁销_{sy}", coll, (0.009, sy * 0.168, 0.153), 0.014, 0.026,
               mats["safety_orange"], parent=root, axis="Y", segs=18)

    lift_carriage = make_empty(f"{prefix}_机械臂垂直升降滑台", coll, (0.0, 0.0, 0.0), parent=root, size=0.03)
    bm_box(f"{prefix}_升降动子承重台板", coll, (-0.125, 0.0, 0.294), (0.145, 0.226, 0.010),
           mats["carbon"], parent=lift_carriage, bevel=0.002)
    bm_box(f"{prefix}_升降随动工程拖链", coll, (-0.055, -0.116, 0.245), (0.018, 0.016, 0.125),
           mats["carbon"], parent=lift_carriage, bevel=0.0015)

    # Rig 6-DOF Arm onto lift_carriage!
    c1, c2, c3, c4, c5, c6 = [Vector(c) for c in J6_CENTERS]
    j1 = pivot(f"{prefix}_J1", c1, coll, lift_carriage)
    matrix_parent(objects[44], j1)
    j2 = pivot(f"{prefix}_J2", c2 - c1, coll, j1)
    for idx in (59, 60, 61, 62, 63, 64, 65, 68, 79, 80, 81, 82, 83, 103, 104, 109):
        matrix_parent(objects[idx], j2)
    j3 = pivot(f"{prefix}_J3", c3 - c2, coll, j2)
    for idx in (66, 67, 69, 70, 71, 72, 73, 74, 84, 85, 86, 87, 88, 89, 90,
                91, 92, 93, 94, 95, 96, 97, 98, 99, 100, 101, 105, 163):
        matrix_parent(objects[idx], j3)
    j4 = pivot(f"{prefix}_J4_恢复", c4 - c3, coll, j3)
    for idx in (106, 107, 111):
        matrix_parent(objects[idx], j4)
    j5 = pivot(f"{prefix}_J5", c5 - c4, coll, j4)
    for idx in (112, 113):
        matrix_parent(objects[idx], j5)
    j6 = pivot(f"{prefix}_J6", c6 - c5, coll, j5)
    for idx in (114, 115, 140):
        matrix_parent(objects[idx], j6)

    grip_tcp = pivot(f"{prefix}_果心TCP", Vector(PICK_ZERO) - c6, coll, j6, 0.012)
    high = pivot(f"{prefix}_上滑块", (0, 0, 0), coll, j6, 0.012)
    low = pivot(f"{prefix}_下滑块", (0, 0, 0), coll, j6, 0.012)
    for idx in (148, 149, 154, 156, 159):
        matrix_parent(objects[idx], high)
    for idx in (150, 153, 155, 157, 158):
        matrix_parent(objects[idx], low)
    gear = pivot(f"{prefix}_夹爪齿轮", cad_point(38.22, 465.22, -62.97) - c6, coll, j6, 0.010)
    matrix_parent(objects[142], gear)

    # Wrist RGB-D + Brass Air-Jet Nozzle
    bm_box(f"{prefix}_腕部深度相机", coll, (-0.014, 0.0, 0.056), (0.026, 0.072, 0.022),
           mats["alu_cnc"], parent=j5, bevel=0.002)
    bm_cyl(f"{prefix}_脉冲微喷嘴", coll, (-0.032, 0.042, 0.052), 0.004, 0.016,
           mats["copper"], parent=j5, axis="X", segs=14)

    # --- C. P1-3 Dimensioned Rear Bin Cantilever Brackets, Posts, Crossbeam, Flared Hood & Bumper Rollers! ---
    outlet = cad_point(-60.75, -43.07, 557.72)
    gate = pivot(f"{prefix}_料门转轴", outlet, coll, root, 0.018)
    for idx in (183, 184):
        matrix_parent(objects[idx], gate)

    for sy in (-1, 1):
        # 5mm CNC dual-side cantilever bracket (X = 0.152..0.388, |Y| = 0.126, Z = 0.126..0.188)
        bm_box(f"{prefix}_后料箱承重悬臂托架_{sy}", coll, (0.270, sy * 0.126, 0.156),
               (0.236, 0.006, 0.052), mats["alu_cnc"], parent=root, bevel=0.0015)
        # 4x M6 hex fasteners per side into chassis frame
        for bx in (0.162, 0.198):
            for bz in (0.138, 0.170):
                bm_cyl(f"{prefix}_托架M6螺栓", coll, (bx, sy * 0.132, bz), 0.0045, 0.006,
                       mats["alu_steel"], parent=root, axis="Y", segs=6, smooth=False)
        # Vertical 20x20 support post (X = 0.156, |Y| = 0.112, Z = 0.172..0.410)
        bm_box(f"{prefix}_后料箱立柱_{sy}", coll, (0.156, sy * 0.112, 0.291),
               (0.020, 0.020, 0.238), mats["alu_cnc"], parent=root, bevel=0.0015)
        # Side protective bin shell
        bm_box(f"{prefix}_后料箱侧护壳_{sy}", coll, (0.285, sy * 0.106, 0.275),
               (0.220, 0.004, 0.210), mats["agri_green"], parent=root, rot=(0, -0.24, 0), bevel=0.0015)
        # Rear Flared Guide Wing (28 deg outward flare -> 336 mm capture mouth!)
        bm_box(f"{prefix}_尾部喇叭形导向翼_{sy}", coll, (0.408, sy * 0.134, 0.142),
               (0.072, 0.006, 0.068), mats["safety_orange"], parent=root, rot=(0, 0, -sy * 0.46), bevel=0.0015)
        # Vertical Ø48x55mm Polyurethane Bumper Guide Roller at (0.432, ±0.166, 0.142)
        bm_box(f"{prefix}_对车滚轮支臂_{sy}", coll, (0.416, sy * 0.148, 0.172),
               (0.044, 0.036, 0.008), mats["alu_dark"], parent=root, bevel=0.001)
        bm_cyl(f"{prefix}_聚氨酯对车导向滚轮_{sy}", coll, (0.432, sy * 0.166, 0.142),
               0.024, 0.055, mats["eva_pad"], parent=root, axis="Z", segs=22)

    # Lower 20x20 crossbeam at X = 0.204
    bm_box(f"{prefix}_后料箱下承重横梁", coll, (0.204, 0.0, 0.122), (0.020, 0.264, 0.020),
           mats["alu_dark"], parent=root, bevel=0.0015)

    # Rear AprilTag + UWB + TOF
    bm_box(f"{prefix}_AprilTag背板", coll, (0.402, 0.0, 0.318), (0.006, 0.116, 0.116),
           mats["alu_cnc"], parent=root, rot=(0, -0.25, 0), bevel=0.0015)
    bm_p = bmesh.new()
    bmesh.ops.create_grid(bm_p, x_segments=1, y_segments=1, size=0.5)
    for v in bm_p.verts:
        v.co.x *= 0.104
        v.co.y *= 0.104
    uv_l = bm_p.loops.layers.uv.new("UVMap")
    for f in bm_p.faces:
        for lp in f.loops:
            lp[uv_l].uv = (lp.vert.co.x / 0.104 + 0.5, lp.vert.co.y / 0.104 + 0.5)
    new_mesh_obj(f"{prefix}_AprilTag靶面", bm_p, coll, mats["apriltag"], parent=root,
                 loc=(0.407, 0.0, 0.319), rot=(0, math.pi / 2 - 0.25, 0))

    # Buffered oranges inside bin
    for fi, (fx, fy, fz) in enumerate([(0.265, -0.042, 0.175), (0.320, 0.038, 0.172), (0.292, 0.0, 0.205)]):
        make_realistic_orange(f"{prefix}_仓内暂存蜜柑_{fi}", coll, (fx, fy, fz), 0.0245,
                              mats["citrus_good"], mats["calyx_stem"], parent=root, with_stem=True)

    return {
        "root": root,
        "lift": lift_carriage,
        "objects": objects,
        "rigs": rigs,
        "joints": (j1, j2, j3, j4, j5, j6),
        "high": high,
        "low": low,
        "gear": gear,
        "gate": gate,
        "grip_tcp": grip_tcp,
    }


# ==============================================================================
# 2. BUILD V4 20-POCKET CUSHIONED TRAY, ESCAPEMENT & HEADLAND CHECKWEIGH/SEALER
# ==============================================================================
def build_20pocket_molded_tray(name, coll, parent, loc, tray_mat, mats, *, fill_count=20, seed=10):
    """Build a 4x5 = 20-pocket molded EVA/HDPE cushioned tray tailored for 39-59 mm mandarins."""
    L, W, H = 0.356, 0.284, 0.068
    root = make_empty(name, coll, loc, parent=parent)
    # Tray base & 4 non-overlapping rim walls
    bm_box(f"{name}_托盘底板", coll, (0, 0, 0.008), (L, W, 0.016), tray_mat, parent=root, bevel=0.002)
    wall = 0.010
    for sy in (-1, 1):
        bm_box(f"{name}_长边侧壁_{sy}", coll, (0, sy * (W / 2 - wall / 2), H / 2 + 0.008),
               (L, wall, H - 0.016), tray_mat, parent=root, bevel=0.002)
    for sx in (-1, 1):
        bm_box(f"{name}_短边端壁_{sx}", coll, (sx * (L / 2 - wall / 2), 0, H / 2 + 0.008),
               (wall, W - 2 * wall - 0.001, H - 0.016), tray_mat, parent=root, bevel=0.002)

    # White cushioned EVA 4x5 pocket divider grid!
    for ix in range(1, 5):
        gx = -L / 2 + ix * (L / 5.0)
        bm_box(f"{name}_横隔筋_{ix}", coll, (gx, 0, 0.026), (0.004, W - 0.024, 0.020),
               mats["silicone_pad"], parent=root, bevel=0.0008)
    for iy in range(1, 4):
        gy = -W / 2 + iy * (W / 4.0)
        bm_box(f"{name}_纵隔筋_{iy}", coll, (0, gy, 0.026), (L - 0.024, 0.004, 0.020),
               mats["silicone_pad"], parent=root, bevel=0.0008)

    rng = random.Random(seed)
    xs = np.linspace(-0.132, 0.132, 5)
    ys = np.linspace(-0.096, 0.096, 4)
    fruits = []
    idx = 0
    for ix, ox in enumerate(xs):
        for iy, oy in enumerate(ys):
            if idx >= fill_count:
                break
            # Realistic 39..59 mm diameter variation (r = 0.0195..0.0295 m)!
            r_f = rng.uniform(0.0205, 0.0285)
            o = make_realistic_orange(f"{name}_蜜柑_{idx+1}", coll, (float(ox), float(oy), 0.016 + r_f * 0.88),
                                      r_f, mats["citrus_good"], mats["calyx_stem"], parent=root, with_stem=True)
            fruits.append(o)
            idx += 1
    return root, fruits


def build_tray_packing_cart_v4(coll, mats):
    root = make_empty("V4_履带式连续排托接货车", coll, (0, 0, 0), size=0.05)

    # A. Tracked Undercarriage (identical proven zero-interference geometry)
    x_front, z_front, r_front = -0.235, 0.088, 0.074
    x_rear, z_rear, r_rear = 0.535, 0.088, 0.078
    for sy in (-1, 1):
        side_p = make_empty(f"履带台车_{sy}", coll, (0, sy * 0.258, 0), parent=root)
        bm_box("台车纵梁", coll, (0.15, 0, 0.084), (0.74, 0.044, 0.056), mats["alu_dark"], parent=side_p, bevel=0.003)
        bm_box("防泥折弯护罩", coll, (0.15, sy * 0.036, 0.132), (0.79, 0.008, 0.036), mats["agri_teal"], parent=side_p, bevel=0.002)
        bm_cyl("前诱导轮", coll, (x_front, 0, z_front), r_front - 0.008, 0.064, mats["alu_cnc"], parent=side_p, axis="Y", segs=24)
        build_toothed_sprocket("后12齿链轮", coll, (x_rear, 0, z_rear), r_rear - 0.010, 0.062, 12, mats["safety_orange"], parent=side_p)
        for bx in np.linspace(-0.10, 0.38, 4):
            bm_cyl("支重轮", coll, (float(bx), 0, 0.048), 0.036, 0.052, mats["alu_cnc"], parent=side_p, axis="Y", segs=20)
        build_continuous_rubber_track(f"橡胶履带_{sy}", coll, x_front, z_front, r_front, x_rear, z_rear, r_rear,
                                      0.086, 0.012, mats["rubber_track"], parent=side_p)

    bm_box("主车体机箱", coll, (0.16, 0, 0.118), (0.84, 0.436, 0.082), mats["agri_teal"], parent=root, bevel=0.004)
    bm_box("前视双目AprilTag导航相机", coll, (-0.265, 0.0, 0.168), (0.034, 0.096, 0.028), mats["carbon"], parent=root, bevel=0.002)

    # Signal Stack Light with controllable Red/Amber Alarm vs Green OK!
    bm_cyl("灯塔立杆", coll, (0.555, 0.185, 0.245), 0.006, 0.160, mats["alu_steel"], parent=root)
    lamp_green = bm_cyl("信号灯_绿_正常", coll, (0.555, 0.185, 0.335), 0.015, 0.024, mats["led_green"], parent=root)
    lamp_alarm = bm_cyl("信号灯_红黄_超差告警", coll, (0.555, 0.185, 0.365), 0.017, 0.028, mats["safety_orange"], parent=root)

    # B. Independently Floating 4-Bar Height-Compensating Receiving Tongue!
    tongue_piv = make_empty("独立浮动补偿高度差接料舌铰点", coll, (-0.345, 0.0, 0.072), parent=root)
    for sy in (-1, 1):
        bm_box(f"平行四连杆浮动臂上_{sy}", coll, (-0.085, sy * 0.115, 0.004), (0.190, 0.008, 0.012),
               mats["alu_steel"], parent=tongue_piv, bevel=0.001)
        bm_box(f"平行四连杆浮动臂下_{sy}", coll, (-0.085, sy * 0.115, -0.016), (0.190, 0.008, 0.012),
               mats["alu_dark"], parent=tongue_piv, bevel=0.001)
        bm_cyl(f"前端自适应贴合尼龙滚轮_{sy}", coll, (-0.215, sy * 0.125, 0.022), 0.014, 0.014,
               mats["agri_white"], parent=tongue_piv, axis="Y", segs=16)
        bm_box(f"浮动接料舌软侧挡_{sy}", coll, (-0.145, sy * 0.118, 0.018), (0.245, 0.008, 0.030),
               mats["eva_pad"], parent=tongue_piv, rot=(sy * 0.28, 0, 0), bevel=0.002)
    bm_box("浮动接料舌EVA底板", coll, (-0.145, 0.0, 0.002), (0.255, 0.220, 0.008),
           mats["eva_pad"], parent=tongue_piv, bevel=0.002)

    # C. 65mm Width-Limiting Singulator Belt + Rotating 6-Blade Star-Wheel Single-Fruit Escapement!
    elev_p0 = Vector((-0.375, 0.0, 0.074))
    elev_p1 = Vector((-0.075, 0.0, 0.295))
    elev_vec = elev_p1 - elev_p0
    elev_pitch = -math.atan2(elev_vec.z, elev_vec.x)
    elev_nrm = Vector((-elev_vec.normalized().z, 0.0, elev_vec.normalized().x))
    bm_box("65mm限宽单列提升带", coll, tuple(0.5 * (elev_p0 + elev_p1)), (elev_vec.length, 0.068, 0.010),
           mats["pu_belt"], parent=root, rot=(0, elev_pitch, 0), bevel=0.0015)
    for sy in (-1, 1):
        bm_box(f"65mm限宽导栏_{sy}", coll, tuple(0.5 * (elev_p0 + elev_p1) + elev_nrm * 0.022 + Vector((0, sy * 0.036, 0))),
               (elev_vec.length + 0.02, 0.006, 0.038), mats["agri_white"], parent=root, rot=(0, elev_pitch, 0), bevel=0.0015)

    brush_c = elev_p0.lerp(elev_p1, 0.48) + elev_nrm * 0.076
    brush = build_bristle_brush_roller("清叶毛刷辊", coll, tuple(brush_c), 0.012, 0.026, 0.066, mats, parent=root)

    # Star-Wheel Single-Fruit Escapement at belt top (-0.045, 0, 0.308)
    star_piv = make_empty("星轮逐果放行器", coll, (-0.045, 0.0, 0.322), parent=root)
    bm_cyl("星轮转轴", coll, (0, 0, 0), 0.010, 0.072, mats["alu_steel"], parent=star_piv, axis="Y", segs=16)
    for bi in range(6):
        ang = bi * math.tau / 6.0
        bm_box(f"柔性拨果星叶_{bi}", coll, (0.022 * math.cos(ang), 0, 0.022 * math.sin(ang)),
               (0.032, 0.056, 0.005), mats["safety_orange"], parent=star_piv, rot=(0, -ang, 0), bevel=0.001)

    # D. Dual 4x5 = 20-Pocket Molded Trays on Powered Stainless Roller Deck!
    deck_z = 0.174
    for rx in np.linspace(-0.02, 0.68, 13):
        bm_cyl("排托移载滚筒", coll, (float(rx), 0, deck_z), 0.013, 0.310, mats["alu_steel"], parent=root, axis="Y", segs=20)

    # Distributed soft chute indexing across front tray pockets
    chute = make_empty("摆动布果软溜槽", coll, (0.055, 0.0, 0.285), parent=root)
    bm_box("柔顺导果滑槽", coll, (0.045, 0.0, -0.012), (0.125, 0.072, 0.018),
           mats["silicone_pad"], parent=chute, rot=(0, 0.18, 0), bevel=0.002)

    tray_front, _ = build_20pocket_molded_tray("前工位_当前排托20格盘", coll, root,
                                               (0.155, 0.0, deck_z + 0.013), mats["crate_green"], mats, fill_count=14, seed=11)
    tray_rear, _ = build_20pocket_molded_tray("后工位_满载20格果托", coll, root,
                                              (0.535, 0.0, deck_z + 0.013), mats["crate_orange"], mats, fill_count=20, seed=22)

    return {
        "root": root,
        "tongue": tongue_piv,
        "brush": brush,
        "star": star_piv,
        "chute": chute,
        "tray_front": tray_front,
        "tray_rear": tray_rear,
        "lamp_green": lamp_green,
        "lamp_alarm": lamp_alarm,
        "elev_p0": elev_p0,
        "elev_p1": elev_p1,
        "elev_nrm": elev_nrm,
        "deck_z": deck_z,
    }


def build_headland_checkweigh_seal_station_v4(coll, mats, location=(2.65, -0.86, 0.0)):
    st = make_empty("V4_田头整托检重封箱与空托回收站", coll, location, size=0.06)
    bm_box("田头混凝土地台", coll, (0, 0.16, 0.008), (1.68, 1.32, 0.016), mats["sheet_grey"], parent=st, bevel=0.003)

    deck_z = 0.174
    for lx in (-0.64, 0.64):
        for ly in (-0.30, 0.24):
            bm_box("立柱", coll, (lx, ly, 0.50), (0.042, 0.042, 0.96), mats["alu_cnc"], parent=st, bevel=0.002)

    bm_box("站台滚筒主梁", coll, (0, -0.03, deck_z - 0.022), (1.32, 0.56, 0.034), mats["agri_green"], parent=st, bevel=0.003)
    for rx in np.linspace(-0.56, 0.56, 15):
        bm_cyl("站台动力滚筒", coll, (float(rx), -0.03, deck_z), 0.014, 0.50, mats["alu_steel"], parent=st, axis="Y", segs=20)

    # 1. Digital Load-Cell Checkweigher Platform at X = 0.02 + Weigh Display Tower ("1.84 kg PASS")
    bm_box("高精度称重传感器台面", coll, (0.02, -0.03, deck_z + 0.016), (0.38, 0.31, 0.012),
           mats["alu_cnc"], parent=st, bevel=0.002)
    bm_cyl("检重仪表立杆", coll, (0.02, -0.32, 0.36), 0.010, 0.38, mats["alu_steel"], parent=st)
    bm_box("检重仪表头", coll, (0.02, -0.32, 0.56), (0.14, 0.04, 0.09), mats["alu_dark"], parent=st, bevel=0.002)
    bm_box("检重合格绿屏", coll, (0.02, -0.342, 0.56), (0.11, 0.004, 0.045), mats["led_green"], parent=st)

    # 2. Automatic Carton Lid & Strapping Sealer Arch at X = 0.42!
    bm_box("自动封箱机门架左", coll, (0.42, -0.28, 0.36), (0.08, 0.035, 0.36), mats["agri_white"], parent=st, bevel=0.002)
    bm_box("自动封箱机门架右", coll, (0.42,  0.22, 0.36), (0.08, 0.035, 0.36), mats["agri_white"], parent=st, bevel=0.002)
    bm_box("自动压盖打包横梁", coll, (0.42, -0.03, 0.53), (0.10, 0.54, 0.045), mats["safety_orange"], parent=st, bevel=0.002)
    # Sealed Carton Box on outbound side + Full 20-pocket tray on checkweigher!
    tray_weigh, _ = build_20pocket_molded_tray("站台_检重工位满托", coll, st,
                                               (0.02, -0.03, deck_z + 0.024), mats["crate_orange"], mats, fill_count=20, seed=33)
    bm_box("已封箱贴标成品蜜柑箱", coll, (0.44, -0.03, deck_z + 0.068), (0.37, 0.30, 0.105),
           mats["eva_pad"], parent=st, bevel=0.003)
    bm_box("打包塑钢带_1", coll, (0.36, -0.03, deck_z + 0.068), (0.010, 0.306, 0.109), mats["agri_white"], parent=st)
    bm_box("打包塑钢带_2", coll, (0.52, -0.03, deck_z + 0.068), (0.010, 0.306, 0.109), mats["agri_white"], parent=st)

    # 3. Empty-Tray Recycling & Auto-Dispensing Stack Magazine at X = -0.42!
    for kz in range(3):
        build_20pocket_molded_tray(f"空托回收补给栈_{kz+1}", coll, st,
                                   (-0.42, -0.03, deck_z + 0.015 + kz * 0.052), mats["crate_green"], mats, fill_count=0)

    # Solar PV roof
    roof = make_empty("光伏顶棚", coll, (0, -0.03, 1.00), parent=st)
    roof.rotation_euler = (0.20, 0, 0)
    bm_box("光伏铝框", coll, (0, 0, 0), (1.46, 0.86, 0.024), mats["alu_cnc"], parent=roof, bevel=0.002)
    bm_pv = bmesh.new()
    bmesh.ops.create_grid(bm_pv, x_segments=1, y_segments=1, size=0.5)
    for v in bm_pv.verts:
        v.co.x *= 1.40
        v.co.y *= 0.80
    uv_pv = bm_pv.loops.layers.uv.new("UVMap")
    for f in bm_pv.faces:
        for lp in f.loops:
            lp[uv_pv].uv = (lp.vert.co.x / 1.40 + 0.5, lp.vert.co.y / 0.80 + 0.5)
    new_mesh_obj("单晶硅面板", bm_pv, coll, mats["solar_pv"], parent=roof, loc=(0, 0, 0.014))
    return st


# ==============================================================================
# 3. MODE A: RENDER 3-ROVER LIFT COMPARISON (+0 / +200 / +300 mm)
# ==============================================================================
def run_lift_comparison_still():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    mats = build_v3_materials(V3_DIR / "textures_v3")
    c_main = collection("P1_升降高度三工况对照")
    c_cam = collection("P1_灯光相机")

    # Simple flat orchard comparison floor
    bm_box("对照试验台地面", c_main, (0.0, 0.15, -0.01), (3.4, 2.4, 0.02), mats["grass"], bevel=0.002)

    specs = [
        ("工况A_原高0mm",   -0.95, 0.00, 0.94, mats["alu_cnc"]),
        ("工况B_抬升200mm",  0.00, 0.20, 1.14, mats["blue_benchmark"]),
        ("工况C_抬升300mm",  0.95, 0.30, 1.25, mats["safety_orange"]),
    ]
    for title, x0, lift_m, z_target, col_pole in specs:
        rv = build_rover_v4(c_main, mats, prefix=title, base_xy=(x0, 0.0))
        rv["lift"].location = (0.0, 0.0, lift_m)
        # Set flat suspension pose
        for side in ("near", "far"):
            links, _ = closure(0.0, 0.0)
            controls, origins = rv["rigs"][side]
            for gname, (ctr, ang) in links.items():
                controls[gname].location = (float(ctr[0]), origins[gname].y, float(ctr[1]))
                controls[gname].rotation_euler = (0.0, -float(ang), 0.0)

        # Target calibration pole + mandarin at d_J0 = 0.50 m (+Y = 0.50 m, X = x0 - 0.138 m, Z = z_target)
        fx, fy, fz = x0 - 0.138, 0.50, z_target
        bm_cyl(f"{title}_标高立杆", c_main, (fx, fy + 0.06, fz / 2), 0.008, fz, col_pole, segs=16)
        bm_box(f"{title}_高度标尺横臂", c_main, (fx, fy + 0.03, fz), (0.016, 0.06, 0.012), col_pole)
        make_realistic_orange(f"{title}_目标蜜柑", c_main, (fx, fy, fz), 0.025, mats["citrus_good"], mats["calyx_stem"], with_stem=True)

        # Solve 6-DOF arm reaching (fx - x0, fy, fz - lift_m) horizontally along +Y!
        q_reach = solve_ik6_v4(np.array([-0.138, fy, fz - lift_m]), np.array([0.0, 1.0, 0.0]),
                               np.array([-90.0, -58.0, 72.0, 0.0, -15.0, 0.0]))
        for ji, jobj in enumerate(rv["joints"]):
            jobj.rotation_mode = "AXIS_ANGLE"
            jobj.rotation_axis_angle = (math.radians(float(q_reach[ji])), *Vector(J6_AXES[ji]).normalized())

    setup_lighting_v3(scene, c_cam, samples=36)
    cam = add_cam("Cam_LiftCompare", c_cam, (-0.15, -2.35, 1.08), (0.0, 0.18, 0.62), lens=32)
    scene.camera = cam
    scene.render.resolution_x = 1920
    scene.render.resolution_y = 1080
    KF_DIR.mkdir(parents=True, exist_ok=True)
    out_f = KF_DIR / "kf_01_lift_comparison_0_200_300mm.png"
    scene.render.filepath = str(out_f)
    bpy.ops.render.render(write_still=True)
    print("Rendered kf_01:", out_f)


# ==============================================================================
# 4. MODE B: FULL WORKFLOW WITH DOCKING FAILURE -> GATE LOCK -> RELOCALIZE -> RESUME
# ==============================================================================
def run_workflow_scene_and_stills():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.frame_start = 1
    scene.frame_end = LAST_F
    scene.render.fps = FPS

    mats = build_v3_materials(V3_DIR / "textures_v3")
    c_orch = collection("01_果园地形与挂果树冠")
    c_rov = collection("02_主车V4_升降与喇叭滚轮导向")
    c_cart = collection("03_履带排托车V4_浮动舌与星轮放行")
    c_sta = collection("04_田头检重封箱回收站V4")
    c_cam = collection("05_灯光与多机位镜头")

    orchard = build_orchard_v3(c_orch, mats)
    # Raise hero target fruit to Z = 0.875 m (+200mm lift demonstration!)
    high_target = Vector((-0.545, 0.185, 0.865))
    orchard["hero_fruit"].location = tuple(high_target)
    orchard["stem"].hide_render = True
    orchard["stem"].hide_viewport = True

    rover = build_rover_v4(c_rov, mats, prefix="主车V4", base_xy=(0.0, 0.0))
    cart = build_tray_packing_cart_v4(c_cart, mats)
    station = build_headland_checkweigh_seal_station_v4(c_sta, mats, location=(2.65, -0.86, 0.0))

    # --- A. Animate Rover Rough Traverse (1..36) -> Park + Lift +200mm (38..54) -> Pick -> Lower 0mm (102..114) ---
    seed6 = np.zeros(6)
    steer_ax = Vector(STEER_AXIS).normalized()
    for f in range(1, LAST_F + 1):
        xr = 0.62 * (1.0 - ease((f - 1) / 35.0)) if f <= 36 else 0.0

        def res6(q):
            pitch, aL, bL, bR, zL, zR = q
            lL, _ = closure(aL, bL)
            lR, _ = closure(-aL, bR)
            cL = {k: turn(pos, pitch) + np.array([xr, 0.0]) for k, pos in wheel_centers(lL).items()}
            cR = {k: turn(pos, pitch) + np.array([xr, 0.0]) for k, pos in wheel_centers(lR).items()}
            gL = [pos[1] + zL - wheel_sup(pos[0], k, BUMPS_L) for k, pos in cL.items()]
            gR = [pos[1] + zR - wheel_sup(pos[0], k, BUMPS_R) for k, pos in cR.items()]
            return np.array(gL + gR) * 1000.0

        seed6 = least_squares(res6, seed6, bounds=([-0.3, -0.4, -0.5, -0.5, -0.12, -0.12],
                                                   [ 0.3,  0.4,  0.5,  0.5,  0.12,  0.12])).x
        pitch, aL, bL, bR, zL, zR = seed6
        frame_key(rover["root"], "location", f, (xr, 0.0, 0.5 * (zL + zR)))
        frame_key(rover["root"], "rotation_euler", f, (-math.atan2(zL - zR, 0.488), -pitch, 0.0))
        for side, (a_s, b_s) in (("near", (aL, bL)), ("far", (-aL, bR))):
            links, _ = closure(a_s, b_s)
            controls, origins = rover["rigs"][side]
            for gname, (ctr, ang) in links.items():
                frame_key(controls[gname], "location", f, (float(ctr[0]), origins[gname].y, float(ctr[1])))
                frame_key(controls[gname], "rotation_euler", f, (0.0, -float(ang), 0.0))
            for sname in ("left", "right"):
                frame_key(controls[sname + "_yaw"], "rotation_axis_angle", f, (shaft_angle(side), *steer_ax))

    # Lift stage: 0 mm (1..38) -> +200 mm (52..98) -> back to 0 mm (112..300)
    for f, lz in [(1, 0.0), (38, 0.0), (52, 0.20), (98, 0.20), (112, 0.0), (LAST_F, 0.0)]:
        frame_key(rover["lift"], "location", f, (0.0, 0.0, lz))

    # 6-DOF Arm picking at +200mm lift (target in lift-local coordinates has Z - 0.20m!)
    bpy.context.scene.frame_set(55)
    bpy.context.view_layer.update()
    tgt_lift_local = np.array(rover["lift"].matrix_world.inverted() @ high_target)
    az = math.radians(180.0 - 24.0)
    app_d = np.array([math.cos(az), math.sin(az), -0.03])
    app_d /= np.linalg.norm(app_d)

    q_stowed = np.array([0.0, -22.0, 32.0, 0.0, -10.0, 0.0])
    q_pre = solve_ik6_v4(tgt_lift_local - app_d * 0.13, app_d, q_stowed, 0.0)
    q_pick = solve_ik6_v4(tgt_lift_local, app_d, q_pre, 0.0)
    q_tw = solve_ik6_v4(tgt_lift_local + np.array([0.015, -0.008, -0.015]), app_d, q_pick, 180.0)
    d_drop = rot_mat(np.array([0., 0., 1.]), 175.0) @ np.array([-math.cos(math.radians(70.0)), 0., -math.sin(math.radians(70.0))])
    q_via = solve_ik6_v4(np.array([0.02, -0.28, 0.62]), np.array([0.2, -0.8, -0.4]), q_tw, 90.0)
    q_bin = solve_ik6_v4(np.array([0.250, -0.008, 0.500]), d_drop, q_via, 92.0)
    q_park = solve_ik6_v4(np.array([0.205, -0.085, 0.560]), d_drop, q_bin, 70.0)

    for ji, jobj in enumerate(rover["joints"]):
        jobj.rotation_mode = "AXIS_ANGLE"
        ax_v = Vector(J6_AXES[ji]).normalized()
        for f, qv in [(1, q_stowed), (42, q_stowed), (58, q_pre), (68, q_pick), (78, q_tw),
                      (90, q_via), (104, q_bin), (114, q_park), (LAST_F, q_park)]:
            frame_key(jobj, "rotation_axis_angle", f, (math.radians(float(qv[ji])), *ax_v))

    slide = Vector(RAIL_DIR)
    for f, st in [(1, 0.022), (58, 0.028), (68, 0.011), (103, 0.011), (107, 0.028), (118, 0.018), (LAST_F, 0.018)]:
        frame_key(rover["high"], "location", f, slide * st)
        frame_key(rover["low"], "location", f, -slide * st)

    hero = orchard["hero_fruit"]
    frame_key(hero, "location", 1, high_target)
    frame_key(hero, "location", 68, high_target)
    for f in range(69, 105):
        scene.frame_set(f)
        bpy.context.view_layer.update()
        frame_key(hero, "location", f, rover["grip_tcp"].matrix_world.translation.copy())
    for f, bp in [(109, (0.26, 0.0, 0.34)), (116, (0.28, 0.01, 0.21)), (LAST_F, (0.28, 0.01, 0.21))]:
        frame_key(hero, "location", f, Vector(bp))

    # --- B. Cart Trajectory WITH INJECTED DOCKING FAILURE (f=138: dy=+92.4mm, yaw=+7.8deg) -> BACKOFF -> RE-DOCK! ---
    # Key stages:
    #   f=1..108: Standby at X=1.88, Y=0.0
    #   f=108..136: Attempt 1 approaches to X=0.985, slipping off-center to Y=+0.0924 m (+92.4mm!), yaw=+7.8 deg!
    #   f=136..148: Pauses in ABORT state! Gate stays 0.0 deg LOCKED, Red/Amber alarm ON!
    #   f=148..164: Backs off to X=1.46, steering back onto centerline Y=0.0!
    #   f=164..182: Attempt 2 guided cleanly between flared bumper rollers to X=0.935, Y=+0.009 m (+9.2mm!), yaw=-1.2 deg!
    #   f=182..236: Docked unloading & 20-pocket tray filling!
    #   f=238..282: Drives to Headland Checkweigh & Seal Station at X=2.38, Y=0.0!
    cart_wps = [
        (1,   1.880, 0.0000,  0.0),
        (108, 1.880, 0.0000,  0.0),
        (135, 0.995, 0.0924,  7.8),  # FAILED DOCK (+92.4mm lateral slip!)
        (147, 0.995, 0.0924,  7.8),  # Interlock hold & alarm
        (163, 1.460, 0.0180, -2.5),  # Back-off 0.47m & relocalize on AprilTag
        (181, 0.935, 0.0092, -1.2),  # Precision re-dock inside ±65mm box!
        (236, 0.935, 0.0092, -1.2),
        (282, 2.380, 0.0000,  0.0),  # Arrives at Headland Checkweigh & Seal Station
        (LAST_F, 2.380, 0.0000, 0.0),
    ]

    def interp_wps(frame_n):
        for i in range(len(cart_wps) - 1):
            f0, x0, y0, psi0 = cart_wps[i]
            f1, x1, y1, psi1 = cart_wps[i + 1]
            if f0 <= frame_n <= f1:
                u = 0.0 if f1 == f0 else ease((frame_n - f0) / (f1 - f0))
                return x0 + (x1 - x0) * u, y0 + (y1 - y0) * u, psi0 + (psi1 - psi0) * u
        return cart_wps[-1][1], cart_wps[-1][2], cart_wps[-1][3]

    for f in range(1, LAST_F + 1):
        cx, cy, cpsi = interp_wps(f)
        zf = 0.5 * (float(track_profile(cx - 0.22, BUMPS_L)) + float(track_profile(cx - 0.22, BUMPS_R)))
        zr = 0.5 * (float(track_profile(cx + 0.50, BUMPS_L)) + float(track_profile(cx + 0.50, BUMPS_R)))
        cpitch = math.atan2(zr - zf, 0.72)
        cz = 0.5 * (zf + zr)
        frame_key(cart["root"], "location", f, (cx, cy, cz))
        frame_key(cart["root"], "rotation_euler", f, (0.0, -cpitch, math.radians(cpsi)))

        # Floating 4-bar tongue pitches automatically to compensate height diff dz!
        tongue_comp = cpitch * 0.85 + (0.04 if 180 <= f <= 236 else 0.0)
        frame_key(cart["tongue"], "rotation_euler", f, (0.0, tongue_comp, 0.0))

        # Spin cleaning brush & star-wheel escapement step-by-step
        frame_key(cart["brush"], "rotation_euler", f, (0.0, -f * 0.26, 0.0))
        frame_key(cart["star"], "rotation_euler", f, (0.0, f * 0.18, 0.0))

        # Alarm vs OK indicator visibility
        is_alarm = (132 <= f <= 165)
        for obj_l, hide_flag in [(cart["lamp_alarm"], not is_alarm), (cart["lamp_green"], is_alarm)]:
            frame_key(obj_l, "hide_render", f, hide_flag)
            frame_key(obj_l, "hide_viewport", f, hide_flag)

    # Safety Interlock Gate: STRICTLY 0.0 deg during failed dock (132..178), opens -82 deg ONLY at 185..230, then closes 0.0 deg!
    bin_up = Vector((-0.2489, 0.0, 0.9686)).normalized()
    rover["gate"].rotation_mode = "AXIS_ANGLE"
    for f, deg in [(1, 0), (138, 0), (182, 0), (189, -82), (226, -82), (234, 0), (LAST_F, 0)]:
        frame_key(rover["gate"], "rotation_axis_angle", f, (math.radians(deg), *bin_up))

    # Animate 6 mandarins singulating through 65mm channel -> star-wheel -> filling empty pockets 15..20 of tray_front!
    ep0, ep1, enrm = cart["elev_p0"], cart["elev_p1"], cart["elev_nrm"]
    xs_p = np.linspace(-0.132, 0.132, 5)
    ys_p = np.linspace(-0.096, 0.096, 4)
    empty_slots = [(float(xs_p[3]), float(ys_p[2])), (float(xs_p[3]), float(ys_p[3])),
                   (float(xs_p[4]), float(ys_p[0])), (float(xs_p[4]), float(ys_p[1])),
                   (float(xs_p[4]), float(ys_p[2])), (float(xs_p[4]), float(ys_p[3]))]

    for i, (sx, sy) in enumerate(empty_slots):
        r_f = 0.0235 + (i % 3) * 0.002
        fo = make_realistic_orange(f"排托动态蜜柑_{i+1}", c_cart, (0, 0, 0), r_f,
                                   mats["citrus_good"], mats["calyx_stem"], parent=cart["root"], with_stem=True)
        t0 = 188 + i * 6
        for f, hd in [(1, True), (t0 - 1, True), (t0, False), (LAST_F, False)]:
            frame_key(fo, "hide_render", f, hd)
            frame_key(fo, "hide_viewport", f, hd)
        pts = [
            (t0,      Vector((-0.48, 0.0, 0.076 + r_f))),
            (t0 + 3,  ep0 + enrm * (0.005 + r_f)),
            (t0 + 11, ep1 + enrm * (0.005 + r_f)),
            (t0 + 14, Vector((-0.03, 0.0, 0.305))),
            (t0 + 17, Vector((0.09, sy * 0.6, 0.275))),
            (t0 + 21, Vector((0.155 + sx, sy, cart["deck_z"] + 0.029 + r_f * 0.88))),
            (LAST_F,  Vector((0.155 + sx, sy, cart["deck_z"] + 0.029 + r_f * 0.88))),
        ]
        for fk, pv in pts:
            if fk <= LAST_F:
                frame_key(fo, "location", fk, tuple(pv))
        if t0 + 16 <= 235:
            frame_key(cart["chute"], "rotation_euler", t0 + 16, (0.0, 0.0, math.atan2(sy, 0.12)))

    setup_lighting_v3(scene, c_cam, samples=38)

    # Render Keyframes kf_02..kf_06 (1920x1080 Cycles OptiX)!
    kf_specs = [
        ("kf_02_rear_bin_brackets_and_flared_rollers.png",
         add_cam("Cam_KF02", c_cam, (0.34, -0.88, 0.44), (0.40, 0.02, 0.19), lens=44), 192),
        ("kf_03_dock_fail_gate_locked_alarm.png",
         add_cam("Cam_KF03", c_cam, (0.55, -1.18, 0.78), (0.62, 0.06, 0.22), lens=38), 140),
        ("kf_04_relocalize_and_floating_tongue_redock.png",
         add_cam("Cam_KF04", c_cam, (0.52, -1.12, 0.72), (0.60, 0.01, 0.20), lens=40), 182),
        ("kf_05_singulated_20pocket_tray_filling.png",
         add_cam("Cam_KF05", c_cam, (0.38, -1.08, 0.68), (1.06, 0.02, 0.25), lens=42), 212),
        ("kf_06_headland_checkweigh_and_box_seal.png",
         add_cam("Cam_KF06", c_cam, (1.18, -2.18, 1.08), (2.58, -0.46, 0.34), lens=32), 288),
    ]
    KF_DIR.mkdir(parents=True, exist_ok=True)
    scene.render.resolution_x = 1920
    scene.render.resolution_y = 1080
    for fname, cam_o, fn in kf_specs:
        scene.frame_set(fn)
        scene.camera = cam_o
        scene.render.filepath = str(KF_DIR / fname)
        bpy.ops.render.render(write_still=True)
        print("Rendered keyframe:", fname)

    # Set up 4-camera timeline director for the 300-frame full workflow video!
    scene.timeline_markers.clear()
    vc1 = add_cam("VC1_越障驻停与升降200mm采摘", c_cam, (-1.08, -1.25, 0.98), (-0.18, 0.08, 0.56), lens=32)
    vc2 = add_cam("VC2_对接超差闭锁与后退重定位", c_cam, (0.38, -1.32, 0.78), (0.68, 0.04, 0.22), lens=35)
    vc3 = add_cam("VC3_开闸限宽星轮20格排托", c_cam, (0.36, -1.14, 0.68), (1.04, 0.01, 0.24), lens=38)
    vc4 = add_cam("VC4_田头整托检重封箱与回写", c_cam, (1.15, -2.22, 1.10), (2.56, -0.45, 0.34), lens=31)
    for nm, cm, fn in [("派单越障与升200mm采摘", vc1, 1), ("对接失败闭锁与重定位", vc2, 112),
                       ("开闸逐果排托", vc3, 184), ("田头检重封箱回写", vc4, 240)]:
        mk = scene.timeline_markers.new(nm, frame=fn)
        mk.camera = cm

    BLEND_V4_DIR.mkdir(parents=True, exist_ok=True)
    scene.camera = vc1
    bpy.ops.wm.save_as_mainfile(filepath=str(BLEND_V4_PATH), compress=True)
    b1 = Path(str(BLEND_V4_PATH) + "1")
    if b1.exists():
        b1.unlink()
    print("Saved V4 .blend:", BLEND_V4_PATH)


# ==============================================================================
# 5. MODE C: RENDER 300 FRAMES + OVERLAY TELEMETRY HUD + ENCODE MP4
# ==============================================================================
HUD_STAGES = [
    (1,   37,  "STAGE 1/7 · 按行派单与主动悬架越障", "Batch: SZ-R02-B01 | 轮地悬空: 0.0mm | 行进收拢高: 612mm", (24, 118, 62)),
    (38,  106, "STAGE 2/7 · 驻停锁止悬架 + 抬升200mm采摘入仓", "O轴电磁销: LOCKED | 基座抬升: +200mm | 目标果高: 1.12m (D=51mm)", (21, 101, 192)),
    (107, 131, "STAGE 3/7 · 采毕回落0mm + 预约呼叫接货车", "升降回落: 0mm | 仓内计数: 20果 | UWB+AprilTag 引导驶入", (55, 71, 79)),
    (132, 148, "STAGE 4/7 [异常触发] · 对接侧滑超差 -> 强制闭锁料门!", "实测 Δy=+92.4mm (>65mm红线!) | 184料门: 0.0°锁死防漏 | 声光告警!", (198, 40, 40)),
    (149, 183, "STAGE 5/7 [自主恢复] · 后退0.48m重定位 + 喇叭滚轮导入", "后退修正航向 -> 二次对准 Δy=+9.2mm, Δψ=-1.2° PASS | 浮动舌贴合!", (230, 110, 0)),
    (184, 237, "STAGE 6/7 · 联锁放行开闸 + 65mm限宽星轮20格排托", "料门:-82° | 星轮逐果放行(1.28s/果) -> 4×5缓冲果托装满 -> 自动关闸!", (27, 94, 32)),
    (238, 300, "STAGE 7/7 · 田头整托接收 · 检重1.84kg · 自动封箱回写", "检重合格(净重1.54kg) -> 自动压盖打带 -> 补给空托 -> 批次数据回写完成!", (13, 71, 161)),
]


def render_hud_video():
    from PIL import Image, ImageDraw, ImageFont
    import imageio_ffmpeg

    raw_dir = BLEND_V4_DIR / "frames_raw"
    hud_dir = BLEND_V4_DIR / "frames_hud"
    if raw_dir.exists():
        shutil.rmtree(raw_dir)
    if hud_dir.exists():
        shutil.rmtree(hud_dir)
    raw_dir.mkdir(parents=True, exist_ok=True)
    hud_dir.mkdir(parents=True, exist_ok=True)

    bpy.ops.wm.open_mainfile(filepath=str(BLEND_V4_PATH))
    scene = bpy.context.scene
    engines = [i.identifier for i in scene.render.bl_rna.properties["engine"].enum_items]
    scene.render.engine = "BLENDER_EEVEE_NEXT" if "BLENDER_EEVEE_NEXT" in engines else "BLENDER_EEVEE"
    if hasattr(scene, "eevee") and hasattr(scene.eevee, "taa_render_samples"):
        scene.eevee.taa_render_samples = 24
    scene.render.resolution_x = 1280
    scene.render.resolution_y = 720
    scene.render.image_settings.file_format = "PNG"
    scene.render.filepath = str(raw_dir / "frame_")
    bpy.ops.render.render(animation=True)

    font_p = Path(r"C:\Windows\Fonts\msyhbd.ttc")
    if not font_p.exists():
        font_p = Path(r"C:\Windows\Fonts\simhei.ttf")
    f_title = ImageFont.truetype(str(font_p), 22)
    f_sub = ImageFont.truetype(str(font_p), 16)

    for fn in range(1, LAST_F + 1):
        in_p = raw_dir / f"frame_{fn:04d}.png"
        img = Image.open(in_p).convert("RGBA")
        overlay = Image.new("RGBA", img.size, (0, 0, 0, 0))
        dr = ImageDraw.Draw(overlay)

        title_s, sub_s, badge_col = HUD_STAGES[-1][2], HUD_STAGES[-1][3], HUD_STAGES[-1][4]
        for f0, f1, ts, ss, bc in HUD_STAGES:
            if f0 <= fn <= f1:
                title_s, sub_s, badge_col = ts, ss, bc
                break

        dr.rounded_rectangle((18, 16, 825, 88), radius=10, fill=(15, 23, 30, 198))
        dr.rounded_rectangle((26, 24, 34, 80), radius=3, fill=(*badge_col, 255))
        dr.text((46, 23), title_s, font=f_title, fill=(255, 255, 255, 255))
        dr.text((46, 54), f"[Frame {fn:03d}/300]  {sub_s}", font=f_sub, fill=(215, 232, 245, 255))

        out_img = Image.alpha_composite(img, overlay).convert("RGB")
        out_img.save(hud_dir / f"frame_{fn:04d}.png")

    mp4_out = OUT_P2 / "full_workflow_with_docking_recovery.mp4"
    ffmpeg_exe = imageio_ffmpeg.get_ffmpeg_exe()
    subprocess.run([
        ffmpeg_exe, "-y", "-framerate", str(FPS),
        "-i", str(hud_dir / "frame_%04d.png"),
        "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", "-preset", "medium",
        str(mp4_out),
    ], check=True)
    shutil.rmtree(raw_dir, ignore_errors=True)
    shutil.rmtree(hud_dir, ignore_errors=True)
    print("Encoded HUD workflow video:", mp4_out, "Size MB:", round(mp4_out.stat().st_size / 1048576, 2))


def main():
    mode = sys.argv[sys.argv.index("--") + 1] if "--" in sys.argv else "all"
    if mode in ("lift_comparison", "all"):
        run_lift_comparison_still()
    if mode in ("workflow_stills", "all"):
        run_workflow_scene_and_stills()
    if mode in ("workflow_video", "all"):
        render_hud_video()


if __name__ == "__main__":
    main()
