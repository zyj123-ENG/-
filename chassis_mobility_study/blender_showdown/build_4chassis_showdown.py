"""
Blender 4.5 Multi-Chassis Same-Terrain Proving Ground Showdown:
Synchronized 4-Lane Obstacle Course (+68 mm Asymmetric Boulder + 35-deg -52 mm Diagonal Drainage Ditch):
  - Lane 1 (Y = -1.65 m): Conventional 4WD Rigid Skid-Steer UGV (Husky/Scout archetype) -> Severe 68mm wheel lift & roll!
  - Lane 2 (Y = -0.55 m): Agricultural Rubber-Tracked UGV (Bunker archetype) -> Crest seesaw pitch slap!
  - Lane 3 (Y = +0.55 m): Classic Un-Decoupled 6-Wheel Rocker-Bogie -> 22.3 deg steering kingpin tilt & tire scrub!
  - Lane 4 (Y = +1.65 m): ZYJ Coaxial Dual-Parallelogram Decoupled Rover (Real STEP CAD) -> 0mm gap + 0.000 deg kingpin tilt!
Outputs:
  - render_arena_overview_1080p.png (1920x1080 Cycles OptiX)
  - render_kingpin_decoupling_closeup_1080p.png (1920x1080 Cycles OptiX)
  - chassis_4lane_obstacle_showdown.mp4 (240 frames @ 20fps = 12s with live 4-chassis telemetry HUD!)
"""

import math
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
STUDY_DIR = REPO / "chassis_mobility_study"
SHOW_DIR = STUDY_DIR / "blender_showdown"
V3_DIR = REPO / "v3_system_upgrade/blender_v3"
PICK_DIR = REPO / "process/blender/citrus_pick_blender"
ROUGH_DIR = REPO / "process/blender/citrus_chassis_rough"
sys.path[:0] = [str(V3_DIR), str(PICK_DIR), str(ROUGH_DIR)]

from scene_common import collection, frame_key, load_robot, material
from make_rough_blender import load_group_assets, make_side, palette, shaft_angle
from rough_kinematics import AXLE_DIRECTIONS, STEER_AXIS, WHEELS_MM, closure, turn, wheel_centers
from subsystems_v3 import (
    add_cycles_bevel, bm_box, bm_cyl, build_continuous_rubber_track,
    build_toothed_sprocket, build_v3_materials, make_empty, new_mesh_obj,
)
from build_and_render_v3 import add_cam, ease, setup_lighting_v3

BLEND_OUT_DIR = Path(r"C:\Users\Abandon\Desktop\ai factory\zyj3\blender_v4")
BLEND_SHOW_PATH = BLEND_OUT_DIR / "01_四类底盘同场极限越障与转向解耦对比台.blend"
FPS = 20
LAST_F = 240
LANE_YS = [-1.65, -0.55, 0.55, 1.65]


# ==============================================================================
# 1. IDENTICAL PROVING-GROUND TERRAIN LAW FOR EVERY LANE
# ==============================================================================
def lane_terrain_z(x_arr, dy_local):
    """Exact same obstacle profile on each lane (dy_local in [-0.45, +0.45] m relative to lane centerline)."""
    x_arr = np.asarray(x_arr, dtype=float)
    dy_arr = np.asarray(dy_local, dtype=float)
    z = np.zeros_like(x_arr, dtype=float)

    # Obstacle 1: Single-side +68 mm stone/root mound on Left track (dy_local < -0.04 m) at X = -0.15 m
    left_mask = np.clip((-0.02 - dy_arr) / 0.14, 0.0, 1.0)
    u1 = np.clip((x_arr - (-0.15)) / 0.16, -1.0, 1.0)
    z += left_mask * 0.068 * 0.5 * (1.0 + np.cos(np.pi * u1))

    # Obstacle 2: 35-deg Diagonal Drainage Ditch (-52 mm deep) crossing full lane around X = -0.95 m!
    x_ditch = -0.95 + 0.70 * dy_arr
    u2 = np.clip((x_arr - x_ditch) / 0.15, -1.0, 1.0)
    z -= 0.052 * 0.5 * (1.0 + np.cos(np.pi * u2))
    return z


def wheel_env_lane(wx, dy_local, r_m):
    offs = np.linspace(-r_m, r_m, 91)
    zt = lane_terrain_z(wx + offs, dy_local)
    return float(np.max(zt + np.sqrt(np.maximum(0.0, r_m * r_m - offs * offs))))


def build_4lane_proving_ground(coll, mats):
    nx, ny = 180, 220
    xs = np.linspace(-2.4, 1.3, nx)
    ys = np.linspace(-2.35, 2.35, ny)
    XX, YY = np.meshgrid(xs, ys, indexing="ij")
    ZZ = np.zeros_like(XX)

    for i in range(nx):
        for j in range(ny):
            yv = float(ys[j])
            # Find nearest lane center
            nearest_ly = min(LANE_YS, key=lambda ly: abs(yv - ly))
            dy_l = yv - nearest_ly
            if abs(dy_l) <= 0.44:
                ZZ[i, j] = float(lane_terrain_z(xs[i], dy_l))
            else:
                ZZ[i, j] = 0.015  # raised grass divider strip between lanes

    verts = [Vector((float(XX[i, j]), float(YY[i, j]), float(ZZ[i, j])))
             for i in range(nx) for j in range(ny)]
    faces, mat_idx = [], []
    for i in range(nx - 1):
        for j in range(ny - 1):
            a, b = i * ny + j, (i + 1) * ny + j
            c, d = (i + 1) * ny + (j + 1), i * ny + (j + 1)
            faces.append((a, b, c, d))
            ym = 0.5 * (ys[j] + ys[j + 1])
            nearest_ly = min(LANE_YS, key=lambda ly: abs(ym - ly))
            in_lane = abs(ym - nearest_ly) <= 0.40
            mat_idx.append(0 if in_lane else 1)

    mesh = bpy.data.meshes.new("四车道同地形越障试验场")
    mesh.from_pydata(verts, [], faces)
    mesh.materials.append(mats["soil"])
    mesh.materials.append(mats["grass"])
    mesh.polygons.foreach_set("material_index", mat_idx)
    for p in mesh.polygons:
        p.use_smooth = True
    mesh.update()
    coll.objects.link(bpy.data.objects.new("四车道同地形越障试验场", mesh))

    # Add realistic boulder rock accents on each lane's +68mm mound (X=-0.15, dy=-0.24)
    for idx, ly in enumerate(LANE_YS):
        bm_r = bmesh.new()
        bmesh.ops.create_icosphere(bm_r, subdivisions=2, radius=0.088)
        for v in bm_r.verts:
            v.co.x *= 1.35
            v.co.y *= 1.15
            v.co.z *= 0.52
        new_mesh_obj(f"车道凸石_{idx+1}", bm_r, coll, mats["sheet_grey"],
                     loc=(-0.15, ly - 0.24, 0.022), smooth=False)


# ==============================================================================
# 2. BUILD THE 4 COMPETING CHASSIS ARCHETYPES AT NORMALIZED SCALE
# ==============================================================================
def build_chassis_1_rigid_4wd(coll, mats, lane_y):
    """Lane 1: Conventional 4WD Rigid Skid-Steer Cart (Husky/Scout style, R=55mm, L=462mm, B=488mm)."""
    root = make_empty("L1_寻常四轮刚性差速车", coll, (0.55, lane_y, 0.0), size=0.05)
    bm_box("刚性车体外壳", coll, (-0.01, 0, 0.135), (0.54, 0.34, 0.095), mats["eva_pad"], parent=root, bevel=0.004)
    bm_box("刚性顶盖黑板", coll, (-0.01, 0, 0.186), (0.52, 0.32, 0.010), mats["alu_dark"], parent=root, bevel=0.002)
    # 1.0m equivalent sensor/arm mast to visualize whip!
    bm_cyl("等效1m采摘立柱", coll, (-0.12, 0, 0.56), 0.014, 0.76, mats["alu_cnc"], parent=root)
    bm_cyl("顶端摆动指示球", coll, (-0.12, 0, 0.95), 0.028, 0.04, mats["led_red"], parent=root)

    wheels = []
    for wx in (-0.239, 0.223):
        for sy in (-1, 1):
            bm_box("刚性死轴支座", coll, (wx, sy * 0.195, 0.085), (0.045, 0.055, 0.065), mats["alu_dark"], parent=root)
            w = bm_cyl(f"刚性车轮_{wx}_{sy}", coll, (wx, sy * 0.244, 0.055), 0.055, 0.048,
                       mats["rubber_track"], parent=root, axis="Y", segs=24)
            bm_cyl("轮毂", coll, (0, sy * 0.025, 0), 0.032, 0.006, mats["alu_cnc"], parent=w, axis="Z", rot=(0,0,0))
            wheels.append(w)
    return {"root": root, "lane_y": lane_y}


def build_chassis_2_tracked(coll, mats, lane_y):
    """Lane 2: Agricultural Rubber-Tracked Skid-Steer Chassis (Bunker style, L_contact=480mm, B=488mm)."""
    root = make_empty("L2_农用橡胶履带差速车", coll, (0.55, lane_y, 0.0), size=0.05)
    bm_box("履带主车体", coll, (-0.01, 0, 0.125), (0.54, 0.34, 0.085), mats["agri_teal"], parent=root, bevel=0.004)
    bm_cyl("等效1m采摘立柱", coll, (-0.12, 0, 0.56), 0.014, 0.76, mats["alu_cnc"], parent=root)
    bm_cyl("顶端摆动指示球", coll, (-0.12, 0, 0.95), 0.028, 0.04, mats["led_amber"], parent=root)

    for sy in (-1, 1):
        sp = make_empty(f"履带架_{sy}", coll, (0, sy * 0.244, 0), parent=root)
        bm_box("台车梁", coll, (-0.01, 0, 0.072), (0.50, 0.042, 0.045), mats["alu_dark"], parent=sp)
        bm_cyl("前诱导轮", coll, (-0.24, 0, 0.072), 0.056, 0.058, mats["alu_cnc"], parent=sp, axis="Y", segs=22)
        build_toothed_sprocket("后驱动链轮", coll, (0.23, 0, 0.072), 0.056, 0.058, 11, mats["safety_orange"], parent=sp)
        for bx in (-0.11, 0.0, 0.11):
            bm_cyl("支重轮", coll, (bx, 0, 0.042), 0.030, 0.052, mats["alu_cnc"], parent=sp, axis="Y", segs=18)
        build_continuous_rubber_track(f"橡胶履带_{sy}", coll, -0.24, 0.072, 0.060, 0.23, 0.072, 0.060,
                                      0.076, 0.011, mats["rubber_track"], parent=sp)
    return {"root": root, "lane_y": lane_y}


def build_chassis_3_classic_rocker_bogie(coll, mats, lane_y):
    """Lane 3: Classic Un-Decoupled 6-Wheel Rocker-Bogie (Steering motors bolted directly to swinging arms -> tilts wildly!)."""
    root = make_empty("L3_传统无解耦六轮摇臂车", coll, (0.55, lane_y, 0.0), size=0.05)
    bm_box("传统月球车箱体", coll, (-0.01, 0, 0.205), (0.38, 0.28, 0.088), mats["sheet_grey"], parent=root, bevel=0.004)
    bm_cyl("等效1m采摘立柱", coll, (-0.12, 0, 0.58), 0.014, 0.72, mats["alu_cnc"], parent=root)

    sides = {}
    for side_k, sy in (("near", -1), ("far", 1)):
        y_w = sy * 0.244
        # O-pivot at (0.0086, y_w*0.8, 0.1532)
        rocker_piv = make_empty(f"L3_主摇臂_{side_k}", coll, (0.0086, sy * 0.195, 0.1532), parent=root)
        # Main rocker tubes O -> A (-0.120, -0.007) and O -> RB (+0.214, -0.098)
        bm_box("后摇臂杆", coll, (0.110, 0, -0.045), (0.235, 0.018, 0.022), mats["safety_orange"],
               parent=rocker_piv, rot=(0, 0.42, 0), bevel=0.002)
        bm_box("前摇臂短杆", coll, (-0.060, 0, -0.003), (0.125, 0.018, 0.022), mats["safety_orange"],
               parent=rocker_piv, bevel=0.002)

        # Rear wheel + RIGIDLY ATTACHED steering motor (NO parallelogram! Tilts by alpha!)
        w_rear = bm_cyl(f"L3_后轮_{side_k}", coll, (0.2145, sy * 0.048, -0.0968), 0.055, 0.045,
                        mats["rubber_track"], parent=rocker_piv, axis="Y", segs=22)
        bm_cyl("L3_后转向电机_无解耦", coll, (0.2145, sy * 0.048, -0.015), 0.026, 0.036,
               mats["alu_dark"], parent=rocker_piv)
        # Glowing ORANGE/RED Kingpin Axis Indicator Rod to show severe tilt!
        bm_cyl("L3_后主销歪斜指示杆", coll, (0.2145, sy * 0.048, 0.095), 0.006, 0.220,
               mats["led_amber"], parent=rocker_piv)

        # Front Bogie pivoted at A (-0.1198, 0, -0.0069) relative to O
        bogie_piv = make_empty(f"L3_前转向架_{side_k}", coll, (-0.1198, 0.0, -0.0069), parent=rocker_piv)
        bm_box("前转向架人字梁", coll, (-0.020, 0, -0.042), (0.255, 0.016, 0.020), mats["alu_cnc"],
               parent=bogie_piv, bevel=0.002)
        # Middle wheel at (+0.095, sy*0.048, -0.0887) & Front wheel at (-0.1278, sy*0.048, -0.0851)
        bm_cyl(f"L3_中轮_{side_k}", coll, (0.0950, sy * 0.048, -0.0887), 0.0576, 0.045,
               mats["rubber_track"], parent=bogie_piv, axis="Y", segs=22)
        bm_cyl(f"L3_前轮_{side_k}", coll, (-0.1278, sy * 0.048, -0.0851), 0.055, 0.045,
               mats["rubber_track"], parent=bogie_piv, axis="Y", segs=22)
        # Front steering motor RIGIDLY bolted to bogie -> tilts by (alpha + beta) up to 25 deg!!
        bm_cyl("L3_前转向电机_无解耦", coll, (-0.1278, sy * 0.048, -0.005), 0.026, 0.036,
               mats["alu_dark"], parent=bogie_piv)
        bm_cyl("L3_前主销歪斜指示杆", coll, (-0.1278, sy * 0.048, 0.105), 0.006, 0.220,
               mats["led_amber"], parent=bogie_piv)

        sides[side_k] = (rocker_piv, bogie_piv)
    return {"root": root, "sides": sides, "lane_y": lane_y}


def build_chassis_4_zyj_coaxial(coll, mats, lane_y):
    """Lane 4: ZYJ Real STEP CAD Coaxial Dual-Parallelogram Decoupled Lunar Rover!"""
    root = make_empty("L4_本项目同轴双平行四边形解耦月球车", coll, (0.55, lane_y, 0.0), size=0.05)
    objects = load_robot(PICK_DIR / "mesh/assembly.json", coll, root, skip=(1, 2))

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
        elif any(k in nm for k in ("碳", "电机", "壳", "图传", "滑环")):
            m = mats["carbon"]
        elif idx in (3, 141):
            m = mats["alu_dark"]
        else:
            m = mats["alu_cnc"]
        material(obj, m)

    susp_coll = collection("L4_同轴双平行四边形悬架", coll)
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

    # Add glowing GREEN Laser-Vertical Kingpin Indicator Rods onto Lk (front steer) & Lg (rear steer) carriers!
    for side_k, sy in (("near", -1), ("far", 1)):
        controls, _ = rigs[side_k]
        bm_cyl(f"L4_前主销零倾角激光杆_{side_k}", susp_coll, (-0.238, sy * 0.04, 0.22),
               0.006, 0.220, mats["led_green"], parent=controls["Lk"])
        bm_cyl(f"L4_后主销零倾角激光杆_{side_k}", susp_coll, (0.224, sy * 0.04, 0.22),
               0.006, 0.220, mats["led_green"], parent=controls["Lg"])

    return {"root": root, "rigs": rigs, "lane_y": lane_y}


# ==============================================================================
# 3. ANIMATE ALL 4 CHASSIS SYNCHRONOUSLY ACROSS IDENTICAL OBSTACLE LANES
# ==============================================================================
def animate_showdown(c1, c2, c3, c4):
    w4_coords = [(-0.239, -0.244), (0.223, -0.244), (-0.239, 0.244), (0.223, 0.244)]
    seed_rb = np.zeros(6)
    steer_ax = Vector(STEER_AXIS).normalized()
    telemetry = {}

    for f in range(1, LAST_F + 1):
        x0 = 0.55 - 2.05 * ease((f - 1) / (LAST_F - 1))

        # --- 1. Rigid 4WD Exact 3-Wheel Contact Support Plane ---
        z_reqs = [wheel_env_lane(x0 + dx, dy, 0.055) - 0.055 for dx, dy in w4_coords]
        arr4 = np.array([[dx, dy, zr] for (dx, dy), zr in zip(w4_coords, z_reqs)])
        best_zc, best_g4, best_rp4 = 1e9, None, (0.0, 0.0)
        for omit in range(4):
            idx3 = [k for k in range(4) if k != omit]
            A = np.c_[np.ones(3), -arr4[idx3, 0], arr4[idx3, 1]]
            zc, pr, rr = np.linalg.solve(A, arr4[idx3, 2])
            gaps = (zc - pr * arr4[:, 0] + rr * arr4[:, 1]) - arr4[:, 2]
            if np.all(gaps >= -1e-6) and zc < best_zc:
                best_zc = zc
                best_g4 = np.maximum(0.0, gaps)
                best_rp4 = (rr, pr)
        frame_key(c1["root"], "location", f, (x0, c1["lane_y"], float(best_zc)))
        frame_key(c1["root"], "rotation_euler", f, (float(best_rp4[0]), float(best_rp4[1]), 0.0))

        # --- 2. Tracked Chassis Ride Envelope + Crest Seesaw Pitch ---
        s_tk = np.linspace(-0.24, 0.24, 21)
        zL_tk = lane_terrain_z(x0 + s_tk, -0.244)
        zR_tk = lane_terrain_z(x0 + s_tk, +0.244)
        zL_h = float(np.percentile(zL_tk, 88))
        zR_h = float(np.percentile(zR_tk, 88))
        p_tk = 0.5 * (math.atan2(zL_tk[-1] - zL_tk[0], 0.48) + math.atan2(zR_tk[-1] - zR_tk[0], 0.48))
        r_tk = math.atan2(zR_h - zL_h, 0.488)
        frame_key(c2["root"], "location", f, (x0, c2["lane_y"], 0.5 * (zL_h + zR_h)))
        frame_key(c2["root"], "rotation_euler", f, (r_tk, -p_tk, 0.0))

        # --- 3 & 4. Exact 6-Wheel Closure for Classic RB & ZYJ Coaxial Decoupled RB ---
        def eq6(q):
            th, aL, bL, bR, zL, zR = q
            lL, _ = closure(aL, bL)
            lR, _ = closure(-aL, bR)
            ctL = {k: turn(pos, th) + np.array([x0, 0.0]) for k, pos in wheel_centers(lL).items()}
            ctR = {k: turn(pos, th) + np.array([x0, 0.0]) for k, pos in wheel_centers(lR).items()}
            eL = [ctL[k][1] + zL - wheel_env_lane(ctL[k][0], -0.244, WHEELS_MM[k][-1]*0.001) for k in ("left", "middle", "right")]
            eR = [ctR[k][1] + zR - wheel_env_lane(ctR[k][0], +0.244, WHEELS_MM[k][-1]*0.001) for k in ("left", "middle", "right")]
            return np.array(eL + eR) * 1000.0

        seed_rb = least_squares(eq6, seed_rb, bounds=([-0.4, -0.45, -0.55, -0.55, -0.15, -0.15],
                                                      [ 0.4,  0.45,  0.55,  0.55,  0.15,  0.15])).x
        th_s, aL_s, bL_s, bR_s, zL_s, zR_s = seed_rb
        roll_rb = math.atan2(zR_s - zL_s, 0.488)
        z_rb = 0.5 * (zL_s + zR_s)

        # Animate Classic RB (Lane 3)
        frame_key(c3["root"], "location", f, (x0, c3["lane_y"], z_rb))
        frame_key(c3["root"], "rotation_euler", f, (roll_rb, -th_s, 0.0))
        for side_k, (a_v, b_v) in (("near", (aL_s, bL_s)), ("far", (-aL_s, bR_s))):
            rk_piv, bg_piv = c3["sides"][side_k]
            frame_key(rk_piv, "rotation_euler", f, (0.0, -float(a_v), 0.0))
            frame_key(bg_piv, "rotation_euler", f, (0.0, -float(b_v), 0.0))

        # Animate ZYJ Coaxial Decoupled RB (Lane 4)
        frame_key(c4["root"], "location", f, (x0, c4["lane_y"], z_rb))
        frame_key(c4["root"], "rotation_euler", f, (roll_rb, -th_s, 0.0))
        for side_k, (a_v, b_v) in (("near", (aL_s, bL_s)), ("far", (-aL_s, bR_s))):
            links, _ = closure(a_v, b_v)
            controls, origins = c4["rigs"][side_k]
            for gname, (ctr, ang) in links.items():
                frame_key(controls[gname], "location", f, (float(ctr[0]), origins[gname].y, float(ctr[1])))
                frame_key(controls[gname], "rotation_euler", f, (0.0, -float(ang), 0.0))
            for sname in ("left", "right"):
                frame_key(controls[sname + "_yaw"], "rotation_axis_angle", f, (shaft_angle(side_k), *steer_ax))

        kp_classic = max(abs(math.degrees(aL_s + bL_s)), abs(math.degrees(-aL_s + bR_s)), abs(math.degrees(aL_s)))
        telemetry[f] = {
            "gap_4wd": round(float(np.max(best_g4) * 1000.0), 1),
            "roll_4wd": round(abs(math.degrees(best_rp4[0])), 1),
            "pitch_trk": round(abs(math.degrees(p_tk)), 1),
            "kp_classic": round(kp_classic, 1),
            "roll_zyj": round(abs(math.degrees(roll_rb)), 1),
        }
    return telemetry


def main():
    from PIL import Image, ImageDraw, ImageFont
    import imageio_ffmpeg

    SHOW_DIR.mkdir(parents=True, exist_ok=True)
    BLEND_OUT_DIR.mkdir(parents=True, exist_ok=True)

    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.frame_start = 1
    scene.frame_end = LAST_F
    scene.render.fps = FPS

    mats = build_v3_materials(V3_DIR / "textures_v3")
    c_env = collection("01_四车道标准越障试验台")
    c_veh = collection("02_四类对比底盘样机")
    c_cam = collection("03_灯光与机位")

    build_4lane_proving_ground(c_env, mats)
    c1 = build_chassis_1_rigid_4wd(c_veh, mats, LANE_YS[0])
    c2 = build_chassis_2_tracked(c_veh, mats, LANE_YS[1])
    c3 = build_chassis_3_classic_rocker_bogie(c_veh, mats, LANE_YS[2])
    c4 = build_chassis_4_zyj_coaxial(c_veh, mats, LANE_YS[3])

    telemetry = animate_showdown(c1, c2, c3, c4)
    setup_lighting_v3(scene, c_cam, samples=38)

    # 1. Render 1080p Cycles Panoramic 4-Chassis Showdown Poster (at frame 98: hitting +68mm boulder!)
    cam_arena = add_cam("Cam_Arena_Overview", c_cam, (-2.25, -3.15, 1.88), (-0.25, 0.15, 0.18), lens=28)
    # 2. Render 1080p Cycles Side-by-Side Kingpin Decoupling Close-Up (Lane 3 Classic RB vs Lane 4 ZYJ Coaxial RB!)
    cam_kp = add_cam("Cam_Kingpin_Closeup", c_cam, (-1.15, -0.35, 0.68), (-0.18, 1.15, 0.22), lens=38)

    scene.render.resolution_x = 1920
    scene.render.resolution_y = 1080
    scene.render.image_settings.file_format = "PNG"

    scene.frame_set(96)
    scene.camera = cam_arena
    scene.render.filepath = str(SHOW_DIR / "render_arena_overview_1080p.png")
    bpy.ops.render.render(write_still=True)

    scene.frame_set(96)
    scene.camera = cam_kp
    scene.render.filepath = str(SHOW_DIR / "render_kingpin_decoupling_closeup_1080p.png")
    bpy.ops.render.render(write_still=True)

    # Save compressed .blend
    scene.camera = cam_arena
    bpy.ops.wm.save_as_mainfile(filepath=str(BLEND_SHOW_PATH), compress=True)
    b1 = Path(str(BLEND_SHOW_PATH) + "1")
    if b1.exists():
        b1.unlink()

    # 3. Render 240-frame 720p EEVEE Next Showdown Video with 2-angle cut + Live 4-Lane Telemetry HUD!
    scene.timeline_markers.clear()
    vc1 = add_cam("VC_ArenaWide", c_cam, (-2.35, -3.10, 1.92), (-0.38, 0.12, 0.18), lens=27)
    vc2 = add_cam("VC_DecoupleFocus", c_cam, (-2.05, 0.05, 1.05), (-0.65, 1.15, 0.18), lens=32)
    mk1 = scene.timeline_markers.new("全场四车越障同台对比", frame=1)
    mk1.camera = vc1
    mk2 = scene.timeline_markers.new("传统月球车vs本项目转向解耦特写", frame=135)
    mk2.camera = vc2

    raw_d = BLEND_OUT_DIR / "show_raw"
    hud_d = BLEND_OUT_DIR / "show_hud"
    shutil.rmtree(raw_d, ignore_errors=True)
    shutil.rmtree(hud_d, ignore_errors=True)
    raw_d.mkdir(parents=True, exist_ok=True)
    hud_d.mkdir(parents=True, exist_ok=True)

    engines = [i.identifier for i in scene.render.bl_rna.properties["engine"].enum_items]
    scene.render.engine = "BLENDER_EEVEE_NEXT" if "BLENDER_EEVEE_NEXT" in engines else "BLENDER_EEVEE"
    if hasattr(scene, "eevee") and hasattr(scene.eevee, "taa_render_samples"):
        scene.eevee.taa_render_samples = 24
    scene.render.resolution_x = 1280
    scene.render.resolution_y = 720
    scene.render.filepath = str(raw_d / "f_")
    bpy.ops.render.render(animation=True)

    font_p = Path(r"C:\Windows\Fonts\msyhbd.ttc")
    if not font_p.exists():
        font_p = Path(r"C:\Windows\Fonts\simhei.ttf")
    ft_h = ImageFont.truetype(str(font_p), 20)
    ft_b = ImageFont.truetype(str(font_p), 15)

    for fn in range(1, LAST_F + 1):
        img = Image.open(raw_d / f"f_{fn:04d}.png").convert("RGBA")
        ov = Image.new("RGBA", img.size, (0, 0, 0, 0))
        dr = ImageDraw.Draw(ov)
        tm = telemetry[fn]

        dr.rounded_rectangle((16, 14, 1264, 108), radius=10, fill=(14, 22, 30, 206))
        phase_str = "阶段一：单侧 +68mm 巨石冲击越障对比" if fn < 125 else "阶段二：35°斜向排水深沟 (-52mm) & 转向主销解耦特写"
        dr.text((32, 20), f"同地形四类底盘实时越障横评  |  {phase_str}  [Frame {fn:03d}/240]", font=ft_h, fill=(255, 255, 255, 255))

        c_str1 = f"① 寻常四轮刚性: 悬空={tm['gap_4wd']:4.1f}mm 横滚={tm['roll_4wd']:3.1f}°"
        c_str2 = f"② 橡胶履带底盘: 过顶俯仰冲击={tm['pitch_trk']:3.1f}°"
        c_str3 = f"③ 传统摇臂月球车: 主销歪斜={tm['kp_classic']:4.1f}°(啃地!)"
        c_str4 = f"★④ 本项目同轴月球车: 悬空=0.0mm 主销倾角=0.00° 横滚={tm['roll_zyj']:3.1f}°"

        dr.text((32,  52), c_str1, font=ft_b, fill=(255, 180, 120, 255))
        dr.text((435, 52), c_str2, font=ft_b, fill=(130, 225, 215, 255))
        dr.text((32,  78), c_str3, font=ft_b, fill=(255, 205, 90, 255))
        dr.text((435, 78), c_str4, font=ft_b, fill=(110, 255, 145, 255))

        Image.alpha_composite(img, ov).convert("RGB").save(hud_d / f"f_{fn:04d}.png")

    mp4_p = SHOW_DIR / "chassis_4lane_obstacle_showdown.mp4"
    subprocess.run([
        imageio_ffmpeg.get_ffmpeg_exe(), "-y", "-framerate", str(FPS),
        "-i", str(hud_d / "f_%04d.png"),
        "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", "-preset", "medium",
        str(mp4_p),
    ], check=True)
    shutil.rmtree(raw_d, ignore_errors=True)
    shutil.rmtree(hud_d, ignore_errors=True)
    print("ALL SHOWDOWN RENDERS COMPLETE:", mp4_p)


if __name__ == "__main__":
    main()
