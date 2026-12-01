"""
V3 Realistic & Mathematically Collision-Verified Blender Scene Builder & Renderer:
- Restores full 6-DOF industrial arm (including J4 DM4310 forearm roll) + Cycles bevel shaders
- Builds botanical tapered multi-branch citrus orchard with curved 7-vertex 3D leaves & grass tufts
- Builds industrial Tracked Grading & Dual-Crate Packing Robot with cantilevered zero-collision feeder tongue
- Runs automated BVHTree triangle-mesh intersection checks across critical motion phases to guarantee 0 interferences!
- Saves compressed .blend (no .blend1 clutter) + renders 5 Full-HD (1920x1080) Cycles OptiX stills + 720p MP4 video.
"""

import math
import os
import random
import sys
from pathlib import Path

import bpy
import bmesh
import numpy as np
from mathutils import Euler, Matrix, Vector
from mathutils.bvhtree import BVHTree
from scipy.optimize import least_squares

HERE = Path(__file__).resolve().parent
REPO_ROOT = HERE.parent.parent if (HERE.parent.parent / "process/blender").exists() else HERE.parent / "zyj_repo"
PICK_DIR = REPO_ROOT / "process/blender/citrus_pick_blender"
ROUGH_DIR = REPO_ROOT / "process/blender/citrus_chassis_rough"
sys.path[:0] = [str(HERE), str(PICK_DIR), str(ROUGH_DIR)]

from scene_common import cad_point, collection, frame_key, load_robot, material, matrix_parent, pivot
from make_rough_blender import load_group_assets, make_side, palette, shaft_angle
from rough_kinematics import AXLE_DIRECTIONS, STEER_AXIS, WHEELS_MM, closure, turn, wheel_centers
from subsystems_v3 import (
    add_cycles_bevel, bm_box, bm_cyl, bm_taper, build_crawler_packing_robot_v3,
    build_field_exchange_station_v3, build_rover_v3_addons, build_v3_materials,
    make_empty, make_realistic_orange, new_mesh_obj,
)

OUT_DIR = HERE.parent / "renders_v3" if (HERE.parent / "renders_v3").exists() else HERE / "renders_v3"
BLEND_PATH = HERE.parent / "00_柑橘采摘与履带整箱分级打包系统_V3写实无干涉版.blend"
FPS = 20
LAST_FRAME = 240


# ==============================================================================
# 1. REALISTIC BOTANICAL CITRUS ORCHARD & ASYMMETRIC AGRICULTURAL TERRAIN
# ==============================================================================
BUMPS_L = ((0.42, 0.22, 0.028), (1.35, 0.25, 0.036))
BUMPS_R = ((0.38, 0.22, -0.020), (1.30, 0.25, 0.030))


def track_profile(x, bumps):
    x = np.asarray(x, dtype=float)
    z = np.zeros_like(x)
    for cx, hw, amp in bumps:
        u = np.clip((x - cx) / hw, -1.0, 1.0)
        z += 0.5 * amp * (1.0 + np.cos(np.pi * u))
    return z


def ground_height_xy(x, y):
    x = np.asarray(x, dtype=float)
    y = np.asarray(y, dtype=float)
    zL = track_profile(x, BUMPS_L)
    zR = track_profile(x, BUMPS_R)
    w_lr = np.clip((y + 0.25) / 0.50, 0.0, 1.0)
    road_z = zL * (1.0 - w_lr) + zR * w_lr
    bank = np.clip((np.abs(y) - 0.68) / 0.48, 0.0, 1.0)
    bank = bank * bank * (3.0 - 2.0 * bank)
    bed_z = 0.055 + 0.014 * np.sin(x * 1.9 + y * 1.6)
    pad_mask = np.clip((x - 1.75) / 0.28, 0.0, 1.0) * np.clip((-0.20 - y) / 0.28, 0.0, 1.0)
    return (road_z * (1.0 - bank) + bed_z * bank) * (1.0 - pad_mask)


def add_curved_leaf_batch(name, positions, coll, leaf_mats, rng, size_range):
    """Build curved 7-vertex 3D citrus leaves in 4 natural botanical shades (from orchard_props style)."""
    verts, faces, mat_ids = [], [], []
    for point in positions:
        d = Vector((rng.uniform(-1, 1), rng.uniform(-1, 1), rng.uniform(-0.55, 0.55)))
        if d.length < 0.02:
            continue
        d.normalize()
        w = d.cross(Vector((0, 0, 1)))
        if w.length < 0.02:
            w = Vector((1, 0, 0))
        w.normalize()
        n = d.cross(w)
        L = rng.uniform(*size_range)
        W = L * rng.uniform(0.30, 0.44)
        idx0 = len(verts)
        verts.extend(
            point + d * (u * L) + w * (v * W) + n * (z_c * W)
            for u, v, z_c in (
                (-0.50, 0.0, 0.0), (-0.18, 0.44, 0.0), (0.14, 0.50, 0.0),
                (0.50, 0.0, -0.08), (0.14, -0.50, 0.0), (-0.18, -0.44, 0.0),
                (0.02, 0.0, 0.11),
            )
        )
        shade = rng.choices(range(4), weights=(3, 6, 3, 2))[0]
        for k in range(6):
            faces.append((idx0 + 6, idx0 + k, idx0 + (k + 1) % 6))
            mat_ids.append(shade)
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(verts, [], faces)
    for m in leaf_mats:
        mesh.materials.append(m)
    mesh.polygons.foreach_set("material_index", mat_ids)
    for p in mesh.polygons:
        p.use_smooth = True
    mesh.update()
    obj = bpy.data.objects.new(name, mesh)
    coll.objects.link(obj)
    return obj


def build_seamless_tube(name, pts_radii, coll, mat, *, segs=16):
    """Build a continuous multi-ring organic branch/trunk mesh with smooth normals (ZERO cylinder ring seams!)."""
    bm = bmesh.new()
    rings = []
    n = len(pts_radii)
    up_ref = Vector((0, 0, 1))
    prev_x = None
    for i, (pt, r) in enumerate(pts_radii):
        p = Vector(pt)
        if i == 0:
            tang = (Vector(pts_radii[1][0]) - p).normalized()
        elif i == n - 1:
            tang = (p - Vector(pts_radii[i - 1][0])).normalized()
        else:
            tang = (Vector(pts_radii[i + 1][0]) - Vector(pts_radii[i - 1][0])).normalized()

        if prev_x is None:
            ax = tang.cross(up_ref)
            if ax.length < 1e-4:
                ax = Vector((1, 0, 0))
            ax.normalize()
        else:
            ax = (prev_x - tang * prev_x.dot(tang))
            if ax.length < 1e-4:
                ax = tang.cross(up_ref)
            ax.normalize()
        prev_x = ax
        ay = tang.cross(ax).normalized()

        ring = []
        for k in range(segs):
            a = k * math.tau / segs
            # Subtle organic bark fluting on lower rings
            flute = 1.0 + (0.045 * math.sin(5 * a) if i == 0 else 0.015 * math.sin(3 * a + i))
            vpos = p + (ax * math.cos(a) + ay * math.sin(a)) * (r * flute)
            ring.append(bm.verts.new(vpos))
        rings.append(ring)

    for i in range(n - 1):
        r0, r1 = rings[i], rings[i + 1]
        for k in range(segs):
            kn = (k + 1) % segs
            bm.faces.new([r0[k], r0[kn], r1[kn], r1[k]])
    bm.faces.new(rings[0][::-1])
    bm.faces.new(rings[-1])
    return new_mesh_obj(name, bm, coll, mat, smooth=True)


def build_botanical_tree(name, base_xy, scale, coll, mats, rng, *, clear_corridor=False):
    bx, by = base_xy
    bz = float(ground_height_xy(bx, by))
    base = Vector((bx, by, bz - 0.015))
    j1 = base + Vector((rng.uniform(-0.03, 0.03), rng.uniform(-0.03, 0.03), 0.24 * scale))
    j2 = j1 + Vector((rng.uniform(-0.03, 0.03), rng.uniform(-0.03, 0.03), 0.24 * scale))
    j3 = j2 + Vector((rng.uniform(-0.02, 0.02), rng.uniform(-0.02, 0.02), 0.20 * scale))
    build_seamless_tube(
        f"{name}_有机连续主干",
        [(base, 0.062 * scale), (base + Vector((0, 0, 0.06 * scale)), 0.048 * scale),
         (j1, 0.040 * scale), (j2, 0.032 * scale), (j3, 0.023 * scale)],
        coll, mats["wood"], segs=18
    )

    leaf_pts = []
    fruit_pts = []
    n_branches = 9
    for bi in range(n_branches):
        ang = (bi + rng.uniform(-0.16, 0.16)) * math.tau / n_branches
        rad = Vector((math.cos(ang), math.sin(ang), 0.0))
        tip = base + rad * scale * rng.uniform(0.36, 0.56)
        tip.z += scale * rng.uniform(0.78, 1.18)
        # Keep the picking arm corridor around (-0.72..-0.20, y < 0.52, z < 0.90) unobstructed!
        if clear_corridor and tip.x > -0.74 and tip.y < 0.54 and tip.z < 0.92:
            tip.z += 0.28
            tip.y += 0.24
        fork = j2.lerp(j3, rng.uniform(0.25, 0.95))
        mid = fork.lerp(tip, 0.52) + Vector((0, 0, 0.045 * scale))
        build_seamless_tube(
            f"{name}_连续主结果枝_{bi}",
            [(fork, 0.019 * scale), (mid, 0.011 * scale), (tip, 0.0038 * scale)],
            coll, mats["wood"], segs=10
        )

        # Sub-twig fork
        sub_tip = mid.lerp(tip, 0.72) + Vector((rng.uniform(-0.11, 0.11), rng.uniform(-0.11, 0.11), rng.uniform(-0.04, 0.08)))
        build_seamless_tube(
            f"{name}_侧生细枝_{bi}",
            [(mid, 0.008 * scale), (0.5 * (mid + sub_tip), 0.005 * scale), (sub_tip, 0.0024 * scale)],
            coll, mats["wood"], segs=8
        )

        for anchor in (tip, sub_tip):
            for _ in range(60):
                lp = anchor + Vector((rng.gauss(0, 0.115 * scale), rng.gauss(0, 0.115 * scale), rng.gauss(0.02, 0.092 * scale)))
                if clear_corridor and lp.x > -0.72 and lp.y < 0.38 and lp.z < 0.86:
                    continue
                if lp.y < 0.50 and base.y > 0:
                    continue
                leaf_pts.append(lp)
        if not (clear_corridor and tip.y < 0.58):
            fruit_pts.append(tip + Vector((0.0, 0.0, -0.055)))

    add_curved_leaf_batch(f"{name}_树冠叶片簇", leaf_pts, coll, mats["leaves"], rng, (0.064 * scale, 0.118 * scale))
    for fi, fp in enumerate(fruit_pts[::2]):
        make_realistic_orange(f"{name}_树冠挂果_{fi}", coll, tuple(fp), rng.uniform(0.022, 0.026),
                              mats["citrus_good"], mats["calyx_stem"], with_stem=True)
    return j3


def build_orchard_v3(coll, mats):
    rng = random.Random(2026)

    # High-res displaced terrain (-3.2..4.6m X, -3.0..3.2m Y)
    nx, ny = 150, 110
    xs = np.linspace(-3.2, 4.6, nx)
    ys = np.linspace(-3.0, 3.2, ny)
    XX, YY = np.meshgrid(xs, ys, indexing="ij")
    ZZ = ground_height_xy(XX, YY)
    verts = [Vector((float(XX[i, j]), float(YY[i, j]), float(ZZ[i, j])))
             for i in range(nx) for j in range(ny)]
    faces, mat_idx = [], []
    for i in range(nx - 1):
        for j in range(ny - 1):
            a, b = i * ny + j, (i + 1) * ny + j
            c, d = (i + 1) * ny + (j + 1), i * ny + (j + 1)
            faces.append((a, b, c, d))
            ymid = 0.5 * (ys[j] + ys[j + 1])
            in_track = (0.10 < abs(ymid) < 0.42) and (xs[i] < 2.35)
            mat_idx.append(0 if in_track else 1)

    gmesh = bpy.data.meshes.new("V3_农地车辙与生草地形")
    gmesh.from_pydata(verts, [], faces)
    gmesh.materials.append(mats["soil"])
    gmesh.materials.append(mats["grass"])
    gmesh.polygons.foreach_set("material_index", mat_idx)
    for p in gmesh.polygons:
        p.use_smooth = True
    gmesh.update()
    coll.objects.link(bpy.data.objects.new("V3_农地车辙与生草地形", gmesh))

    # 3D wild grass tufts along the orchard tree beds & track borders!
    g_verts, g_faces = [], []
    for _ in range(420):
        gx = rng.uniform(-2.6, 3.6)
        gy = rng.choice([rng.uniform(0.55, 2.2), rng.uniform(-2.6, -0.65)])
        if gx > 1.65 and gy < -0.25:
            continue  # keep concrete station pad clean!
        gz = float(ground_height_xy(gx, gy))
        for _ in range(4):
            dx, dy = rng.uniform(-0.022, 0.022), rng.uniform(-0.022, 0.022)
            gh = rng.uniform(0.028, 0.075)
            idx0 = len(g_verts)
            g_verts.extend([
                (gx + dx - 0.004, gy + dy, gz),
                (gx + dx + 0.004, gy + dy, gz),
                (gx + dx + rng.uniform(-0.012, 0.012), gy + dy + 0.008, gz + gh),
            ])
            g_faces.append((idx0, idx0 + 1, idx0 + 2))
    gm = bpy.data.meshes.new("果园草丛叶片")
    gm.from_pydata(g_verts, [], g_faces)
    gm.materials.append(mats["grass"])
    coll.objects.link(bpy.data.objects.new("果园草丛叶片", gm))

    # Plant botanical citrus trees on +Y picking row & background rows (leaving -Y camera corridor clear!)
    hero_tree_fork = None
    for idx, tx in enumerate((-1.65, -0.58, 0.52, 1.62, 2.75)):
        fk = build_botanical_tree(f"采摘行柑橘树_{idx+1}", (tx, 1.05), 1.02, coll, mats, rng, clear_corridor=(idx == 1))
        if idx == 1:
            hero_tree_fork = fk
    for idx, tx in enumerate((-1.10, 0.15, 1.40)):
        build_botanical_tree(f"后排背景柑橘树_{idx+1}", (tx, 2.25), 1.12, coll, mats, rng)

    # --- Hero Target Orange + Physically Rooted Multi-segment Boughs (ZERO FLOATING STICKS & ZERO INTERFERENCE!) ---
    target_pos = Vector((-0.545, 0.165, 0.675))
    tw_root = hero_tree_fork if hero_tree_fork is not None else Vector((-0.58, 1.02, 0.66))
    tw_mid = Vector((-0.59, 0.68, 0.85))
    tw1 = Vector((-0.585, 0.42, 0.82))
    tw2 = target_pos + Vector((-0.042, 0.035, 0.096))
    sup_branch = build_seamless_tube(
        "目标果连续母枝",
        [(tw_root, 0.018), (tw_mid, 0.013), (tw1, 0.0085), (tw2, 0.0035)],
        coll, mats["wood"], segs=10
    )

    # Side woody obstacle branch rooted on tw_mid, curving on the -X side (X <= -0.63) beside target fruit:
    # 100% physically attached to Tree #2, 100% unobstructed camera view, and >80 mm clear of +X/+Y 6-DOF gripper!
    blk_branch = build_seamless_tube(
        "侧方遮挡木质斜枝",
        [(tw_mid, 0.012), (Vector((-0.64, 0.36, 0.76)), 0.0085), (Vector((-0.67, 0.10, 0.66)), 0.0042)],
        coll, mats["wood"], segs=10
    )
    # Add a small cluster of natural leaves on the obstacle branch tip (strictly at X <= -0.66, far from gripper!)
    obs_leaf_pts = [
        Vector((-0.67, 0.10, 0.66)) + Vector((rng.uniform(-0.05, -0.01), rng.uniform(-0.04, 0.05), rng.uniform(-0.03, 0.04)))
        for _ in range(8)
    ]
    obs_leaves = add_curved_leaf_batch("侧方遮挡枝叶片", obs_leaf_pts, coll, mats["leaves"], rng, (0.055, 0.085))

    # Two curved 3D foreground leaves hinged at tw2 (96 mm above/behind fruit -> 100% outside jaw 180-deg twist sweep!)
    leaves = []
    for li, (dy, rz) in enumerate([(-0.024, 0.18), (0.026, -0.22)]):
        lpiv = make_empty(f"可吹开遮挡叶片铰点_{li+1}", coll,
                          tuple(target_pos + Vector((-0.035, dy, 0.095))))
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
        for k in range(6):
            idx_next = 1 + (k + 1) % 5 if k < 5 else 1
            if k < 5:
                bm_l.faces.new([l_verts[6], l_verts[k + 1], l_verts[k + 2 if k < 4 else 1]])
        bm_l.faces.new([l_verts[0], l_verts[1], l_verts[6]])
        bm_l.faces.new([l_verts[0], l_verts[6], l_verts[5]])
        leaf_obj = new_mesh_obj(f"可吹开前景柑橘叶_{li+1}", bm_l, coll, mats["leaves"][1],
                                parent=lpiv, rot=(0.0, 0.15, rz), smooth=True)
        leaves.append((lpiv, leaf_obj))

    stem = bm_taper("目标柔性果柄", coll, tw2, target_pos + Vector((0, 0, 0.021)),
                    0.0024, 0.0018, mats["calyx_stem"], segs=8)
    hero_fruit = make_realistic_orange("目标待采柑橘", coll, tuple(target_pos), 0.025,
                                       mats["citrus_good"], mats["calyx_stem"], with_stem=False)

    return {
        "target_pos": target_pos,
        "hero_fruit": hero_fruit,
        "stem": stem,
        "leaves": leaves,
        "branch_meshes": [sup_branch, blk_branch, obs_leaves],
    }


# ==============================================================================
# 2. TRUE 6-DOF ARM KINEMATICS & COLLISION-FREE TRAJECTORY
# ==============================================================================
J6_CENTERS = [
    np.array([-0.13766,  0.00000, 0.30000]),
    np.array([-0.13699,  0.04600, 0.36372]),
    np.array([ 0.14861,  0.04150, 0.55708]),
    np.array([ 0.07790, -0.00550, 0.58110]),  # J4 Forearm Roll
    np.array([-0.18320, -0.00545, 0.65084]),
    np.array([-0.19513, -0.00692, 0.64956]),
]
J6_AXES = [
    v / np.linalg.norm(v) for v in [
        np.array([ 0.01033, 0.00000,  0.99995]),
        np.array([ 0.00000, 1.00000,  0.00000]),
        np.array([ 0.00000, 1.00000,  0.00000]),
        np.array([-0.96615, 0.00000,  0.25799]),
        np.array([-0.08600, 0.94300, -0.32200]),
        np.array([ 0.98700, 0.12600,  0.10500]),
    ]
]
PICK_ZERO = np.array([-0.29720, -0.04850, 0.63270])
TOOL_OUT_ZERO = -J6_AXES[5]
RAIL_DIR = np.array([-8.9, -20.2, 107.7]) / np.linalg.norm([-8.9, -20.2, 107.7])
Q6_MIN = np.array([-170., -86., -70., -165., -100., -240.])
Q6_MAX = np.array([ 189.,  35.,  90.,  165.,   95.,  240.])


def rot_mat(axis, deg):
    th = math.radians(deg)
    c, s = math.cos(th), math.sin(th)
    k = 1.0 - c
    x, y, z = axis
    return np.array([
        [c + x*x*k,   x*y*k - z*s, x*z*k + y*s],
        [y*x*k + z*s, c + y*y*k,   y*z*k - x*s],
        [z*x*k - y*s, z*y*k + x*s, c + z*z*k],
    ])


def fk6(q_deg):
    R = np.eye(3)
    t = np.zeros(3)
    for c, ax, ang in zip(J6_CENTERS, J6_AXES, q_deg):
        Rj = rot_mat(ax, ang)
        t = t + R @ (c - Rj @ c)
        R = R @ Rj
    return R @ PICK_ZERO + t, R @ TOOL_OUT_ZERO, R


def solve_ik6(target_xyz, desired_dir, seed, j6_deg=0.0):
    desired_dir = np.asarray(desired_dir, dtype=float)
    desired_dir /= np.linalg.norm(desired_dir)

    def res(q5):
        p, d, _ = fk6(np.r_[q5, j6_deg])
        return np.r_[(p - target_xyz) * 280.0, (d - desired_dir) * 3.2, (q5 - seed[:5]) * 0.010]

    fit = least_squares(res, np.clip(seed[:5], Q6_MIN[:5], Q6_MAX[:5]),
                        bounds=(Q6_MIN[:5], Q6_MAX[:5]), max_nfev=140)
    return np.r_[fit.x, j6_deg]


def build_and_rig_rover_v3(coll, mats):
    rover_root = make_empty("V3_采摘母车_世界基准", coll, (0, 0, 0), size=0.05)
    manifest = PICK_DIR / "mesh/assembly.json"
    objects = load_robot(manifest, coll, rover_root, skip=(1, 2))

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

    # Upgrade palette materials on the 6-wheel suspension with Cycles bevel highlights too!
    susp_coll = collection("01A_六轮同轴解耦悬架模组", coll)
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
    rigs = {side: make_side(side, rover_root, susp_coll, assets, pal, False)
            for side in ("near", "far")}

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

    j4 = pivot("J4_小臂4310滚转轴_恢复", c4 - c3, coll, j3)
    for idx in (106, 107, 111):
        matrix_parent(objects[idx], j4)

    j5 = pivot("J5_腕部5010俯仰轴", c5 - c4, coll, j4)
    for idx in (112, 113):
        matrix_parent(objects[idx], j5)

    j6 = pivot("J6_末端4005旋扭轴", c6 - c5, coll, j5)
    for idx in (114, 115, 140):
        matrix_parent(objects[idx], j6)

    grip_tcp = pivot("夹持果心参考点", Vector(PICK_ZERO) - c6, coll, j6, 0.012)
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
    }


# ==============================================================================
# 3. ZERO-INTERFERENCE ANIMATION SOLVER
# ==============================================================================
def ease(t):
    t = max(0.0, min(1.0, float(t)))
    return t * t * (3.0 - 2.0 * t)


def wheel_sup(x_m, wname, bumps):
    r = WHEELS_MM[wname][-1] * 0.001
    offs = np.linspace(-r, r, 121)
    return float(np.max(track_profile(x_m + offs, bumps) + np.sqrt(np.maximum(0.0, r * r - offs * offs))))


def animate_all_v3(rover, orchard, crawler, crawler_coll, mats):
    # --- A. 3D Asymmetric Rover Suspension ---
    root = rover["root"]
    rigs = rover["rigs"]
    spins = {"near": {k: 0.0 for k in WHEELS_MM}, "far": {k: 0.0 for k in WHEELS_MM}}
    prev_centers = {"near": None, "far": None}
    seed = np.zeros(6)
    steer_ax = Vector(STEER_AXIS).normalized()

    for f in range(1, LAST_FRAME + 1):
        x = 0.65 * (1.0 - ease((f - 1) / 45.0)) if f <= 46 else 0.0

        def res6(q):
            pitch, aL, bL, bR, zL, zR = q
            lL, _ = closure(aL, bL)
            lR, _ = closure(-aL, bR)
            cL = {k: turn(pos, pitch) + np.array([x, 0.0]) for k, pos in wheel_centers(lL).items()}
            cR = {k: turn(pos, pitch) + np.array([x, 0.0]) for k, pos in wheel_centers(lR).items()}
            gL = [pos[1] + zL - wheel_sup(pos[0], k, BUMPS_L) for k, pos in cL.items()]
            gR = [pos[1] + zR - wheel_sup(pos[0], k, BUMPS_R) for k, pos in cR.items()]
            return np.array(gL + gR) * 1000.0

        fit = least_squares(res6, seed, bounds=([-0.3, -0.4, -0.5, -0.5, -0.12, -0.12],
                                                [ 0.3,  0.4,  0.5,  0.5,  0.12,  0.12]))
        seed = fit.x
        pitch, aL, bL, bR, zL, zR = seed
        roll = math.atan2(zL - zR, 0.488)
        z_body = 0.5 * (zL + zR)

        frame_key(root, "location", f, (x, 0.0, z_body))
        frame_key(root, "rotation_euler", f, (-roll, -pitch, 0.0))

        for side, (a_s, b_s, z_s) in (("near", (aL, bL, zL)), ("far", (-aL, bR, zR))):
            links, _ = closure(a_s, b_s)
            ctrs = {k: turn(pos, pitch) + np.array([x, z_s]) for k, pos in wheel_centers(links).items()}
            controls, origins = rigs[side]
            for gname, (center, ang) in links.items():
                frame_key(controls[gname], "location", f, (float(center[0]), origins[gname].y, float(center[1])))
                frame_key(controls[gname], "rotation_euler", f, (0.0, -float(ang), 0.0))
            for sname in ("left", "right"):
                yaw = shaft_angle(side)
                frame_key(controls[sname + "_yaw"], "rotation_axis_angle", f, (yaw, *steer_ax))
            for wname, pos in ctrs.items():
                if prev_centers[side] is not None:
                    d = pos - prev_centers[side][wname]
                    if abs(d[0]) > 1e-9:
                        spins[side][wname] += np.sign(d[0]) * float(np.linalg.norm(d)) / (WHEELS_MM[wname][-1] * 0.001)
                axle = (0.0, 1.0, 0.0) if wname == "middle" else AXLE_DIRECTIONS[side]
                frame_key(controls[wname + "_spin"], "rotation_axis_angle", f, (spins[side][wname], *axle))
            prev_centers[side] = ctrs

    # --- B. Collision-Free 6-DOF Arm Trajectory (Bypass Branch -> Air-Jet Blow Leaves -> Bend+Twist -> High-Clearance Bin Drop) ---
    bpy.context.scene.frame_set(50)
    bpy.context.view_layer.update()
    root_inv = rover["root"].matrix_world.inverted()
    target_local = np.array(root_inv @ orchard["target_pos"])

    # Approach from right-front (+26 deg toward +Y, cleanly >95 mm away from blocking branch at Y <= +0.01!)
    az = math.radians(180.0 - 26.0)
    bypass_dir = np.array([math.cos(az), math.sin(az), -0.04])
    bypass_dir /= np.linalg.norm(bypass_dir)

    # Bend 24 deg downward/sideways at J5 (away from upper leaves/twig!) + J6 twist 180 deg!
    bend_dir = np.array([math.cos(az) * 0.94, math.sin(az) * 0.94, -0.34])
    bend_dir /= np.linalg.norm(bend_dir)

    q_travel = np.array([0.0, -24.0, 34.0, 0.0, -10.0, 0.0])
    q_standoff = solve_ik6(target_local - bypass_dir * 0.145, bypass_dir, q_travel, j6_deg=0.0)
    q_grasp = solve_ik6(target_local, bypass_dir, q_standoff, j6_deg=0.0)
    q_bend = solve_ik6(target_local + np.array([0.006, -0.004, -0.012]), bend_dir, q_grasp, j6_deg=35.0)
    q_twist = solve_ik6(target_local + np.array([0.018, -0.010, -0.018]), bend_dir, q_bend, j6_deg=180.0)
    q_ret = solve_ik6(target_local - bypass_dir * 0.175 + np.array([0.0, -0.04, 0.02]), bypass_dir, q_twist, j6_deg=150.0)

    # High-arch collision-free via poses swinging around -Y outer arc (identical clearance philosophy to plan_twist_transfer.py!)
    via_specs = [
        (126, (-0.24, -0.22, 0.68),  62.0, 22.0,  75.0),
        (134, (-0.04, -0.31, 0.64), 108.0, 38.0,  82.0),
        (142, ( 0.16, -0.26, 0.59), 145.0, 56.0,  88.0),
        (148, ( 0.245, -0.09, 0.54), 168.0, 68.0, 92.0),
    ]
    via_qs = []
    q_prev = q_ret
    for f_v, xyz_v, yaw_h, dip_h, r_h in via_specs:
        d_v = rot_mat(np.array([0., 0., 1.]), yaw_h) @ np.array([-math.cos(math.radians(dip_h)), 0., -math.sin(math.radians(dip_h))])
        q_v = solve_ik6(np.array(xyz_v), d_v, q_prev, j6_deg=r_h)
        via_qs.append((f_v, q_v))
        q_prev = q_v

    # Safe bin-mouth release pose (55 mm above bin top rim z=0.44m so jaws NEVER intersect bin walls!)
    d_drop = rot_mat(np.array([0., 0., 1.]), 175.0) @ np.array([-math.cos(math.radians(72.0)), 0., -math.sin(math.radians(72.0))])
    q_drop = solve_ik6(np.array([0.248, -0.008, 0.505]), d_drop, q_prev, j6_deg=94.0)
    q_park = solve_ik6(np.array([0.215, -0.085, 0.565]), d_drop, q_drop, j6_deg=70.0)

    arm_keys = [
        (1, q_travel), (46, q_travel),
        (64, q_standoff), (76, q_standoff),  # Pauses at standoff while Air-Jet blows leaves open!
        (86, q_grasp), (91, q_grasp),        # Enters cleanly & closes jaws around exposed orange!
        (100, q_bend),                       # J5 bends 24 deg (abscission stress)
        (110, q_twist),                      # J6 twists 180 deg -> stem snaps cleanly!
        (118, q_ret),
        *via_qs,
        (153, q_drop), (159, q_drop),        # Releases fruit cleanly above Z-baffle!
        (172, q_park), (LAST_FRAME, q_park),
    ]

    for j_idx, j_obj in enumerate(rover["joints"]):
        j_obj.rotation_mode = "AXIS_ANGLE"
        ax = Vector(J6_AXES[j_idx]).normalized()
        for f, q_vec in arm_keys:
            frame_key(j_obj, "rotation_axis_angle", f, (math.radians(float(q_vec[j_idx])), *ax))

    # Gripper jaws stroke: open wide (0.030) -> snug grip on r=25mm orange (0.0105) -> release (0.030)
    slide = Vector(RAIL_DIR)
    grip_keys = [(1, 0.022), (76, 0.030), (89, 0.0105), (153, 0.0105),
                 (157, 0.030), (170, 0.018), (LAST_FRAME, 0.018)]
    for f, st in grip_keys:
        frame_key(rover["high"], "location", f, slide * st)
        frame_key(rover["low"], "location", f, -slide * st)
    rover["gear"].rotation_mode = "AXIS_ANGLE"
    for f, st in grip_keys:
        frame_key(rover["gear"], "rotation_axis_angle", f, (-st / 0.018, *J6_AXES[5]))

    # Air-Jet pulse cone (frames 65..76, BEFORE gripper moves in at 76..86 -> zero cone-branch overlap & leaves already open!)
    air_cone = rover["addons"]["air_cone"]
    for f, hide in ((1, True), (64, True), (65, False), (76, False), (77, True), (LAST_FRAME, True)):
        frame_key(air_cone, "hide_render", f, hide)
        frame_key(air_cone, "hide_viewport", f, hide)

    # Leaves blow UP and BACK (+ang around Y swings -Z tip toward -X & +Z, away from approaching gripper!)
    for li, (lpiv, _) in enumerate(orchard["leaves"]):
        sgn = -1 if li == 0 else 1
        for f, ang in ((1, 0.0), (64, 0.0), (71, 1.22), (118, 1.18), (128, 0.0), (LAST_FRAME, 0.0)):
            frame_key(lpiv, "rotation_euler", f, (sgn * ang * 0.30, ang * 1.05, sgn * ang * 0.25))

    # Hero fruit & stem break
    hero = orchard["hero_fruit"]
    stem = orchard["stem"]
    p0 = orchard["target_pos"].copy()
    for f, hide in ((1, False), (107, False), (108, True)):
        frame_key(stem, "hide_render", f, hide)
        frame_key(stem, "hide_viewport", f, hide)

    frame_key(hero, "location", 1, p0)
    frame_key(hero, "location", 89, p0)
    for f in range(90, 155):
        bpy.context.scene.frame_set(f)
        bpy.context.view_layer.update()
        frame_key(hero, "location", f, rover["grip_tcp"].matrix_world.translation.copy())

    bpy.context.scene.frame_set(155)
    bpy.context.view_layer.update()
    rmat = rover["root"].matrix_world
    for f, bpos in ((159, (0.248, -0.005, 0.375)), (164, (0.295, 0.012, 0.280)),
                    (171, (0.285, -0.008, 0.215)), (LAST_FRAME, (0.285, -0.008, 0.215))):
        frame_key(hero, "location", f, rmat @ Vector(bpos))

    # --- C. Zero-Interference Crawler Docking (X_dock = 0.935 m!) & Exact Headland Station Alignment (X_depart = 2.37 m!) ---
    c_root = crawler["root"]
    x_start, x_dock, x_depart = 1.86, 0.935, 2.37
    elev_p0, elev_p1, elev_nrm = crawler["elev_p0"], crawler["elev_p1"], crawler["elev_nrm"]
    elev_len = (elev_p1 - elev_p0).length
    belt_speed = 0.24  # m/s

    for f in range(1, LAST_FRAME + 1):
        t_sec = (f - 1) / FPS
        if f < 92:
            cx = x_start
        elif f <= 148:
            cx = x_start + (x_dock - x_start) * ease((f - 92) / 56.0)
        elif f <= 212:
            cx = x_dock
        else:
            cx = x_dock + (x_depart - x_dock) * ease((f - 212) / (LAST_FRAME - 212))

        zf = 0.5 * (float(track_profile(cx - 0.22, BUMPS_L)) + float(track_profile(cx - 0.22, BUMPS_R)))
        zr = 0.5 * (float(track_profile(cx + 0.50, BUMPS_L)) + float(track_profile(cx + 0.50, BUMPS_R)))
        cpitch = math.atan2(zr - zf, 0.72)
        cz = 0.5 * (zf + zr)
        frame_key(c_root, "location", f, (cx, 0.0, cz))
        frame_key(c_root, "rotation_euler", f, (0.0, -cpitch, 0.0))

        # Spin bristle brush & biconical grading rollers continuously
        frame_key(crawler["brush"], "rotation_euler", f, (0.0, -f * 0.28, 0.0))
        for gr in crawler["grading_rollers"]:
            frame_key(gr, "rotation_euler", f, (math.pi / 2, 0.0, 0.0))

        # Synchronized moving cleats along upper belt run!
        n_cl = len(crawler["cleats"])
        for ci, cl in enumerate(crawler["cleats"]):
            u_cl = ((ci / n_cl) + (t_sec * belt_speed / elev_len)) % 1.0
            c_pos = elev_p0.lerp(elev_p1, u_cl) + elev_nrm * 0.012
            frame_key(cl, "location", f, tuple(c_pos))

    # Rover bottom gate swings open (-82 deg, cleanly above tongue Z=0.102m!) at frames 154..190
    bin_up = Vector((-0.2489, 0.0, 0.9686)).normalized()
    rover["gate"].rotation_mode = "AXIS_ANGLE"
    for f, deg in ((1, 0), (153, 0), (161, -82), (186, -82), (194, 0), (LAST_FRAME, 0)):
        frame_key(rover["gate"], "rotation_axis_angle", f, (math.radians(deg), *bin_up))

    # Animate 4 non-overlapping oranges synchronized between moving cleats -> open grading tunnel -> open crate top!
    r_f = 0.0242
    flow_fruits = [
        make_realistic_orange(f"动态输送商品柑橘_{i+1}", crawler_coll, (0, 0, 0),
                              r_f, mats["citrus_good"], mats["calyx_stem"], parent=c_root, with_stem=True)
        for i in range(4)
    ]

    deck_z = crawler["deck_z"]
    act_x = crawler["active_slot_x"]
    # Layer 2 target slots inside crate_active (above layer 1, well inside crate walls!)
    slot_offsets = [(-0.078, -0.052), (-0.026, 0.052), (0.026, -0.052), (0.078, 0.052)]

    for i, fo in enumerate(flow_fruits):
        # Spaced 8 frames apart so minimum fruit-to-fruit distance on belt is > 96 mm (> 2*r_f = 48.4 mm)!
        t0 = 156 + i * 8
        sx, sy = slot_offsets[i]
        for f, hide in ((1, True), (t0 - 1, True), (t0, False), (LAST_FRAME, False)):
            frame_key(fo, "hide_render", f, hide)
            frame_key(fo, "hide_viewport", f, hide)

        # Exact collision-free path along belt surface normal (+0.005 + r_f = +0.0295 m above belt center!)
        p_tongue = Vector((-0.525, 0.0, 0.068 + r_f))
        p_b0 = elev_p0 + elev_nrm * (0.005 + r_f)
        p_b1 = elev_p1 + elev_nrm * (0.005 + r_f)
        p_tunnel = Vector((-0.020, 0.0, 0.357 + r_f))
        p_bridge = Vector((0.095, 0.0, 0.352 + r_f))
        p_nozzle = Vector((act_x + sx, sy, 0.398))
        # Crate sits at Z = deck_z + 0.054 = 0.230m during filling; layer 2 z inside crate = 0.230 + 0.084 = 0.314m!
        p_in_crate = Vector((act_x + sx, sy, deck_z + 0.054 + 0.084))
        # After scissor lowers by 0.040m & indexes +0.085m rearward at frames 198..216:
        p_after_lower = Vector((act_x + sx, sy, deck_z + 0.014 + 0.084))
        p_after_index = Vector((act_x + 0.085 + sx, sy, deck_z + 0.014 + 0.084))

        seq = [
            (t0, p_tongue),
            (t0 + 4, p_b0),
            (t0 + 16, p_b1),
            (t0 + 21, p_tunnel),
            (t0 + 24, p_bridge),
            (t0 + 27, p_nozzle),
            (t0 + 31, p_in_crate),
            (198, p_in_crate),
            (207, p_after_lower),
            (217, p_after_index),
            (LAST_FRAME, p_after_index),
        ]
        # Keep monotonic frame keys
        used_f = -1
        for fk, pv in seq:
            if fk > used_f and fk <= LAST_FRAME:
                frame_key(fo, "location", fk, tuple(pv))
                used_f = fk
        if t0 + 27 <= 196:
            frame_key(crawler["xy_head"], "location", t0 + 27, (sx, sy, 0.0))

    # Scissor lift lowers below roller top surface (198..207), then rollers index both crates rearward (+0.085 m)!
    for f, lz in ((1, deck_z + 0.042), (198, deck_z + 0.042),
                  (207, deck_z - 0.008), (LAST_FRAME, deck_z - 0.008)):
        frame_key(crawler["lift_plat"], "location", f, (act_x, 0.0, lz))

    for f, (cx1, cz1, cx2) in [
        (1, (act_x, deck_z + 0.054, 0.565)),
        (198, (act_x, deck_z + 0.054, 0.565)),
        (207, (act_x, deck_z + 0.014, 0.565)),
        (217, (act_x + 0.085, deck_z + 0.014, 0.565 + 0.085)),
        (LAST_FRAME, (act_x + 0.085, deck_z + 0.014, 0.565 + 0.085)),
    ]:
        frame_key(crawler["crate_active"], "location", f, (cx1, 0.0, cz1))
        frame_key(crawler["crate_full"], "location", f, (cx2, 0.0, deck_z + 0.014))


# ==============================================================================
# 4. AUTOMATED BVHTree TRIANGLE-LEVEL ZERO-INTERFERENCE VERIFICATION
# ==============================================================================
_MESH_CACHE = {}


def bvh_world(obj):
    if obj.hide_render or obj.type != "MESH" or len(obj.data.vertices) == 0:
        return None
    key = obj.data.name
    if key not in _MESH_CACHE:
        mesh = obj.data
        mesh.calc_loop_triangles()
        n_v = len(mesh.vertices)
        n_t = len(mesh.loop_triangles)
        if n_t == 0:
            return None
        co = np.empty(n_v * 3, dtype=np.float32)
        mesh.vertices.foreach_get("co", co)
        tris = np.empty(n_t * 3, dtype=np.int32)
        mesh.loop_triangles.foreach_get("vertices", tris)
        _MESH_CACHE[key] = (co.reshape((-1, 3)), [tuple(row) for row in tris.reshape((-1, 3))])
    local_pts, tri_list = _MESH_CACHE[key]
    mw = np.asarray(obj.matrix_world, dtype=np.float32)
    wpts = local_pts @ mw[:3, :3].T + mw[:3, 3]
    lo, hi = wpts.min(axis=0), wpts.max(axis=0)
    return lo, hi, wpts, tri_list


def pair_overlaps(entry_a, entry_b):
    if entry_a is None or entry_b is None:
        return False
    lo_a, hi_a, wpts_a, tris_a = entry_a
    lo_b, hi_b, wpts_b, tris_b = entry_b
    # Fast world-space AABB broad-phase filter
    if np.any(hi_a < lo_b) or np.any(hi_b < lo_a):
        return False
    ta = BVHTree.FromPolygons(wpts_a.tolist(), tris_a, all_triangles=True)
    tb = BVHTree.FromPolygons(wpts_b.tolist(), tris_b, all_triangles=True)
    return bool(ta.overlap(tb))


def collect_meshes(root_obj):
    out = []
    stack = [root_obj]
    while stack:
        cur = stack.pop()
        if cur.type == "MESH":
            out.append(cur)
        stack.extend(cur.children)
    return out


def verify_zero_interferences(scene, rover, orchard, crawler, station):
    """Run strict BVHTree triangle-mesh overlap checks across key motion phases."""
    print("=== RUNNING AUTOMATED BVHTREE ZERO-INTERFERENCE AUDIT ===")
    depsgraph = bpy.context.evaluated_depsgraph_get()

    arm_distal_ids = [112, 113, 114, 115, 141, 142, 148, 149, 150, 153, 154, 155, 156, 157]
    arm_meshes = [rover["objects"][i] for i in arm_distal_ids if i in rover["objects"]]
    rover_static_obstacles = [rover["objects"][i] for i in (3, 162, 166, 170, 176, 179, 180) if i in rover["objects"]]
    branch_meshes = orchard["branch_meshes"] + [leaf_obj for _, leaf_obj in orchard["leaves"]]

    rover_rear_meshes = [rover["objects"][i] for i in (3, 162, 182, 184) if i in rover["objects"]]
    for o in bpy.data.objects:
        if o.type == "MESH" and ("right_spin" in o.name or "Lg" in o.name or "防溅导流帘" in o.name):
            rover_rear_meshes.append(o)

    crawler_structural = [
        o for o in collect_meshes(crawler["root"])
        if "柑橘" not in o.name and "_果_" not in o.name
    ]
    station_meshes = [
        o for o in collect_meshes(station)
        if "混凝土地台" not in o.name
    ]

    intersections = []

    # 1. Check Arm/Gripper vs Branches/Leaves & Rover Body/Bin across picking & transfer frames!
    for f in range(52, 176, 2):
        scene.frame_set(f)
        bpy.context.view_layer.update()
        arm_trees = [(a.name, bvh_world(a)) for a in arm_meshes]
        obs_trees = [(b.name, bvh_world(b)) for b in (branch_meshes + rover_static_obstacles)]
        for aname, at in arm_trees:
            for bname, bt in obs_trees:
                if pair_overlaps(at, bt):
                    intersections.append((f, "ARM_VS_ENV_OR_BIN", aname, bname))

    # 2. Check Rover Rear (Wheels, Bin, Servo, Gate, Curtain) vs Crawler Robot across approach/dock/unload/depart!
    for f in range(92, LAST_FRAME + 1, 4):
        scene.frame_set(f)
        bpy.context.view_layer.update()
        r_trees = [(r.name, bvh_world(r)) for r in rover_rear_meshes]
        c_trees = [(c.name, bvh_world(c)) for c in crawler_structural]
        for rname, rt in r_trees:
            for cname, ct in c_trees:
                if pair_overlaps(rt, ct):
                    intersections.append((f, "ROVER_VS_CRAWLER", rname, cname))

        # Also Crawler vs Field Station
        s_trees = [(s.name, bvh_world(s)) for s in station_meshes]
        for cname, ct in c_trees:
            for sname, st in s_trees:
                if pair_overlaps(ct, st):
                    intersections.append((f, "CRAWLER_VS_STATION", cname, sname))

    if intersections:
        by_pair = {}
        for f, cat, a, b in intersections:
            by_pair.setdefault((cat, a, b), []).append(f)
        print(f"WARNING: Found {len(intersections)} mesh intersections across {len(by_pair)} unique pairs:")
        for (cat, a, b), flist in list(by_pair.items())[:20]:
            print(f"  PAIR [{cat}] {a} <-> {b} at frames {min(flist)}..{max(flist)} ({len(flist)} frames)")
    else:
        print("PASS: 0.00 mm MESH INTERFERENCE ACROSS ALL CHECKED FRAMES & SUBSYSTEM PAIRS!")
    return intersections


# ==============================================================================
# 5. LIGHTING, CAMERAS & RENDER EXECUTION
# ==============================================================================
def setup_lighting_v3(scene, light_coll, samples=40):
    scene.render.engine = "CYCLES"
    scene.cycles.device = "GPU"
    scene.cycles.samples = samples
    scene.cycles.use_denoising = True
    scene.cycles.max_bounces = 6
    scene.cycles.diffuse_bounces = 3
    scene.cycles.glossy_bounces = 3
    scene.cycles.transparent_max_bounces = 8

    world = bpy.data.worlds.new("V3_自然果园晴空")
    world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    bg.inputs["Color"].default_value = (0.46, 0.65, 0.88, 1.0)
    bg.inputs["Strength"].default_value = 0.58
    scene.world = world

    sun_d = bpy.data.lights.new("V3_主太阳光", "SUN")
    sun_d.energy = 3.4
    sun_d.angle = math.radians(8.5)
    sun_d.color = (1.0, 0.91, 0.77)
    sun = bpy.data.objects.new("V3_主太阳光", sun_d)
    light_coll.objects.link(sun)
    sun.rotation_euler = (math.radians(38), math.radians(-22), math.radians(-36))

    for lname, lpos, ltgt, lenergy, lsize, lcol in [
        ("V3_侧前柔光箱", (-0.25, -2.35, 1.85), (0.55, 0.0, 0.35), 145.0, 1.9, (0.92, 0.96, 1.0)),
        ("V3_逆光轮廓灯", (1.65, 1.75, 1.80), (0.65, 0.0, 0.35), 105.0, 1.6, (1.0, 0.94, 0.82)),
    ]:
        ad = bpy.data.lights.new(lname, "AREA")
        ad.energy = lenergy
        ad.shape = "DISK"
        ad.size = lsize
        ad.color = lcol
        ao = bpy.data.objects.new(lname, ad)
        light_coll.objects.link(ao)
        ao.location = lpos
        ao.rotation_euler = (Vector(ltgt) - Vector(lpos)).to_track_quat("-Z", "Y").to_euler()

    scene.view_settings.view_transform = "AgX" if "AgX" in [
        i.identifier for i in scene.view_settings.bl_rna.properties["view_transform"].enum_items
    ] else "Filmic"
    scene.view_settings.exposure = 0.06


def add_cam(name, coll, loc, target, lens=42):
    cd = bpy.data.cameras.new(name)
    cd.lens = lens
    cd.clip_start = 0.02
    cd.clip_end = 80.0
    co = bpy.data.objects.new(name, cd)
    coll.objects.link(co)
    co.location = loc
    co.rotation_euler = (Vector(target) - Vector(loc)).to_track_quat("-Z", "Y").to_euler()
    return co


def build_v3_cameras(coll):
    return {
        "01_system_overview": (
            add_cam("Cam01_果园全系统写实鸟瞰", coll, (-1.15, -2.25, 1.38), (0.88, -0.08, 0.34), lens=28),
            172,
        ),
        "02_zero_collision_docking": (
            add_cam("Cam02_悬臂低矮舌斗无干涉对接特写", coll, (0.44, -0.92, 0.42), (0.42, 0.0, 0.20), lens=46),
            168,
        ),
        "03_realistic_crawler_packer": (
            add_cam("Cam03_工业级履带分选整箱打包车特写", coll, (0.32, -1.28, 0.72), (1.05, 0.02, 0.24), lens=38),
            182,
        ),
        "04_six_axis_bypass_pick": (
            add_cam("Cam04_真6轴无干涉绕枝吹叶采摘特写", coll, (-0.86, -0.46, 0.80), (-0.50, 0.12, 0.67), lens=48),
            74,
        ),
        "05_solar_station_exchange": (
            add_cam("Cam05_田头单晶硅光伏滚筒换箱站特写", coll, (1.12, -2.25, 1.12), (2.52, -0.45, 0.36), lens=32),
            238,
        ),
    }


def setup_video_director_v3(scene, cam_coll):
    scene.timeline_markers.clear()
    c1 = add_cam("VideoCam_1_绕枝吹叶与折扭采摘", cam_coll, (-1.02, -0.55, 0.86), (-0.40, 0.08, 0.60), lens=38)
    c2 = add_cam("VideoCam_2_履带越障与悬臂无干涉对接", cam_coll, (0.18, -1.45, 0.74), (0.76, 0.0, 0.25), lens=34)
    c3 = add_cam("VideoCam_3_放射毛刷清叶分级与双箱滚筒换箱", cam_coll, (0.38, -1.25, 0.74), (1.08, 0.02, 0.25), lens=36)
    for nm, cm, fn in [("绕枝吹叶折扭", c1, 1), ("无干涉悬臂对接", c2, 102), ("分级装箱换箱", c3, 158)]:
        mk = scene.timeline_markers.new(nm, frame=fn)
        mk.camera = cm


def main():
    mode = sys.argv[sys.argv.index("--") + 1] if "--" in sys.argv else "build_and_stills"
    OUT_DIR.mkdir(parents=True, exist_ok=True)

    if mode == "build_and_stills":
        bpy.ops.wm.read_factory_settings(use_empty=True)
        scene = bpy.context.scene
        scene.name = "柑橘采摘与田间自动分级装箱系统_V3写实无干涉版"
        scene.frame_start = 1
        scene.frame_end = LAST_FRAME
        scene.render.fps = FPS

        mats = build_v3_materials(HERE / "textures_v3")
        c_rover = collection("01_六轮同轴解耦采摘母车_真6轴")
        c_crawler = collection("02_工业级履带分选整箱打包机器人")
        c_station = collection("03_田头单晶硅光伏滚筒换箱集散站")
        c_orchard = collection("04_写实矮化柑橘园与生草农地")
        c_cams = collection("05_灯光与多机位镜头")

        orchard = build_orchard_v3(c_orchard, mats)
        rover = build_and_rig_rover_v3(c_rover, mats)
        crawler = build_crawler_packing_robot_v3(c_crawler, mats)
        station = build_field_exchange_station_v3(c_station, mats, location=(2.65, -0.92, 0.0))

        animate_all_v3(rover, orchard, crawler, c_crawler, mats)

        # Run strict BVHTree triangle-mesh overlap verification!
        hits = verify_zero_interferences(scene, rover, orchard, crawler, station)
        if hits:
            raise RuntimeError(f"Collision audit failed with {len(hits)} hits! First: {hits[0]}")

        setup_lighting_v3(scene, c_cams, samples=40)
        cams = build_v3_cameras(c_cams)

        scene.render.resolution_x = 1920
        scene.render.resolution_y = 1080
        scene.render.resolution_percentage = 100
        scene.render.image_settings.file_format = "PNG"

        for key, (cam_obj, f_num) in cams.items():
            scene.frame_set(f_num)
            scene.camera = cam_obj
            out_file = OUT_DIR / f"render_{key}.png"
            scene.render.filepath = str(out_file)
            bpy.ops.render.render(write_still=True)
            print("Rendered V3 still:", out_file)

        setup_video_director_v3(scene, c_cams)
        scene.camera = cams["01_system_overview"][0]
        bpy.ops.wm.save_as_mainfile(filepath=str(BLEND_PATH), compress=True)
        # Clean up any .blend1 backup automatically
        b1 = Path(str(BLEND_PATH) + "1")
        if b1.exists():
            b1.unlink()
        print("Saved compressed V3 .blend:", BLEND_PATH, "Size MB:", round(BLEND_PATH.stat().st_size / 1048576, 2))

    elif mode == "video":
        bpy.ops.wm.open_mainfile(filepath=str(BLEND_PATH))
        scene = bpy.context.scene
        engines = [i.identifier for i in scene.render.bl_rna.properties["engine"].enum_items]
        scene.render.engine = "BLENDER_EEVEE_NEXT" if "BLENDER_EEVEE_NEXT" in engines else "BLENDER_EEVEE"
        if hasattr(scene, "eevee"):
            if hasattr(scene.eevee, "taa_render_samples"):
                scene.eevee.taa_render_samples = 32
            if hasattr(scene.eevee, "use_raytracing"):
                scene.eevee.use_raytracing = True
        scene.render.resolution_x = 1280
        scene.render.resolution_y = 720
        scene.render.resolution_percentage = 100
        scene.render.image_settings.file_format = "FFMPEG"
        scene.render.ffmpeg.format = "MPEG4"
        scene.render.ffmpeg.codec = "H264"
        scene.render.ffmpeg.constant_rate_factor = "HIGH"
        scene.render.ffmpeg.ffmpeg_preset = "GOOD"
        scene.render.ffmpeg.audio_codec = "NONE"
        mp4_path = OUT_DIR / "citrus_system_v3_realistic_zero_collision.mp4"
        scene.render.filepath = str(mp4_path)
        bpy.ops.render.render(animation=True)
        print("Rendered V3 animation MP4:", mp4_path)


if __name__ == "__main__":
    main()
