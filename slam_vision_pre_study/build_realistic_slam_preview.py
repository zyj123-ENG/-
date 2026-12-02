"""
Pre-Simulation Realistic 3D SLAM + Co-Located RGB/QR Module Builder on ZYJ's CAD Rover:
Builds a photorealistic Livox Mid-360 class 3D LiDAR SLAM assembly on the spacious empty front-left
carbon wing deck (Part 35: Climber-GC-02-01-存款装置支撑碳板, X=-184mm, Y=-109mm, Z=271.7mm):
  - 4x Shore-50A blue silicone anti-vibration isolators (protecting internal 200Hz IMU)
  - 10-deg forward-tilted CNC 6061-T6 machined riser & radial cooling-fin heat-sink base (Ø65mm)
  - Tinted glossy IR-optical polycarbonate dome with internal tilted Risley-prism scanner optics
  - Co-located rigid industrial global-shutter RGB/QR camera (short 52mm baseline!) with LED ring
  - Anodized dark-grey & safety-orange protective branch-deflector roll cage + M12 aviation cable
  - Translucent cyan 3D non-repetitive LiDAR scanning frustumrays + Spot-A ghost comparison marker.
Renders 2 Full-HD (1920x1080) Cycles OptiX inspection stills for ZYJ's pre-simulation review.
"""

import math
import sys
from pathlib import Path

import bpy
import bmesh
import numpy as np
from mathutils import Euler, Vector

REPO = Path(r"C:\Users\Abandon\Desktop\ai factory\zyj3\zyj_repo")
OUT_DIR = REPO / "slam_vision_pre_study"
V3_DIR = REPO / "v3_system_upgrade/blender_v3"
PICK_DIR = REPO / "process/blender/citrus_pick_blender"
ROUGH_DIR = REPO / "process/blender/citrus_chassis_rough"
sys.path[:0] = [str(V3_DIR), str(PICK_DIR), str(ROUGH_DIR)]

from scene_common import cad_point, collection, load_robot, material, matrix_parent, pivot
from make_rough_blender import load_group_assets, make_side, palette
from rough_kinematics import closure
from subsystems_v3 import (
    add_cycles_bevel, bm_box, bm_cyl, bm_taper, build_rover_v3_addons, build_v3_materials,
    make_emissive_or_alpha, make_empty, make_realistic_orange, new_mesh_obj, pbr_metal_or_coat,
)
from build_and_render_v3 import J6_AXES, J6_CENTERS, PICK_ZERO, add_cam, build_orchard_v3, setup_lighting_v3


def build_realistic_slam_unit(coll, parent, loc, mats):
    """Build a high-detail Livox Mid-360 + Co-located RGB/Code Camera + Branch Roll-Cage on spacious carbon wing."""
    unit = make_empty("V5_车载3D_LiDAR_SLAM与共基座视觉总成", coll, loc, parent=parent, size=0.03)

    # Custom optical dome & laser scan materials
    mat_ir_dome = pbr_metal_or_coat("V5_红外透波高光光学罩", (0.015, 0.018, 0.024), metallic=0.08, roughness=0.05, coat=0.95)
    mat_silicone_iso = pbr_metal_or_coat("V5_硅胶减振柱蓝", (0.08, 0.38, 0.82), roughness=0.55)
    mat_laser_fan = make_emissive_or_alpha("V5_3D激光扫描视场锥", (0.15, 0.88, 0.98), alpha=0.11, emit_strength=1.6, rough=0.2)

    # 1. Base adapter plate bolted to Part 35 carbon wing + 4x Silicone Anti-Vibration Dampers
    bm_box("SLAM底板_碳纤转接座", coll, (0, 0, 0.003), (0.088, 0.082, 0.005), mats["carbon"], parent=unit, bevel=0.0015)
    for dx in (-0.034, 0.034):
        for dy in (-0.031, 0.031):
            bm_cyl("M4紧固内六角螺钉", coll, (dx, dy, 0.007), 0.0032, 0.004, mats["alu_steel"], parent=unit, segs=6, smooth=False)
            bm_cyl("50A硅胶高频减振柱", coll, (dx * 0.82, dy * 0.82, 0.012), 0.0065, 0.012, mat_silicone_iso, parent=unit, segs=18)

    # 2. Tilted CNC Riser Cradle (pitched 8 deg forward around +Y toward -X!)
    head = make_empty("SLAM减振悬浮云台座", coll, (0, 0, 0.020), parent=unit)
    head.rotation_euler = (0.0, -math.radians(8.0), 0.0)  # Tilts -X nose slightly downward/forward for ground+canopy!
    bm_box("CNC铝合金减振上托盘", coll, (0, 0, 0.003), (0.080, 0.076, 0.006), mats["alu_cnc"], parent=head, bevel=0.002)

    # 3. Livox Mid-360 Style Finned CNC Base Housing (Ø65 mm x 24 mm)
    bm_cyl("LiDAR铝合金散热底座", coll, (-0.004, 0, 0.018), 0.0325, 0.024, mats["alu_cnc"], parent=head, segs=32)
    # 16 Radial CNC Cooling Fins around base!
    for fi in range(16):
        ang = fi * math.tau / 16.0
        bm_box(f"散热鳍片_{fi}", coll, (-0.004 + 0.033 * math.cos(ang), 0.033 * math.sin(ang), 0.018),
               (0.004, 0.0022, 0.020), mats["alu_dark"], parent=head, rot=(0, 0, ang), bevel=0.0004)

    # 4. Glossy Black Hemispherical/Conical Optical Window + Internal Gold/Silver Risley Prism Ring
    bm_cyl("内部非重复扫描棱镜环", coll, (-0.004, 0, 0.038), 0.021, 0.014, mats["copper"], parent=head, rot=(0, 0.25, 0), segs=24)
    bm_dome = bmesh.new()
    bmesh.ops.create_uvsphere(bm_dome, u_segments=36, v_segments=20, radius=0.0315)
    for v in list(bm_dome.verts):
        if v.co.z < -0.004:
            bm_dome.verts.remove(v)
        else:
            v.co.z *= 0.92
    new_mesh_obj("LiDAR红外透波球罩", bm_dome, coll, mat_ir_dome, parent=head, loc=(-0.004, 0, 0.032), smooth=True)
    # Top machined cap disc on dome apex (signature Mid-360 look!)
    bm_cyl("球罩顶部金属铭牌盖", coll, (-0.004, 0, 0.0605), 0.017, 0.003, mats["alu_dark"], parent=head, segs=24)
    bm_cyl("状态环形绿光LED", coll, (-0.004, 0, 0.0305), 0.0332, 0.0022, mats["led_green"], parent=head, segs=32)

    # 5. Co-Located Short-Baseline (48 mm) Global-Shutter Color & QR Camera (eliminating large parallax!)
    mat_ar_lens = pbr_metal_or_coat("V5_蓝膜光学镜头玻璃", (0.02, 0.06, 0.16), metallic=0.15, roughness=0.03, coat=1.0)
    cam_box = make_empty("共基座短基线色彩与扫码相机", coll, (-0.024, -0.046, 0.022), parent=head)
    bm_box("工业色彩相机CNC壳体", coll, (0, 0, 0), (0.032, 0.028, 0.028), mats["alu_dark"], parent=cam_box, bevel=0.0022)
    for cz in (-0.010, 0.010):
        for cy in (-0.010, 0.010):
            bm_cyl("M2.5面板内六角螺钉", coll, (-0.0165, cy, cz), 0.0014, 0.0018, mats["alu_steel"], parent=cam_box, axis="X", segs=6, smooth=False)
    bm_cyl("全局快门定焦镜头筒", coll, (-0.019, 0, 0), 0.0102, 0.009, mats["alu_cnc"], parent=cam_box, axis="X", segs=28)
    bm_cyl("铝合金消光遮光外环", coll, (-0.0235, 0, 0), 0.0108, 0.003, mats["alu_dark"], parent=cam_box, axis="X", segs=28)
    bm_cyl("多层镀膜凸透镜片", coll, (-0.0232, 0, 0), 0.0074, 0.0022, mat_ar_lens, parent=cam_box, axis="X", segs=24)
    for li in range(6):
        la = li * math.tau / 6.0
        bm_cyl(f"微型偏振补光灯珠_{li}", coll, (-0.0246, 0.0088 * math.cos(la), 0.0088 * math.sin(la)),
               0.0009, 0.0012, mats["led_white"], parent=cam_box, axis="X", segs=10)

    # 6. Open-Halo Branch-Deflecting Roll Cage (hollow top ring so +52 deg upward hemisphere rays are 100% UNOBSTRUCTED!)
    for sx, sy in ((-0.036, -0.033), (-0.036, 0.033), (0.030, -0.033), (0.030, 0.033)):
        bm_cyl("防刮枝护笼不锈钢细立柱", coll, (sx, sy, 0.037), 0.0022, 0.064, mats["alu_steel"], parent=head, segs=14)
    # Build hollow octagonal/torus top deflector halo ring around Z=0.069 using exact endpoint-to-endpoint bm_taper!
    halo_pts = [(-0.036, -0.033), (-0.043, 0.0), (-0.036, 0.033), (-0.003, 0.038),
                (0.030, 0.033), (0.036, 0.0), (0.030, -0.033), (-0.003, -0.038)]
    for hi in range(len(halo_pts)):
        p1 = halo_pts[hi]
        p2 = halo_pts[(hi + 1) % len(halo_pts)]
        bm_taper(f"镂空防刮枝导流顶环_{hi}", coll, (p1[0], p1[1], 0.069), (p2[0], p2[1], 0.069),
                 0.0028, 0.0028, mats["safety_orange"], parent=head, segs=14)
        bm_cyl(f"护笼顶环拐角圆头_{hi}", coll, (p1[0], p1[1], 0.069), 0.0029, 0.003, mats["safety_orange"], parent=head, segs=14)

    # 7. Rear M12 Waterproof Aviation Connector + Braided Shielded Harness into Rover Chassis
    bm_cyl("M12航空防水接头", coll, (0.036, 0, 0.016), 0.0068, 0.022, mats["alu_steel"], parent=head, axis="X", segs=16)
    bm_cyl("高柔屏蔽线束尾套", coll, (0.052, 0.006, 0.012), 0.0044, 0.028, mats["rubber_track"], parent=head, rot=(0, 1.25, 0.3), segs=14)

    # 8. Crisp Non-Repetitive 3D LiDAR Laser Scan Beams + Subtle Translucent Envelope (sweeping canopy, AprilTag & terrain!)
    fan_grp = make_empty("3D激光扫描射线组", coll, (-0.004, 0, 0.046), parent=head)
    mat_beam = make_emissive_or_alpha("V5_激光束亮青线", (0.10, 0.92, 1.00), alpha=0.60, emit_strength=4.2, rough=0.1)
    mat_shell = make_emissive_or_alpha("V5_视场微透包络", (0.12, 0.85, 0.98), alpha=0.042, emit_strength=0.5, rough=0.25)
    ray_dirs = [
        (-0.78, -0.52, 0.56),   # High citrus canopy target fruit
        (-0.74, -0.62, 0.38),   # Mid-upper citrus cluster
        (-0.88, -0.42, 0.25),   # Mid canopy foliage/branch
        (-0.71, -0.33, 0.08),   # Row-head AprilTag fiducial plate!
        (-0.92, -0.05, 0.16),   # Forward corridor lookahead
        (-0.84, 0.28, 0.20),    # Right corridor boundary
        (-0.76, -0.22, -0.18),  # Front-left ground rut/stone obstacle preview
        (-0.80, 0.12, -0.16),   # Front-center ground obstacle preview
    ]
    ray_objs = []
    for ri, (rx, ry, rz) in enumerate(ray_dirs):
        beam = bm_taper(f"激光采样束_{ri}", coll, (0.0, 0.0, 0.0), (rx, ry, rz),
                        0.0009, 0.0018, mat_beam, parent=fan_grp, segs=8)
        ray_objs.append(beam)
    bm_fan = bmesh.new()
    bmesh.ops.create_cone(bm_fan, cap_ends=False, segments=36, radius1=0.032, radius2=0.44, depth=0.76)
    shell = new_mesh_obj("3D激光视场微透包络", bm_fan, coll, mat_shell,
                         parent=fan_grp, loc=(-0.36, -0.16, 0.14), rot=(0, -math.pi / 2 + 0.34, 0.42), smooth=True)
    ray_objs.append(shell)
    return unit, ray_objs


def main():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    mats = build_v3_materials(V3_DIR / "textures_v3")

    c_orch = collection("01_果园环境")
    c_rov = collection("02_主车与前期补充SLAM感知模组")
    c_cam = collection("03_灯光与特写机位")

    orchard = build_orchard_v3(c_orch, mats)

    # Load full realistic CAD rover
    root = make_empty("采摘主车基准", c_rov, (0, 0, 0), size=0.05)
    objects = load_robot(PICK_DIR / "mesh/assembly.json", c_rov, root, skip=(1, 2))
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

    susp_coll = collection("六轮同轴悬架", c_rov)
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
    for side in ("near", "far"):
        controls, origins = make_side(side, root, susp_coll, assets, pal, False)
        links, _ = closure(0.0, 0.0)
        for gname, (ctr, ang) in links.items():
            controls[gname].location = (float(ctr[0]), origins[gname].y, float(ctr[1]))
            controls[gname].rotation_euler = (0.0, -float(ang), 0.0)

    # Rig 6-DOF arm in active scanning/standoff posture + wrist RealSense camera!
    c1, c2, c3, c4, c5, c6 = [Vector(c) for c in J6_CENTERS]
    j1 = pivot("J1", c1, c_rov, root)
    matrix_parent(objects[44], j1)
    j2 = pivot("J2", c2 - c1, c_rov, j1)
    for idx in (59, 60, 61, 62, 63, 64, 65, 68, 79, 80, 81, 82, 83, 103, 104, 109):
        matrix_parent(objects[idx], j2)
    j3 = pivot("J3", c3 - c2, c_rov, j2)
    for idx in (66, 67, 69, 70, 71, 72, 73, 74, 84, 85, 86, 87, 88, 89, 90,
                91, 92, 93, 94, 95, 96, 97, 98, 99, 100, 101, 105, 163):
        matrix_parent(objects[idx], j3)
    j4 = pivot("J4", c4 - c3, c_rov, j3)
    for idx in (106, 107, 111):
        matrix_parent(objects[idx], j4)
    j5 = pivot("J5", c5 - c4, c_rov, j4)
    for idx in (112, 113):
        matrix_parent(objects[idx], j5)
    j6 = pivot("J6", c6 - c5, c_rov, j5)
    for idx in (114, 115, 140):
        matrix_parent(objects[idx], j6)

    addons = build_rover_v3_addons(root, j5, j6, c_rov, mats)
    addons["air_cone"].hide_render = True

    for ji, (jobj, deg) in enumerate(zip((j1, j2, j3, j4, j5, j6), (-18.0, -32.0, 42.0, 18.0, -12.0, 0.0))):
        jobj.rotation_mode = "AXIS_ANGLE"
        jobj.rotation_axis_angle = (math.radians(deg), *Vector(J6_AXES[ji]).normalized())

    # --- MOUNT REALISTIC 3D LIDAR SLAM + CO-LOCATED RGB/QR CAMERA ON PART 35 (X=-0.184, Y=-0.109, Z=0.2717)! ---
    slam_unit, slam_rays = build_realistic_slam_unit(c_rov, root, (-0.184, -0.109, 0.2717), mats)

    # Add a Double-Sided Orchard Row-Station AprilTag Fiducial Stake at (-0.90, -0.44, 0.0)!
    stake = make_empty("果园行首AprilTag工位码立柱", c_orch, (-0.90, -0.44, 0.0))
    stake.rotation_euler = (0, 0, 0.42)  # +X faces rover (+0.72, +0.33), -X faces overview camera (-0.46, -0.88)!
    bm_cyl("镀锌工位立柱杆", c_orch, (0, 0, 0.23), 0.011, 0.46, mats["alu_steel"], parent=stake, segs=18)
    bm_box("铝塑工位码背板", c_orch, (0.0, 0, 0.38), (0.007, 0.138, 0.138), mats["alu_dark"], parent=stake, bevel=0.002)
    bm_q = bmesh.new()
    uv_lay = bm_q.loops.layers.uv.new("UVMap")
    for side_x, rev in ((0.0045, False), (-0.0045, True)):
        qv = [bm_q.verts.new((side_x, -0.062, 0.318)), bm_q.verts.new((side_x, 0.062, 0.318)),
              bm_q.verts.new((side_x, 0.062, 0.442)), bm_q.verts.new((side_x, -0.062, 0.442))]
        if rev:
            qv.reverse()
        qf = bm_q.faces.new(qv)
        for lp, uv in zip(qf.loops, ((0, 0), (1, 0), (1, 1), (0, 1))):
            lp[uv_lay].uv = uv
    new_mesh_obj("AprilTag_36h11双面耐候标牌", bm_q, c_orch, mats["apriltag"], parent=stake, smooth=False)

    # Also add a subtle translucent amber ghost cylinder on Spot A (+0.038, +0.068, 0.300) to illustrate why Spot B beats Spot A!
    mat_ghost_a = make_emissive_or_alpha("候选位A_半透明示意", (1.0, 0.45, 0.05), alpha=0.30, emit_strength=1.2)
    bm_cyl("候选位A_顶板右后对比虚影", c_rov, (0.038, 0.068, 0.332), 0.032, 0.062, mat_ghost_a, parent=root, segs=24)

    setup_lighting_v3(scene, c_cam, samples=44)
    scene.render.resolution_x = 1920
    scene.render.resolution_y = 1080
    scene.render.image_settings.file_format = "PNG"

    # Shot 1: Macro Industrial Product Close-Up of the SLAM + Co-Located Camera on Front-Left Carbon Wing 35 (laser rays hidden for crisp hardware detail!)
    for ro in slam_rays:
        ro.hide_render = True
    cam_close = add_cam("Cam_SLAM_Macro", c_cam, (-0.47, -0.44, 0.43), (-0.185, -0.112, 0.312), lens=54)
    scene.camera = cam_close
    scene.render.filepath = str(OUT_DIR / "preview_01_slam_module_closeup_1080p.png")
    bpy.ops.render.render(write_still=True)

    # Shot 2: Full Rover + Non-Repetitive Laser Beams hitting Canopy & Row AprilTag + Wrist RGB-D Cooperative Overview!
    for ro in slam_rays:
        ro.hide_render = False
    cam_wide = add_cam("Cam_SLAM_Overview", c_cam, (-1.36, -1.32, 0.96), (-0.20, -0.10, 0.46), lens=32)
    scene.camera = cam_wide
    scene.render.filepath = str(OUT_DIR / "preview_02_rover_slam_fov_overview_1080p.png")
    bpy.ops.render.render(write_still=True)

    blend_p = Path(r"C:\Users\Abandon\Desktop\ai factory\zyj3\blender_v4\02_主车SLAM宽敞处前期写实补充建模预览.blend")
    bpy.ops.wm.save_as_mainfile(filepath=str(blend_p), compress=True)
    b1 = Path(str(blend_p) + "1")
    if b1.exists():
        b1.unlink()
    print("PRE-SIMULATION SLAM PREVIEWS COMPLETE!")


if __name__ == "__main__":
    main()
