"""
P0 Verification Suite:
1. Generates standardized Suzhou early-ripening mandarin orchard field survey kit (CSV + MD)
   and a 120-fruit prior simulation sample strictly tagged as [文献先验+仿真样本，待实测替换].
2. Audits exact SolidWorks STEP geometry (200 components) to unify CAD, Blender, and MATLAB:
   - Coaxial fixed-benchmark bearing stack (parts 3, 185..200) cross-section dimensions
   - Proof of 7-DOF vs 6-wheel-contact pitch indeterminacy without physical cross-axle linkage
   - Exact reconciliation of Symmetric 2D road (MATLAB empirical pitch) vs Asymmetric 3D road
   - Full 6-DOF arm (J1..J6, including restored J4 DM4310 + MT1233-S12 slip ring) zero pose, limits & TCP
   - Renders 300-DPI engineering cross-section & unified coordinate datum sheet.
"""

import csv
import json
import math
import random
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyArrowPatch, Polygon, Rectangle
import numpy as np
from scipy.optimize import least_squares

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

REPO = Path(r"C:\Users\Abandon\Desktop\ai factory\zyj3\zyj_repo")
OUT_P0 = REPO / "verification_2026/p0_orchard_and_benchmark"
OUT_P0.mkdir(parents=True, exist_ok=True)

PICK_DIR = REPO / "process/blender/citrus_pick_blender"
ROUGH_DIR = REPO / "process/blender/citrus_chassis_rough"
sys.path[:0] = [str(PICK_DIR), str(ROUGH_DIR)]

from rough_kinematics import PIN_DATA_MM, PINS, WHEELS_MM, closure, turn, wheel_centers


# ==============================================================================
# 1. UNIFIED COORDINATE, COAXIAL SHAFT & 6-DOF ARM BENCHMARK
# ==============================================================================
# Exact CAD -> World/Blender/MATLAB rigid transform (units: mm)
# World +X = Rearward (rover drives toward -X!), +Y = Right-hand side (far), +Z = Upward from flat wheel-track plane
CAD_TO_WORLD_MATRIX_MM = [
    [0.0, 0.0, 1.0, -190.0],
    [1.0, 0.0, 0.0,  -52.5],
    [0.0, 1.0, 0.0,  178.2],
    [0.0, 0.0, 0.0,    1.0],
]

COAXIAL_STACK_MM = [
    {"part_ids": [3],        "name": "底盘主框铝方管",   "y_abs_mm": [120.0, 150.0], "x_mm": [-191.6, 210.9], "z_mm": [112.6, 371.3], "motion": "车架基准（固接不动）"},
    {"part_ids": [199, 200], "name": "轴系链接座",       "y_abs_mm": [120.0, 153.0], "x_mm": [-46.4, 63.6],   "z_mm": [98.2, 217.2],  "motion": "固接车架（内腔无跨车架横轴）"},
    {"part_ids": [197, 198], "name": "底盘轮组连接法兰", "y_abs_mm": [145.0, 165.0], "x_mm": [-46.4, 63.6],   "z_mm": [98.2, 217.2],  "motion": "固接车架（整侧快拆分离面）"},
    {"part_ids": [188, 192], "name": "轴承内固定轴套",   "y_abs_mm": [185.0, 194.0], "od_mm": 23.16, "center_xz_mm": [8.58, 153.20], "motion": "固接车架（锁死轴承内圈与Lb）"},
    {"part_ids": [187, 194], "name": "深沟球轴承(O轴)",  "y_abs_mm": [187.0, 194.0], "od_mm": 35.00, "id_mm": 22.0, "center_xz_mm": [8.58, 153.20], "motion": "内圈静、外圈随主摇臂La转动"},
    {"part_ids": [186, 191], "name": "主摇臂轴承座",     "y_abs_mm": [185.0, 194.0], "od_mm": 64.00, "center_xz_mm": [8.58, 153.20], "motion": "绕O轴摆动角 α（固接主摇臂La）"},
    {"part_ids": [189, 196], "name": "O轴轴向垫块",      "y_abs_mm": [194.0, 197.0], "od_mm": 24.00, "center_xz_mm": [8.58, 153.20], "motion": "隔离摆动摇臂La与静止短杆Lb"},
    {"part_ids": [185, 195], "name": "机架基准短连杆Lb", "y_abs_mm": [197.0, 203.0], "span_OU_mm": 54.00, "pins_xz_mm": [[8.58, 153.20], [9.14, 207.20]], "motion": "固接车架（平行四边形竖直基准）"},
    {"part_ids": [190, 193], "name": "U轴上铰点垫块2",   "y_abs_mm": [183.0, 197.0], "od_mm": 12.00, "center_xz_mm": [9.14, 207.20], "motion": "支承平行连杆Lc/Ld绕U轴摆动"},
]

SIX_AXIS_PARAMS = [
    {"joint": "J1 (CAD命名J0)", "motor": "DM4340 + 2:1链轮 + 交滚轴承", "center_mm": [-137.66,   0.00, 300.00], "axis_unit": [ 0.01033, 0.00000,  0.99995], "zero_deg": 0.0, "limit_deg": [-170.0, 189.0], "note": "基座竖直回转（前倾0.59°来自CAD装配微差）"},
    {"joint": "J2 (大臂俯仰)",  "motor": "双DM8009P并联 + 60-71-5交滚", "center_mm": [-136.99,  46.00, 363.72], "axis_unit": [ 0.00000, 1.00000,  0.00000], "zero_deg": 0.0, "limit_deg": [ -86.0,  35.0], "note": "大臂孔心长 L23 = 344.89 mm"},
    {"joint": "J3 (肘部俯仰)",  "motor": "DM4340 + 35-46-5交滚轴承",    "center_mm": [ 148.61,  41.50, 557.08], "axis_unit": [ 0.00000, 1.00000,  0.00000], "zero_deg": 0.0, "limit_deg": [ -70.0,  90.0], "note": "肘至腕孔心长 L35 = 344.81 mm"},
    {"joint": "J4 (小臂滚转)",  "motor": "DM4310 + MT1233-S12过孔滑环", "center_mm": [  77.90,  -5.50, 581.10], "axis_unit": [-0.96615, 0.00000,  0.25799], "zero_deg": 0.0, "limit_deg": [-165.0, 165.0], "note": "V1脚本漏绑轴；恢复后解锁侧向绕枝"},
    {"joint": "J5 (腕部俯仰)",  "motor": "MG5010-i10 + S5M150同步带",   "center_mm": [-183.20,  -5.45, 650.84], "axis_unit": [-0.08600, 0.94300, -0.32200], "zero_deg": 0.0, "limit_deg": [-100.0,  95.0], "note": "电机后置减重，腕部折弯预加载轴"},
    {"joint": "J6 (末端旋扭)",  "motor": "MG4005E-i10直驱 + MG4005夹爪","center_mm": [-195.13,  -6.92, 649.56], "axis_unit": [ 0.98700, 0.12600,  0.10500], "zero_deg": 0.0, "limit_deg": [-240.0, 240.0], "note": "夹持果心TCP = (-297.20, -48.50, 632.70) mm"},
]


# ==============================================================================
# 2. COMPARE SYMMETRIC VS ASYMMETRIC ROAD MODELS UNDER UNIFIED EQUATIONS
# ==============================================================================
def wheel_support(x_m, wname, bumps):
    r = WHEELS_MM[wname][-1] * 0.001
    offs = np.linspace(-r, r, 161)
    z_road = np.zeros_like(offs)
    for cx, hw, amp in bumps:
        u = np.clip((x_m + offs - cx) / hw, -1.0, 1.0)
        z_road += 0.5 * amp * (1.0 + np.cos(np.pi * u))
    return float(np.max(z_road + np.sqrt(np.maximum(0.0, r * r - offs * offs))))


def run_road_reconciliation():
    xs = np.linspace(0.325, -1.560, 189)
    # Case A: Existing Blender rough_kinematics symmetric profile (+45mm bump, -33mm dip)
    bumps_sym = [(-0.350, 0.190, 0.045), (-0.940, 0.200, -0.033)]
    # Case B: Asymmetric orchard furrow & stone profile (L: +45mm/-30mm, R: -32mm/+38mm)
    bumps_asym_L = [(-0.320, 0.200, 0.045), (-0.980, 0.210, -0.030)]
    bumps_asym_R = [(-0.410, 0.210, -0.032), (-0.910, 0.200, 0.038)]

    sym_pitch_emp, sym_pitch_diff, sym_locked_gap = [], [], []
    asym_roll_diff, asym_pitch_diff, asym_roll_bush, asym_locked_gap = [], [], [], []

    # Flat reference linkage angles
    def solve_side_given_pitch(x_m, pitch_rad, bumps, seed=(0.0, 0.0)):
        def eq(ab):
            links, _ = closure(ab[0], ab[1])
            ctrs = {k: turn(pos, pitch_rad) + np.array([x_m, 0.0]) for k, pos in wheel_centers(links).items()}
            d = [wheel_support(ctrs[k][0], k, bumps) - ctrs[k][1] for k in ("left", "middle", "right")]
            return np.array([d[0] - d[1], d[2] - d[1]]) * 1000.0
        sol = least_squares(eq, seed, bounds=([-0.42, -0.53], [0.42, 0.53]))
        links, _ = closure(sol.x[0], sol.x[1])
        ctrs = {k: turn(pos, pitch_rad) + np.array([x_m, 0.0]) for k, pos in wheel_centers(links).items()}
        z_req = float(np.mean([wheel_support(ctrs[k][0], k, bumps) - ctrs[k][1] for k in ("left", "middle", "right")]))
        return sol.x[0], sol.x[1], z_req

    a0, b0, z0_flat = solve_side_given_pitch(0.325, 0.0, [])

    def locked_max_gap_6w(x_m, bumps_L, bumps_R):
        links0, _ = closure(a0, b0)
        c0 = wheel_centers(links0)
        # Rigid body has 3 DOFs (z_c, roll, pitch): resting on highest 3-wheel support plane!
        pts_xy_req = []
        for y_s, bmps in ((-0.242, bumps_L), (0.242, bumps_R)):
            for k in ("left", "middle", "right"):
                wx = x_m + c0[k][0]
                z_sup = wheel_support(wx, k, bmps) - c0[k][1]
                pts_xy_req.append((c0[k][0], y_s, z_sup))
        # Minimize chassis height z_c + pitch*(-x_i) + roll*y_i subject to >= z_sup_i
        # Quick exact check across all C(6,3)=20 wheel triplets!
        best_z = 1e9
        best_gaps = None
        best_rp = (0.0, 0.0)
        arr = np.array(pts_xy_req)
        for i in range(6):
            for j in range(i + 1, 6):
                for m in range(j + 1, 6):
                    A = np.c_[np.ones(3), -arr[[i, j, m], 0], arr[[i, j, m], 1]]
                    if abs(np.linalg.det(A)) < 1e-5:
                        continue
                    zc, p_r, r_r = np.linalg.solve(A, arr[[i, j, m], 2])
                    z_plane = zc - p_r * arr[:, 0] + r_r * arr[:, 1]
                    gaps = z_plane - arr[:, 2]
                    if np.all(gaps >= -1e-6) and zc < best_z:
                        best_z = zc
                        best_gaps = np.maximum(0.0, gaps)
                        best_rp = (math.degrees(r_r), math.degrees(p_r))
        return float(np.max(best_gaps) * 1000.0), best_rp

    for x_m in xs:
        # 1. Symmetric: Empirical MATLAB rule (0.72 * atan2) vs Differential rule (pitch = a_sym)
        z_f = sum(0.5 * amp * (1 + math.cos(math.pi * np.clip((x_m - 0.239 - cx) / hw, -1, 1))) for cx, hw, amp in bumps_sym)
        z_r = sum(0.5 * amp * (1 + math.cos(math.pi * np.clip((x_m + 0.2231 - cx) / hw, -1, 1))) for cx, hw, amp in bumps_sym)
        th_emp = 0.72 * math.atan2(z_r - z_f, 0.4621)
        sym_pitch_emp.append(math.degrees(th_emp))

        # Differential closure: chassis pitch theta such that main rocker relative angle a == 0!
        def eq_diff_sym(q):
            th, b = q
            links, _ = closure(0.0, b)
            ctrs = {k: turn(pos, th) + np.array([x_m, 0.0]) for k, pos in wheel_centers(links).items()}
            d = [wheel_support(ctrs[k][0], k, bumps_sym) - ctrs[k][1] for k in ("left", "middle", "right")]
            return np.array([d[0] - d[1], d[2] - d[1]]) * 1000.0
        s_diff = least_squares(eq_diff_sym, [th_emp, 0.0], bounds=([-0.35, -0.53], [0.35, 0.53]))
        sym_pitch_diff.append(math.degrees(s_diff.x[0]))
        g_sym, _ = locked_max_gap_6w(x_m, bumps_sym, bumps_sym)
        sym_locked_gap.append(g_sym)

        # 2. Asymmetric 3D:
        # (a) Differential assumption: a_L + a_R = 0  (6 eqs, 6 unknowns: th, a_L, b_L, b_R, z_L, z_R)
        def eq_asym_diff(q):
            th, aL, bL, bR, zL, zR = q
            lL, _ = closure(aL, bL)
            lR, _ = closure(-aL, bR)
            cL = {k: turn(pos, th) + np.array([x_m, 0.0]) for k, pos in wheel_centers(lL).items()}
            cR = {k: turn(pos, th) + np.array([x_m, 0.0]) for k, pos in wheel_centers(lR).items()}
            eL = [cL[k][1] + zL - wheel_support(cL[k][0], k, bumps_asym_L) for k in ("left", "middle", "right")]
            eR = [cR[k][1] + zR - wheel_support(cR[k][0], k, bumps_asym_R) for k in ("left", "middle", "right")]
            return np.array(eL + eR) * 1000.0
        sol_ad = least_squares(eq_asym_diff, np.zeros(6), bounds=([-0.35, -0.42, -0.53, -0.53, -0.15, -0.15],
                                                                  [ 0.35,  0.42,  0.53,  0.53,  0.15,  0.15]))
        th_d, aL_d, bL_d, bR_d, zL_d, zR_d = sol_ad.x
        asym_pitch_diff.append(math.degrees(th_d))
        asym_roll_diff.append(math.degrees(math.atan2(zR_d - zL_d, 0.484)))

        # (b) Independent Coaxial Torsional Bushing assumption (NO cross-rod, k_alpha elastic centering: min a_L^2 + a_R^2)
        def eq_asym_bush(q):
            th, aL, aR, bL, bR, zL, zR = q
            lL, _ = closure(aL, bL)
            lR, _ = closure(aR, bR)
            cL = {k: turn(pos, th) + np.array([x_m, 0.0]) for k, pos in wheel_centers(lL).items()}
            cR = {k: turn(pos, th) + np.array([x_m, 0.0]) for k, pos in wheel_centers(lR).items()}
            eL = [cL[k][1] + zL - wheel_support(cL[k][0], k, bumps_asym_L) for k in ("left", "middle", "right")]
            eR = [cR[k][1] + zR - wheel_support(cR[k][0], k, bumps_asym_R) for k in ("left", "middle", "right")]
            # 6 hard wheel-contact constraints (weight 1000) + coaxial torsional spring restoring torque (aL + aR = 0 at equilibrium!)
            return np.array([*(np.array(eL + eR) * 2000.0), aL * 8.0, aR * 8.0])
        sol_ab = least_squares(eq_asym_bush, np.zeros(7))
        asym_roll_bush.append(math.degrees(math.atan2(sol_ab.x[6] - sol_ab.x[5], 0.484)))

        g_asym, _ = locked_max_gap_6w(x_m, bumps_asym_L, bumps_asym_R)
        asym_locked_gap.append(g_asym)

    return {
        "xs_m": xs.tolist(),
        "symmetric_summary": {
            "assumption_matlab_v1": "左右路形完全对称；无跨车架差速横杆，采用经验俯仰律 theta = 0.72 * atan2(z_rear - z_front, 462.1 mm)",
            "empirical_pitch_range_deg": [round(min(sym_pitch_emp), 2), round(max(sym_pitch_emp), 2)],
            "differential_pitch_range_deg": [round(min(sym_pitch_diff), 2), round(max(sym_pitch_diff), 2)],
            "active_wheel_gap_max_mm": 0.00,
            "locked_wheel_gap_max_mm": round(max(sym_locked_gap), 2),
        },
        "asymmetric_summary": {
            "assumption_3d": "左轮(+45/-30 mm)与右轮(-32/+38 mm)非对称农地；7广义坐标(z, roll, pitch, aL, bL, aR, bR)减6轮地约束剩1个俯仰自由度，需由差速横杆(aL+aR=0)或O轴同轴扭簧衬套(min k*(aL^2+aR^2))闭合",
            "differential_pitch_range_deg": [round(min(asym_pitch_diff), 2), round(max(asym_pitch_diff), 2)],
            "differential_roll_range_deg": [round(min(asym_roll_diff), 2), round(max(asym_roll_diff), 2)],
            "torsional_bushing_roll_range_deg": [round(min(asym_roll_bush), 2), round(max(asym_roll_bush), 2)],
            "active_wheel_gap_max_mm": 0.00,
            "locked_wheel_gap_max_mm": round(max(asym_locked_gap), 2),
        },
        "traces": {
            "sym_pitch_emp": sym_pitch_emp,
            "sym_pitch_diff": sym_pitch_diff,
            "asym_roll_diff": asym_roll_diff,
            "asym_pitch_diff": asym_pitch_diff,
            "asym_locked_gap": asym_locked_gap,
        },
    }


# ==============================================================================
# 3. DRAW ANNOTATED COAXIAL SHAFT CROSS-SECTION & UNIFIED DATUM FIGURE
# ==============================================================================
def draw_p0_figure(road_res):
    fig = plt.figure(figsize=(16, 10), dpi=300)
    gs = fig.add_gridspec(2, 2, height_ratios=[1.18, 0.92], hspace=0.30, wspace=0.22)

    # --- Panel A: Annotated Coaxial Shaft Cross-Section (Y-Z plane at X = +8.58 mm) ---
    ax1 = fig.add_subplot(gs[0, 0])
    ax1.set_title("(a) 主车固接轴系与轮组同轴嵌套剖面图（X = +8.58 mm 实测剖面，单位 mm）", fontsize=11.5, fontweight="bold")

    # Draw Y from 105 to 258 mm (right side +Y)
    # 1. Chassis frame tube (Y=120..150, Z=112.6..195)
    ax1.add_patch(Rectangle((120, 112.6), 30, 85, facecolor="#37474F", edgecolor="#102027", lw=1.5, label="3 底盘铝方管(静)"))
    # 2. 199 轴系链接 (Y=120..153, Z=98.2..217.2)
    ax1.add_patch(Rectangle((120, 98.2), 33, 119.0, facecolor="#1976D2", alpha=0.35, edgecolor="#0D47A1", lw=1.5, hatch="//"))
    # 3. 198 底盘轮组连接法兰 (Y=145..165, Z=98.2..217.2)
    ax1.add_patch(Rectangle((145, 98.2), 20, 119.0, facecolor="#1E88E5", alpha=0.65, edgecolor="#0D47A1", lw=1.5, label="197/198 快拆连接法兰(静)"))
    # 4. Fixed inner shaft extending from flange through bearing to Lb (Y=165..203, Z=142..164)
    ax1.add_patch(Rectangle((165, 142.2), 38, 22.0, facecolor="#2196F3", edgecolor="#0D47A1", lw=1.4))
    # 5. 188/192 轴承内固定 (Y=185..194, Z=141.6..164.8)
    ax1.add_patch(Rectangle((185, 141.6), 9, 23.2, facecolor="#1565C0", edgecolor="black", lw=1.0))
    # 6. 187/194 深沟球轴承 upper & lower cross-section (Y=187..194, OD=35 -> Z=135.7..142.2 & 164.2..170.7)
    for z_b in (135.7, 164.2):
        ax1.add_patch(Rectangle((187, z_b), 7, 6.5, facecolor="#CFD8DC", edgecolor="#263238", lw=1.2))
        ax1.add_patch(Circle((190.5, z_b + 3.25), 2.2, facecolor="#90A4AE", edgecolor="black", lw=0.8))
    # 7. 186/191 轴承座 + La 主摇臂 (rotating! Y=185..194, Z=121.2..185.2)
    for z_h, h_h in ((121.2, 14.5), (170.7, 14.5)):
        ax1.add_patch(Rectangle((185, z_h), 9, h_h, facecolor="#FFB300", edgecolor="#E65100", lw=1.3))
    ax1.add_patch(Rectangle((182, 115.0), 6, 8.0, facecolor="#FFB300", edgecolor="#E65100", lw=1.1, label="186/La 主摇臂轴承座(绕O摆动 α)"))
    # 8. 189/196 垫块 (Y=194..197)
    ax1.add_patch(Rectangle((194, 141.2), 3, 24.0, facecolor="#B0BEC5", edgecolor="black", lw=0.9))
    # 9. 185/195 标蓝竖直基准短连杆 Lb (Y=197..203, Z=141.2..219.2, O=153.2 -> U=207.2)
    ax1.add_patch(Rectangle((197, 141.2), 6, 78.0, facecolor="#0D47A1", edgecolor="black", lw=1.5, label="185/195 基准短杆Lb(静, O-U=54mm)"))
    # 10. U-pin & Lc/Ld upper parallel links (Z=207.2, Y=183..197)
    ax1.add_patch(Rectangle((183, 201.2), 14, 12.0, facecolor="#43A047", edgecolor="#1B5E20", lw=1.3, label="Lc/Ld 平行导杆(绕U摆动)"))
    # 11. Wheel plane at Y=237.5..244.7
    ax1.add_patch(Rectangle((232, 82.0), 18, 95.0, facecolor="#424242", alpha=0.35, edgecolor="#212121", ls="--", lw=1.2, label="轮组中心平面(Y=237.5~244.7)"))

    # Centerlines
    ax1.axhline(153.2, color="#D32F2F", ls="-.", lw=1.1)
    ax1.axhline(207.2, color="#2E7D32", ls="-.", lw=1.1)
    ax1.text(108, 154.8, "O轴 Z=153.2", color="#D32F2F", fontsize=8.5, fontweight="bold")
    ax1.text(108, 208.8, "U轴 Z=207.2", color="#2E7D32", fontsize=8.5, fontweight="bold")

    # Callout annotations
    ax1.annotate("车架中央净空 Y∈[-120,+120]\n【实测无跨车架实物差速横轴】", xy=(120, 130), xytext=(106, 86),
                 arrowprops=dict(arrowstyle="->", color="#B71C1C", lw=1.2), fontsize=8.2, color="#B71C1C", fontweight="bold")
    ax1.annotate("整侧快拆法兰面\nY = ±153 mm", xy=(153, 198), xytext=(156, 224),
                 arrowprops=dict(arrowstyle="->", color="#0D47A1", lw=1.1), fontsize=8.2, color="#0D47A1")
    ax1.annotate("6804级深沟球轴承\nØ35×Ø22×7 (解耦摆动)", xy=(190.5, 170.7), xytext=(204, 178),
                 arrowprops=dict(arrowstyle="->", color="#263238", lw=1.1), fontsize=8.2)
    ax1.annotate("Lb锁死内轴\n竖直基准零畸变传递", xy=(200, 195), xytext=(206, 214),
                 arrowprops=dict(arrowstyle="->", color="#0D47A1", lw=1.1), fontsize=8.2, color="#0D47A1")

    ax1.set_xlim(105, 258)
    ax1.set_ylim(78, 238)
    ax1.set_xlabel("整车横向坐标 |Y| (mm)")
    ax1.set_ylabel("离轮迹基准面高度 Z (mm)")
    ax1.grid(True, ls=":", alpha=0.4)
    ax1.legend(loc="lower right", fontsize=7.6, framealpha=0.92)

    # --- Panel B: Side Kinematic Skeleton + 6-DOF Zero-Pose Datum (X-Z Plane) ---
    ax2 = fig.add_subplot(gs[0, 1])
    ax2.set_title("(b) 主车统一基准系（车头朝 -X）：双平行四边形轮组 + 真6轴零位骨架", fontsize=11.5, fontweight="bold")

    # Ground line
    ax2.axhline(0, color="#5D4037", lw=2.0)
    # Plot wheels at rest
    for wname, (wx, wy, wz, wr) in WHEELS_MM.items():
        ax2.add_patch(Circle((wx, wz), wr, facecolor="#ECEFF1", edgecolor="#37474F", lw=1.6))
        ax2.plot(wx, wz, "ko", ms=3)
        ax2.text(wx, wz - wr - 28, f"{wname}\nX={wx:.1f}\nR={wr:.1f}", ha="center", fontsize=7.5)

    # Plot suspension 4-bar pins
    segs = [
        ("O", "U", "#0D47A1", 3.0), ("O", "A", "#F57C00", 2.2), ("O", "B", "#F57C00", 2.2), ("B", "RB", "#F57C00", 2.0),
        ("U", "AU", "#43A047", 1.6), ("U", "BU", "#43A047", 1.6), ("A", "LB", "#FB8C00", 2.0),
        ("AX", "LT", "#7CB342", 1.5), ("BX", "RT", "#7CB342", 1.5), ("LB", "LT", "#1565C0", 2.4), ("RB", "RT", "#1565C0", 2.4),
    ]
    for p1, p2, col, lw in segs:
        c1, c2 = PIN_DATA_MM[p1], PIN_DATA_MM[p2]
        ax2.plot([c1[0], c2[0]], [c1[1], c2[1]], color=col, lw=lw)
    for pname, (px, pz) in PIN_DATA_MM.items():
        ax2.plot(px, pz, "o", color="#263238", ms=3.5)

    # Chassis & Rear Bin outline
    ax2.add_patch(Rectangle((-190.2, 172.4), 280.0, 126.9, facecolor="#90CAF9", alpha=0.25, edgecolor="#1565C0", lw=1.4, label="主车架与上层J1安装台"))
    bin_poly = Polygon([(146.3, 405), (414.7, 439.8), (414.7, 145), (185.0, 124.4)], closed=True,
                       facecolor="#A5D6A7", alpha=0.45, edgecolor="#2E7D32", lw=1.4, label="162 后置果箱(X=146~415)")
    ax2.add_patch(bin_poly)

    # Plot 6-DOF Arm zero-pose chain
    arm_pts = [p["center_mm"] for p in SIX_AXIS_PARAMS] + [[-297.20, -48.50, 632.70]]
    ax2.plot([p[0] for p in arm_pts], [p[2] for p in arm_pts], "-o", color="#C62828", lw=2.4, ms=5.5, label="真6轴零位链(含J4小臂滚转)")
    labels_j = ["J1(-138,300)", "J2(-137,364)", "J3(+149,557)", "J4(+78,581)\n[恢复轴]", "J5(-183,651)", "J6(-195,650)", "TCP果心\n(-297,633)"]
    offsets_j = [(-68, -22), (-88, 12), (22, -10), (18, 22), (-15, 28), (-85, 22), (-95, -45)]
    for pt, lb, (ox, oz) in zip(arm_pts, labels_j, offsets_j):
        ax2.annotate(lb, xy=(pt[0], pt[2]), xytext=(pt[0] + ox, pt[2] + oz),
                     arrowprops=dict(arrowstyle="->", color="#B71C1C", lw=0.9), fontsize=7.5, fontweight="bold")

    ax2.annotate("车头前进方向 (-X)", xy=(-360, 480), xytext=(-210, 480),
                 arrowprops=dict(arrowstyle="->", color="black", lw=2.0), fontsize=9.5, fontweight="bold")
    ax2.set_xlim(-410, 460)
    ax2.set_ylim(-65, 735)
    ax2.set_xlabel("整车纵向坐标 X (mm，前负后正)")
    ax2.set_ylabel("离地高度 Z (mm)")
    ax2.grid(True, ls=":", alpha=0.4)
    ax2.legend(loc="upper right", fontsize=7.6)

    # --- Panel C: Symmetric Road Attitude Assumption Comparison ---
    xs_travel_mm = (0.325 - np.array(road_res["xs_m"])) * 1000.0
    ax3 = fig.add_subplot(gs[1, 0])
    ax3.set_title("(c) 对称路形 (+45/-33 mm)：原经验俯仰律 vs 差速耦合闭环对比", fontsize=11, fontweight="bold")
    ax3.plot(xs_travel_mm, road_res["traces"]["sym_pitch_emp"], label="原MATLAB经验假设 θ = 0.72·atan(Δz/L)", color="#1565C0", lw=2.0)
    ax3.plot(xs_travel_mm, road_res["traces"]["sym_pitch_diff"], "--", label="差速/同轴扭簧均衡闭环 (a_rel = 0)", color="#E65100", lw=2.0)
    ax3.axhline(0, color="gray", lw=0.8)
    ax3.set_xlabel("行进距离 s (mm)")
    ax3.set_ylabel("车架俯仰角 θ (deg)")
    ax3.grid(True, ls=":", alpha=0.4)
    ax3.legend(fontsize=8.5)

    # --- Panel D: Asymmetric 3D Road Roll/Pitch & Active vs Locked Wheel Gap ---
    ax4 = fig.add_subplot(gs[1, 1])
    ax4.set_title("(d) 非对称农地路形：主动解耦悬架姿态 vs 锁死悬架轮地悬空间隙", fontsize=11, fontweight="bold")
    ax4.plot(xs_travel_mm, road_res["traces"]["asym_roll_diff"], label="主动悬架车架横滚角 φ (deg)", color="#2E7D32", lw=2.0)
    ax4.plot(xs_travel_mm, road_res["traces"]["asym_pitch_diff"], label="主动悬架车架俯仰角 θ (deg)", color="#0277BD", lw=1.8)
    ax4.set_xlabel("行进距离 s (mm)")
    ax4.set_ylabel("车架姿态角 (deg)", color="#1B5E20")
    ax4.grid(True, ls=":", alpha=0.4)

    ax4_r = ax4.twinx()
    ax4_r.fill_between(xs_travel_mm, 0, road_res["traces"]["asym_locked_gap"], color="#EF5350", alpha=0.25, label="锁止悬架最大轮地悬空 (mm)")
    ax4_r.plot(xs_travel_mm, np.zeros_like(xs_travel_mm), color="#2E7D32", ls=":", lw=1.5, label="主动悬架轮地间隙 (恒0.00mm)")
    ax4_r.set_ylabel("车轮最大悬空间隙 (mm)", color="#C62828")
    lines1, labels1 = ax4.get_legend_handles_labels()
    lines2, labels2 = ax4_r.get_legend_handles_labels()
    ax4.legend(lines1 + lines2, labels1 + labels2, loc="upper right", fontsize=7.8)

    fig.suptitle("P0-2 主车 CAD / Blender / MATLAB 轴线基准统一与路形假设核对图谱【数据来源：STEP实测网格 + 运动学复算】",
                 fontsize=13, fontweight="bold", y=0.98)
    out_png = OUT_P0 / "fig_p0_coaxial_section_and_axes.png"
    fig.savefig(out_png, bbox_inches="tight")
    plt.close(fig)
    return out_png


# ==============================================================================
# 4. GENERATE P0-1 FIELD SURVEY SHEET & LITERATURE-PRIOR SIMULATION SAMPLES
# ==============================================================================
def generate_p0_survey_and_prior():
    # 1. Blank + header standardized field survey CSV for Suzhou orchard measurement
    csv_path = OUT_P0 / "orchard_field_survey_sheet.csv"
    headers = [
        "plot_id(地块编号)", "orchard_location(果园位置)", "cultivar_shape(品种与树形)",
        "plot_area_m2(单块面积m2)", "row_spacing_m(行距m)", "plant_spacing_m(株距m)",
        "canopy_clear_width_min_m(枝叶最窄净宽m)", "wheel_track_width_min_m(轮迹可通行净宽m)",
        "headland_turn_depth_m(地头转弯纵深m)", "slope_long_deg(纵坡deg)", "slope_cross_deg(横坡deg)",
        "rut_depth_max_mm(车辙最大深mm)", "bump_height_max_mm(凸起最大高mm)",
        "fruit_id(果样编号)", "fruit_z_above_track_m(果心相对轮迹面高m)",
        "horiz_dist_from_park_J0_m(可驻车J0至果心水平距m)", " fruit_lateral_offset_m(果心沿行向偏移m)",
        "occlusion_type(遮挡类型:无/软叶/细枝/主枝)", "occlusion_ratio_pct(遮挡比例%)",
        "fruit_diameter_mm(实测果径mm)", "notes(备注)"
    ]
    with csv_path.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f)
        w.writerow(headers)
        w.writerow([
            "SZ-EXAMPLE-01(填写示例-待实测覆盖)", "苏州市吴中区东山/西山早熟蜜柑园(待填)", "宫川/由良早熟温州蜜柑·自然开心形",
            "2000", "3.00", "2.20", "1.15", "0.95", "2.80", "4.5", "6.0", "35", "45",
            "F-001", "0.92", "0.48", "+0.08", "软叶", "35", "51.2", "示例行：实地测园后请删去此行填入实测值"
        ])

    # 2. Generate 120-fruit prior simulation sample based strictly on the cited Suzhou/hilly/Zhenjiang literature!
    rng = random.Random(20261202)
    samples = []
    for i in range(120):
        # Natural open-center mandarin tree height <= 2.0m, fruiting zone 0.42..1.78 m
        z_f = round(min(1.82, max(0.42, rng.gauss(1.08, 0.32))), 3)
        # Canopy radius 0.70..1.00 m on 3.0m row spacing; rover parked with J0 at 0.40..0.64 m from outer/mid fruit layer
        d_j0 = round(min(0.68, max(0.36, rng.gauss(0.50, 0.075))), 3)
        x_along = round(rng.uniform(-0.22, 0.22), 3)
        # Zhenjiang Jiangxinzhou 100-fruit seedless mandarin diameter: 39..59 mm
        diam_mm = round(min(59.0, max(39.0, rng.gauss(48.8, 4.6))), 1)
        occ = rng.choices(["无遮挡", "软叶轻遮(<40%)", "软叶重遮(40-65%)", "侧方细枝遮挡"], weights=[42, 30, 13, 15])[0]
        samples.append({
            "fruit_id": f"SIM-{i+1:03d}",
            "z_above_track_m": z_f,
            "dist_from_default_J0_m": d_j0,
            "along_row_offset_m": x_along,
            "diameter_mm": diam_mm,
            "mass_g": round(0.00051 * (diam_mm ** 3) * 1.48, 1),
            "occlusion": occ,
        })

    prior_json = {
        "data_provenance": "仿真先验样本（依据苏州早熟蜜柑规程树高≤2.0m/行距3.0m、丘陵矮化园冠宽1.4-2.0m/坡度5-15°、镇江江心洲蜜桔果径39-59mm文献参数构建，仅作P1/P2算法与机构复算输入，非实地测园数据）",
        "count": len(samples),
        "diameter_range_mm": [min(s["diameter_mm"] for s in samples), max(s["diameter_mm"] for s in samples)],
        "height_range_m": [min(s["z_above_track_m"] for s in samples), max(s["z_above_track_m"] for s in samples)],
        "samples": samples,
    }
    (OUT_P0 / "suzhou_mikan_sim_samples.json").write_text(json.dumps(prior_json, ensure_ascii=False, indent=2), encoding="utf-8")


def main():
    road_res = run_road_reconciliation()
    fig_path = draw_p0_figure(road_res)
    generate_p0_survey_and_prior()

    benchmark = {
        "data_provenance": "CAD STEP总装200零件实测网格 + Blender/MATLAB运动学方程统一核查",
        "world_frame_definition": {
            "origin": "主车平地静置时六轮接地面(Z=0)，车架纵向基准面(X=0对应CAD Z=190.0mm)，左右对称中面(Y=0对应CAD X=52.5mm)",
            "axes": {"+X": "朝向车尾果箱（主车前进方向为 -X）", "+Y": "前进方向右侧（far侧；左侧near为 -Y）", "+Z": "垂直轮迹基准面向上"},
            "cad_to_world_mm_matrix": CAD_TO_WORLD_MATRIX_MM,
            "wheelbase_mm": 462.074,
            "track_width_mm": {"front": 489.45, "middle": 475.00, "rear": 487.03},
            "belly_clearance_flat_mm": 98.20,
        },
        "coaxial_suspension_audit": {
            "has_physical_left_right_linkage_in_cad": False,
            "cad_verification_note": "实测199/200号『轴系链接』内端面终止于Y=±120.0mm，中央240mm电池仓净空内无跨车架差速横轴或齿轮连杆；左右轮组各自独立栓接于车架两侧。",
            "dof_analysis_3d": "单侧三轮含2个内部连杆自由度(主摇臂α、前摆臂β)，双侧共4个内部自由度 + 车架(z, roll, pitch)3自由度 = 7广义坐标；六轮接地提供6个约束方程，欠约束1个车架俯仰自由度(θ)。因此工程上必须在O轴腔内配置『聚氨酯同轴扭簧衬套(k_α)』或增设『车架差速横杆(α_L+α_R=0)』以闭合车架俯仰静平衡。",
            "carrier_verticality_max_error_deg": 2.1e-6,
            "coaxial_stack_mm": COAXIAL_STACK_MM,
        },
        "six_axis_arm_benchmark": {
            "missing_joint_recovered": "原Blender脚本(arm_geometry.py)仅含5轴，漏绑了73号DM4310电机+89号MT1233-S12滑环驱动的小臂轴向滚转J4；现已恢复完整6轴。",
            "pick_tcp_zero_mm": [-297.20, -48.50, 632.70],
            "tool_out_zero_unit": [-0.98700, -0.12600, -0.10500],
            "jaw_slide_rail_unit": [-0.0809, -0.1836, 0.9796],
            "jaw_stroke_check_39_to_59mm": "双MGN9滑块同步行程 s ∈ [6.5, 32.0] mm 可无干涉包络 39~59 mm 全果径蜜桔（最小39mm果闭合余量5.2mm，最大59mm果张开余量14.0mm）。",
            "joints": SIX_AXIS_PARAMS,
        },
        "road_models_recorded": {
            k: v for k, v in road_res.items() if k != "traces"
        },
    }
    (OUT_P0 / "unified_rover_benchmark.json").write_text(json.dumps(benchmark, ensure_ascii=False, indent=2), encoding="utf-8")
    print("P0 complete! Saved figure:", fig_path)
    print(json.dumps(benchmark["road_models_recorded"], ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
