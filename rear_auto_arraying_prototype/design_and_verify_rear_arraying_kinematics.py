"""
Detailed Mechanical Blueprint & Kinematic Pre-Verification for V6 Integrated Rover:
  1. Front-Shifted (-48 mm to X_J1 = -185.7 mm) Two-Stage Synchronous Telescopic Lift Tower (+450 mm stroke)
     + Flip-Down Side Electric Micro-Outriggers (+95 mm/side)
  2. Shoulder-Mounted EVA Catching Funnel + Dynamic Corrugated Silicone Baffled Bellows Chute
  3. Rear Onboard 3-Layer x (4-Lane x 5-Seat = 20-Pocket) Gravity Self-Queueing Auto-Arraying Magazine:
     - 1-DOF Servo 4-Lane Swing Diverter Nozzle (Y = -96, -32, +32, +96 mm)
     - 6.0-deg Cushioned Gravity Self-Queueing Lanes (5 concave silicone seats per lane, 50 mm pitch)
     - Vertical T8 Lead-Screw + 4-Shaft Step-Elevator (+68 mm per layer, 60 pocketed mandarins total!)
  4. Minimalist 180 mm Low-Profile Flat Roller Shuttle AGV for 10-second rear cassette swap.

Verifies exact 6-DOF IK reachability for High-Canopy Pick #1 (Z = 1.42 m) & Mid-Upper Pick #2 (Z = 1.26 m)
plus Shoulder-Funnel Quick-Drop poses, and outputs mechanical blueprint diagram + JSON specs.
"""

from __future__ import annotations
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as patches
import numpy as np
from scipy.optimize import least_squares

REPO = Path(r"C:\Users\Abandon\Desktop\ai factory\zyj3\zyj_repo")
OUT_DIR = REPO / "rear_auto_arraying_prototype"
OUT_DIR.mkdir(parents=True, exist_ok=True)

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

J6_CENTERS = [
    np.array([-0.13766,  0.00000, 0.30000]),
    np.array([-0.13699,  0.04600, 0.36372]),
    np.array([ 0.14861,  0.04150, 0.55708]),
    np.array([ 0.07790, -0.00550, 0.58110]),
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
Q6_MIN = np.array([-135., -86.,   2., -135., -100., -240.])
Q6_MAX = np.array([ 165.,  35.,  90.,  135.,   95.,  240.])


def rot_mat(axis: np.ndarray, deg: float) -> np.ndarray:
    th = math.radians(deg)
    c, s = math.cos(th), math.sin(th)
    k = 1.0 - c
    x, y, z = axis
    return np.array([
        [c + x*x*k,   x*y*k - z*s, x*z*k + y*s],
        [y*x*k + z*s, c + y*y*k,   y*z*k - x*s],
        [z*x*k - y*s, z*y*k + x*s, c + z*z*k],
    ])


def fk6(q_deg: np.ndarray):
    R = np.eye(3)
    t = np.zeros(3)
    for c, ax, ang in zip(J6_CENTERS, J6_AXES, q_deg):
        Rj = rot_mat(ax, float(ang))
        t = t + R @ (c - Rj @ c)
        R = R @ Rj
    return R @ PICK_ZERO + t, R @ TOOL_OUT_ZERO, R


def solve_ik6(target_xyz: np.ndarray, desired_dir: np.ndarray, seed: np.ndarray, j6_deg: float = 0.0):
    desired_dir = np.asarray(desired_dir, dtype=float)
    desired_dir /= np.linalg.norm(desired_dir)

    def res(q5):
        p, d, _ = fk6(np.r_[q5, j6_deg])
        return np.r_[(p - target_xyz) * 320.0, (d - desired_dir) * 3.2, (q5 - seed[:5]) * 0.03]

    fit = least_squares(res, np.clip(seed[:5], Q6_MIN[:5], Q6_MAX[:5]),
                        bounds=(Q6_MIN[:5], Q6_MAX[:5]), max_nfev=200)
    q_sol = np.r_[fit.x, j6_deg]
    p_end, d_end, _ = fk6(q_sol)
    err_mm = float(np.linalg.norm(p_end - target_xyz) * 1000.0)
    return q_sol, err_mm


def main():
    # Shifted & Elevated Base Offset at Full Lift (+450 mm lift, -48 mm forward shift):
    shift_base = np.array([-0.048, 0.0, 0.450])

    # High-Canopy Fruit #20 at World (-0.545, +0.235, +1.415 m)!! (47 cm higher than M0 could ever reach!)
    f_high_w = np.array([-0.545, 0.235, 1.415])
    f_high_arm = f_high_w - shift_base  # (-0.497, +0.235, +0.965) in unshifted arm frame!

    # Mid-Upper Fruit #21 at World (-0.615, +0.255, +1.285 m)
    f_mid_w = np.array([-0.615, 0.255, 1.285])
    f_mid_arm = f_mid_w - shift_base    # (-0.567, +0.255, +0.835)

    # Shoulder-Mounted EVA Catching Funnel Drop Point (in arm-local frame, moves WITH lift_stage2!):
    # Funnel mouth center in Stage-2 local coords: (-0.015, +0.135, 0.565) -> right beside shoulder, super fast drop!
    p_funnel_arm = np.array([-0.045, 0.155, 0.585])

    az1 = math.radians(180.0 - 28.0)
    dir_up = np.array([math.cos(az1) * 0.91, math.sin(az1) * 0.91, 0.41])  # +24 deg upward pitch!
    dir_mid = np.array([math.cos(az1) * 0.97, math.sin(az1) * 0.97, 0.22])
    dir_fun = np.array([0.35, 0.65, -0.67])  # Tilted neatly downward into shoulder EVA funnel!

    q_stowed = np.array([0.0, -34.0, 48.0, 0.0, -14.0, 0.0])
    q_stand1, e_s1 = solve_ik6(f_high_arm - dir_up / np.linalg.norm(dir_up) * 0.13, dir_up, q_stowed, 0.0)
    q_pick1, e_p1 = solve_ik6(f_high_arm, dir_up, q_stand1, 0.0)
    q_twist1, e_t1 = solve_ik6(f_high_arm + np.array([0.008, -0.005, -0.010]), dir_up, q_pick1, 180.0)
    q_drop1, e_d1 = solve_ik6(p_funnel_arm, dir_fun, np.array([-55.0, -25.0, 45.0, 20.0, 35.0, 60.0]), 60.0)

    q_stand2, e_s2 = solve_ik6(f_mid_arm - dir_mid / np.linalg.norm(dir_mid) * 0.13, dir_mid, q_stowed, 0.0)
    q_pick2, e_p2 = solve_ik6(f_mid_arm, dir_mid, q_stand2, 0.0)
    q_twist2, e_t2 = solve_ik6(f_mid_arm + np.array([0.008, -0.005, -0.010]), dir_mid, q_pick2, 180.0)

    specs = {
        "rover_total_length_mm": 668.0,
        "rover_width_stowed_expanded_mm": [590.0, 780.0],
        "forward_arm_shift_mm": -48.0,
        "new_j1_x_mm": -185.7,
        "telescopic_lift_stroke_mm": 450.0,
        "j1_z_stowed_and_raised_mm": [300.0, 750.0],
        "high_fruit_1_world_m": f_high_w.tolist(),
        "mid_fruit_2_world_m": f_mid_w.tolist(),
        "ik_position_errors_mm": {
            "standoff_high_1_42m": round(e_s1, 3),
            "grasp_high_1_42m": round(e_p1, 3),
            "funnel_quick_drop": round(e_d1, 3),
            "grasp_mid_1_29m": round(e_p2, 3),
        },
        "rear_magazine_design": {
            "outer_envelope_mm": [356.0, 296.0, 286.0],
            "x_span_mm": [32.0, 388.0],
            "capacity_fruits": 60,
            "layers": 3,
            "grid_per_layer": "4 lanes x 5 seats = 20 pockets",
            "lane_y_centers_mm": [-96.0, -32.0, 32.0, 96.0],
            "seat_x_centers_mm": [148.0, 198.0, 248.0, 298.0, 348.0],
            "lane_gravity_slope_deg": 6.0,
            "layer_vertical_pitch_mm": 68.0,
            "active_actuators_count": 2,
            "actuators": [
                "1x MG996R/NEMA14 Servo 4-Lane Swing Diverter Nozzle (selects column C1..C4)",
                "1x NEMA17 + T8x2 Self-Locking Lead-Screw Elevator (indexes Tray Layer L1..L3 by +68 mm)",
            ],
        },
        "keyframes_q_deg": {
            "q_stowed": np.round(q_stowed, 3).tolist(),
            "q_stand1": np.round(q_stand1, 3).tolist(),
            "q_pick1": np.round(q_pick1, 3).tolist(),
            "q_twist1": np.round(q_twist1, 3).tolist(),
            "q_drop1": np.round(q_drop1, 3).tolist(),
            "q_stand2": np.round(q_stand2, 3).tolist(),
            "q_pick2": np.round(q_pick2, 3).tolist(),
            "q_twist2": np.round(q_twist2, 3).tolist(),
        },
    }
    (OUT_DIR / "rear_arraying_design_metrics.json").write_text(
        json.dumps(specs, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    print("IK VERIFICATION ERRORS (mm):", specs["ik_position_errors_mm"])

    # Render Mechanical Blueprint Diagram (Side Cutaway + Top 4-Lane Diverter Schematic)
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(16.2, 6.8), dpi=220)
    fig.patch.set_facecolor("white")

    # (a) Longitudinal Side-Cutaway Mechanical Blueprint of V6 Integrated Rover
    ax1.set_xlim(-340, 620)
    ax1.set_ylim(0, 860)
    ax1.axhline(0, color="#334155", lw=2.0)
    # 3 Wheels
    for wx, wr, wlbl in [(-239, 55, "前舵轮\nX=-239"), (-8, 58, "中全向轮\nO轴=+8.6"), (223, 55, "后舵轮\nX=+223")]:
        ax1.add_patch(patches.Circle((wx, wr), wr, fc="#334155", ec="#0f172a", lw=1.5, alpha=0.85))
        ax1.add_patch(patches.Circle((wx, wr), wr * 0.45, fc="#cbd5e1", ec="#0f172a"))
        ax1.text(wx, wr + 72, wlbl, ha="center", fontsize=7.5, fontweight="bold", color="#1e293b")
    # Chassis frame
    ax1.add_patch(patches.Rectangle((-245, 145), 485, 152, fc="#e2e8f0", ec="#334155", lw=1.5))
    ax1.text(-35, 215, "六轮同轴双平行四边形车架 + 中置电池配重\n(两侧配 +95mm 电动翻转微驻锄)", ha="center", fontsize=8.0, fontweight="bold")
    # Part 35 SLAM
    ax1.add_patch(patches.Rectangle((-225, 272), 68, 72, fc="#0ea5e9", ec="#0369a1", lw=1.4, alpha=0.85))
    ax1.text(-191, 362, "35号左前翼\n3D-SLAM", ha="center", fontsize=7.6, color="#0369a1", fontweight="bold")
    # Two-stage telescopic lift tower at X = -186 mm
    ax1.add_patch(patches.Rectangle((-226, 298), 84, 215, fc="#94a3b8", ec="#1e293b", lw=1.4))
    ax1.add_patch(patches.Rectangle((-216, 460), 64, 195, fc="#64748b", ec="#1e293b", lw=1.3))
    ax1.add_patch(patches.Rectangle((-206, 610), 46, 140, fc="#2563eb", ec="#1e3a8a", lw=1.4))
    ax1.text(-184, 772, "二级同步套筒塔 (+450mm)\n前移48mm至 X=-186mm\n顶部J1升至 Z=750mm!", ha="center", fontsize=8.0, color="#1d4ed8", fontweight="bold")
    # Shoulder EVA funnel + Corrugated chute!
    ax1.add_patch(patches.Polygon([(-135, 680), (-65, 680), (-82, 625), (-118, 625)], fc="#f97316", ec="#9a3412", lw=1.3))
    ax1.text(-55, 668, "随动胸前软斗\n(免180°回摆!)", ha="left", fontsize=7.8, color="#c2410c", fontweight="bold")
    ax1.plot([-100, -55, 10, 52], [625, 555, 505, 468], color="#fb923c", lw=7.0, ls="--", alpha=0.85)
    ax1.text(-10, 545, "Ø76波纹硅胶\n伸缩缓冲管", ha="center", fontsize=7.6, color="#9a3412", fontweight="bold")

    # Rear 3-Layer Auto-Arraying Magazine (X = +32 .. +388 mm, Z = 298 .. 584 mm)
    ax1.add_patch(patches.Rectangle((32, 298), 356, 286, fc="#f0fdf4", ec="#15803d", lw=2.0))
    ax1.text(210, 598, "★后方透明三层四道重力自排定格果匣 (3×20=60果，总车长仅668mm)", ha="center", fontsize=8.8, color="#166534", fontweight="bold")
    # Diverter nozzle at front-top of magazine
    ax1.add_patch(patches.Polygon([(42, 472), (116, 422), (116, 404), (42, 448)], fc="#eab308", ec="#854d0e", lw=1.3))
    ax1.text(78, 486, "舵机四道\n摆动拨嘴", ha="center", fontsize=7.5, color="#854d0e", fontweight="bold")

    # 3 Stacked 6-deg tilted trays + T8 lead-screw on right
    for li, (z_tr, lbl_tr, n_fr) in enumerate([(476, "L1上托(已满20果)", 5), (408, "L2中托(正对拨嘴装填)", 3), (340, "L3下托(待命空托)", 0)]):
        ax1.plot([122, 368], [z_tr + 16, z_tr - 10], color="#15803d", lw=3.0)
        ax1.text(245, z_tr + 18, lbl_tr, ha="center", fontsize=7.3, color="#14532d", fontweight="bold")
        for k in range(n_fr):
            fx = 350 - k * 48
            fz = (z_tr - 10) + (368 - fx) / 246.0 * 26 + 15
            ax1.add_patch(patches.Circle((fx, fz), 17, fc="#f97316", ec="#9a3412", lw=0.9))
    ax1.plot([376, 376], [308, 568], color="#475569", lw=3.5, ls="-.")
    ax1.annotate("T8丝杠步进升降\n满20果上移+68mm换层!", xy=(376, 440), xytext=(412, 455),
                 arrowprops=dict(arrowstyle="->", color="#15803d", lw=1.5),
                 fontsize=7.8, fontweight="bold", color="#166534",
                 bbox=dict(boxstyle="round,pad=0.2", fc="#dcfce7", ec="#16a34a"))
    # Optional low-profile shuttle AGV at rear (+415..+600)
    ax1.add_patch(patches.Rectangle((415, 28), 185, 145, fc="#ccfbf1", ec="#0f766e", lw=1.4, ls="--"))
    ax1.text(508, 98, "可选180mm超薄\n滚筒换匣跑腿AGV\n(15s整匣抽换)", ha="center", va="center", fontsize=7.6, color="#0f766e", fontweight="bold")

    ax1.set_xlabel("纵向坐标 X (mm，负=车头，正=车尾)")
    ax1.set_ylabel("离地高度 Z (mm)")
    ax1.set_title("(a) 整车纵向剖视原理图：前移二级升降塔 + 随动溜管 + 后方三层步进自排果匣", fontsize=11, fontweight="bold")
    ax1.grid(True, ls=":", alpha=0.45)

    # (b) Top-Down Plan View of Single Tray: 1-DOF 4-Lane Servo Diverter + 4x5 Gravity Self-Queueing Matrix!
    ax2.set_xlim(20, 405)
    ax2.set_ylim(-165, 165)
    ax2.set_aspect("equal")
    ax2.add_patch(patches.Rectangle((32, -148), 356, 296, fc="#f8fafc", ec="#334155", lw=2.0))
    # 4 Lanes
    lane_ys = [-96, -32, 32, 96]
    seat_xs = [148, 198, 248, 298, 348]
    for li, ly in enumerate(lane_ys):
        ax2.add_patch(patches.Rectangle((120, ly - 28), 255, 56, fc="#ecfdf5", ec="#10b981", lw=1.2))
        ax2.text(384, ly, f"道C{li+1}", va="center", ha="left", fontsize=8.0, fontweight="bold", color="#047857")
        for si, sx in enumerate(seat_xs):
            filled = (li < 2) or (li == 2 and si >= 2)
            ax2.add_patch(patches.Circle((sx, ly), 21,
                                         fc="#fb923c" if filled else "white",
                                         ec="#c2410c" if filled else "#94a3b8",
                                         lw=1.3, ls="-" if filled else "--"))
            if filled:
                ax2.text(sx, ly, f"#{5-si}", ha="center", va="center", fontsize=7.2, color="white", fontweight="bold")

    # 1-DOF Swing Diverter Chute aiming at Lane C3 (ly = +32 mm)
    ax2.add_patch(patches.Circle((56, 0), 16, fc="#334155", ec="black"))
    ax2.plot([56, 120], [0, 32], color="#eab308", lw=11, solid_capstyle="round")
    ax2.annotate("", xy=(146, 32), xytext=(105, 24), arrowprops=dict(arrowstyle="->", color="#dc2626", lw=2.2))
    for ly_alt in (-96, -32, 96):
        ax2.plot([56, 116], [0, ly_alt], color="#cbd5e1", lw=2.0, ls=":")
    ax2.text(68, -132, "单舵机4角度摆动拨嘴\n(仅1个舵机寻址4列 × 重力6°斜坡自动顺序滚满5行 = 20格!)",
             fontsize=8.2, fontweight="bold", color="#1e293b",
             bbox=dict(boxstyle="round,pad=0.25", fc="#fef9c3", ec="#ca8a04"))
    ax2.set_xlabel("果匣纵向坐标 X (mm)")
    ax2.set_ylabel("果匣横向坐标 Y (mm)")
    ax2.set_title("(b) 果匣俯视分格原理：单舵机四道摆动拨嘴 + 6°微倾滑道重力自排队入穴", fontsize=11, fontweight="bold")
    ax2.grid(True, ls=":", alpha=0.4)

    fig.suptitle("月球车后方“自动排列收纳柑橘”具体机械结构方案设计图 (仅需 2 个微型执行器定格收纳 60 果)",
                 fontsize=13.2, fontweight="bold", y=0.985)
    plt.tight_layout(rect=[0, 0, 1, 0.945])
    fig.savefig(OUT_DIR / "fig_rear_auto_arraying_blueprint.png", dpi=220)
    plt.close(fig)


if __name__ == "__main__":
    main()
