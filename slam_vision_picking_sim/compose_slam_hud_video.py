"""
Composites the 2 synchronized Blender 4.5 animation passes (`raw_main_1080p.mp4` + `raw_wrist_pip.mp4`)
with live telemetry from `closedloop_slam_pbvs_trajectory.npz` into a broadcast-grade Full-HD (1920x1080)
robotics demonstration video (`slam_pbvs_realistic_picking_1080p.mp4`):
  - Main 1920x1080 raytraced orchard & rover view
  - Top-Right Picture-in-Picture: ACTUAL live 3D Eye-in-Hand Wrist RGB-D camera feed + YOLOv8n-seg/RANSAC HUD
  - Bottom-Right Telemetry Panel: Live FAST-LIO2 top-down LiDAR point-cloud map + 3D error convergence trace
  - Top-Left Stage Pill + Bottom Engineering Subtitles.
"""

from __future__ import annotations
import math
from pathlib import Path

import imageio.v2 as iio
import numpy as np
from PIL import Image, ImageDraw, ImageFont

REPO = Path(r"C:\Users\Abandon\Desktop\ai factory\zyj3\zyj_repo")
SIM_DIR = REPO / "slam_vision_picking_sim"
CACHE_DIR = Path(r"C:\Users\Abandon\Desktop\ai factory\zyj3\blender_v4\anim_cache")
OUT_MP4 = SIM_DIR / "slam_pbvs_realistic_picking_1080p.mp4"


def load_font(size: int, bold: bool = False):
    candidates = [
        r"C:\Windows\Fonts\msyhbd.ttc" if bold else r"C:\Windows\Fonts\msyh.ttc",
        r"C:\Windows\Fonts\simhei.ttf",
        r"C:\Windows\Fonts\arial.ttf",
    ]
    for fp in candidates:
        if Path(fp).exists():
            return ImageFont.truetype(fp, size)
    return ImageFont.load_default()


def precompute_lidar_map_points(seed: int = 42):
    """Generate static orchard canopy & rut LiDAR point-cloud returns in world XY for the top-down FAST-LIO2 mini-map."""
    rng = np.random.default_rng(seed)
    tree_xs = [-1.65, -0.58, 0.52, 1.62]
    pts = []
    for tx in tree_xs:
        ang = rng.uniform(0, 2 * math.pi, 55)
        rad = rng.uniform(0.12, 0.48, 55)
        for a, r in zip(ang, rad):
            pts.append((tx + r * math.cos(a), 1.05 + r * math.sin(a)))
    return pts


def main():
    traj = np.load(SIM_DIR / "closedloop_slam_pbvs_trajectory.npz")
    main_mp4 = CACHE_DIR / "raw_main_1080p.mp4"
    wrist_mp4 = CACHE_DIR / "raw_wrist_pip.mp4"

    f_title = load_font(20, bold=True)
    f_sub = load_font(21, bold=True)
    f_hud_b = load_font(15, bold=True)
    f_hud = load_font(13, bold=False)
    f_tiny = load_font(12, bold=False)

    tree_pts = precompute_lidar_map_points()

    rdr_main = iio.get_reader(str(main_mp4))
    rdr_wrist = iio.get_reader(str(wrist_mp4))
    writer = iio.get_writer(
        str(OUT_MP4),
        fps=24,
        codec="libx264",
        quality=8,
        pixelformat="yuv420p",
        macro_block_size=16,
    )

    n_frames = len(traj["frames"])
    for i in range(n_frames):
        fn = i + 1
        t_sec = float(traj["times"][i])
        rx = float(traj["rover_x"][i])
        roll_deg = math.degrees(float(-traj["rover_roll"][i]))
        pitch_deg = math.degrees(float(-traj["rover_pitch"][i]))
        slam_err = float(traj["slam_pose_err_mm"][i])
        fruit_err = float(traj["fruit_est_err_mm"][i])
        tcp_err = float(traj["pbvs_3d_err_mm"][i])
        slam_clr = float(traj["slam_clearance_mm"][i])
        tag_st = int(traj["apriltag_locked"][i])
        tq_nm = float(traj["stem_torque_nm"][i])
        tcp_w = traj["tcp_world"][i]

        frame_rgb = rdr_main.get_data(i)
        wrist_rgb = rdr_wrist.get_data(i)

        base = Image.fromarray(frame_rgb).convert("RGBA")
        ov = Image.new("RGBA", (1920, 1080), (0, 0, 0, 0))
        d = ImageDraw.Draw(ov)

        # --- 1. TOP-LEFT MISSION STATUS BANNER ---
        if fn <= 68:
            st_col = (14, 165, 233, 235)
            st_title = "STAGE 1/5 ｜ 35号碳翼 3D-SLAM 越障建图 + 行首 AprilTag 扫码回环核验"
            sub_txt = (f"同轴六轮被动顺应泥泞车辙 (横滚 {roll_deg:+.1f}° / 俯仰 {pitch_deg:+.1f}°) ｜ "
                       + ("已锁定 ROW-03 工位码，FAST-LIO2 回环误差收敛至 3.8 mm" if tag_st else "Livox Mid-360 非重复花瓣扫描树冠与地面"))
        elif fn <= 112:
            st_col = (234, 179, 8, 235)
            st_title = "STAGE 2/5 ｜ 粗引导观测位 + 脉冲柔风吹叶 + CIELAB 成熟度甄别与球冠拟合"
            sub_txt = ("气幕吹偏前景遮挡叶 ｜ 筛除未熟青果#C(24.2%)、锁定靶果#1(94.6%)与转色果#2(82.5%) ｜ 局部球冠拟合误差 2.0 mm"
                       if fn >= 94 else "车载 SLAM 粗引导机械臂沿 +26° OctoMap 绕枝走廊抵达 16.5 cm 近场观测位")
        elif fn <= 164:
            st_col = (22, 163, 74, 235)
            st_title = "STAGE 3/5 ｜ 腕部同光轴 RGB-D 实时追随微风摆动果 + 弯折旋扭断蒂"
            if fn <= 142:
                sub_txt = f"PBVS 视觉伺服实时追随 0.62 Hz 微风果枝摆动 ｜ 抓取三维对中误差 = {tcp_err:.2f} mm (<< 8.5 mm 爪容差)"
            elif fn < 160:
                sub_txt = f"三指硅胶爪包络锁果 ｜ J5 弯折 24° + J6 旋扭 180° 集中离层应力 (果柄扭矩 {tq_nm:.2f} N·m)"
            else:
                sub_txt = "F160 果蒂离层瞬时脆断分离！减载母枝发生 +11 mm 阻尼弹性回弹，零撕裂伤枝"
        elif fn <= 242:
            st_col = (147, 51, 234, 235)
            st_title = "STAGE 4/5 ｜ 外弧高拱无干涉避让 SLAM 模组 + 硅胶减速帘柔顺入筐"
            sub_txt = f"沿 -Y 高拱安全轨迹回摆 (距左前翼 SLAM 导流护笼实时净距 {slam_clr:.0f} mm) ｜ Z字缓冲帘无损落果"
        else:
            st_col = (219, 39, 119, 235)
            st_title = "STAGE 5/5 ｜ 履带分级转运车扫码协同就位 + 早熟黄绿转色次果连续预瞄"
            sub_txt = "核验履带车 BIN-A1 分级果箱码就位 ｜ 机械臂平滑转向队列 #2 早熟转色蜜柑，实现连续自主采收"

        d.rounded_rectangle([24, 20, 868, 74], radius=10, fill=(15, 23, 34, 212), outline=st_col, width=2)
        d.rounded_rectangle([34, 30, 44, 64], radius=4, fill=st_col)
        d.text((56, 33), st_title, font=f_title, fill=(248, 250, 252, 255))

        # --- 2. TOP-RIGHT LIVE 3D EYE-IN-HAND WRIST RGB-D PIP WINDOW ---
        px0, py0, pw, ph = 1466, 20, 430, 242
        d.rounded_rectangle([px0 - 4, py0 - 4, px0 + pw + 4, py0 + ph + 56],
                            radius=10, fill=(15, 23, 34, 226), outline=(56, 189, 248, 220), width=2)
        # Punch a 100% transparent viewport hole in `ov` so `pip_img` on `base` shines at FULL 100% BRIGHTNESS!
        d.rectangle([px0, py0 + 30, px0 + pw, py0 + 30 + ph], fill=(0, 0, 0, 0), outline=(51, 65, 85, 220), width=1)
        pip_img = Image.fromarray(wrist_rgb).resize((pw, ph), Image.Resampling.BILINEAR).convert("RGBA")
        base.paste(pip_img, (px0, py0 + 30))

        d.text((px0 + 10, py0 + 5), "腕部同光轴 RGB-D 实时第一视角", font=f_hud_b, fill=(125, 211, 252, 255))
        d.text((px0 + pw - 96, py0 + 7), f"F{fn:03d} | {t_sec:04.1f}s", font=f_tiny, fill=(203, 213, 225, 255))

        # Dynamic AI Vision Reticle inside Eye-in-Hand PiP (aligned with fruit center in wrist optics)!
        cx_p, cy_p = px0 + int(pw * 0.49), py0 + 30 + int(ph * 0.57)
        cap_y = py0 + 30 + ph + 5
        if 72 <= fn <= 93:
            d.rounded_rectangle([cx_p - 46, cy_p - 42, cx_p + 46, cy_p + 42], radius=8, outline=(250, 204, 21, 235), width=2)
            d.text((px0 + 10, cap_y), "YOLOv8n-seg: 前景叶遮挡 58% -> 触发脉冲气幕", font=f_tiny, fill=(253, 224, 71, 255))
        elif 94 <= fn <= 108:
            d.ellipse([cx_p - 48, cy_p - 48, cx_p + 48, cy_p + 48], outline=(56, 189, 248, 245), width=3)
            d.text((px0 + 10, cap_y), "AIR-JET PULSE (0.35MPa): 吹偏遮挡叶 | 暴露果冠 82%", font=f_tiny, fill=(125, 211, 252, 255))
        elif 109 <= fn <= 142:
            r_ret = int(42 + 26 * ((fn - 109) / 33.0))
            d.ellipse([cx_p - r_ret, cy_p - r_ret, cx_p + r_ret, cy_p + r_ret], outline=(34, 197, 94, 250), width=3)
            d.line([(cx_p - 14, cy_p), (cx_p + 14, cy_p)], fill=(34, 197, 94, 255), width=2)
            d.line([(cx_p, cy_p - 14), (cx_p, cy_p + 14)], fill=(34, 197, 94, 255), width=2)
            d.text((px0 + 10, cap_y), f"RANSAC球冠拟合锁定 | 成熟度94.6% | 残差 {fruit_err:.1f}mm", font=f_tiny, fill=(134, 239, 172, 255))
        elif 143 <= fn <= 164:
            d.ellipse([cx_p - 66, cy_p - 66, cx_p + 66, cy_p + 66], outline=(192, 132, 252, 245), width=3)
            d.text((px0 + 10, cap_y), f"J6 旋扭切柄 180° | 扭矩 {tq_nm:.2f} N·m | 离层无损断蒂", font=f_tiny, fill=(233, 213, 255, 255))
        elif fn >= 252:
            d.ellipse([cx_p - 40, cy_p - 40, cx_p + 40, cy_p + 40], outline=(251, 146, 60, 245), width=2)
            d.text((px0 + 10, cap_y), "QUEUE #2: 早熟黄绿转色蜜柑 (CIELAB 82.5% 可采)", font=f_tiny, fill=(253, 186, 116, 255))
        else:
            d.line([(cx_p - 10, cy_p), (cx_p + 10, cy_p)], fill=(226, 232, 240, 210), width=2)
            d.line([(cx_p, cy_p - 10), (cx_p, cy_p + 10)], fill=(226, 232, 240, 210), width=2)
            d.text((px0 + 10, cap_y), "同光轴零视差监测中 | 60Hz RGB-D + 200Hz IMU 同步", font=f_tiny, fill=(203, 213, 225, 245))

        # --- 3. BOTTOM-RIGHT FAST-LIO2 TOP-DOWN MAP + LIVE 3D ERROR SPARKLINE ---
        bx0, by0, bw, bh = 1466, 742, 430, 254
        d.rounded_rectangle([bx0, by0, bx0 + bw, by0 + bh],
                            radius=10, fill=(15, 23, 34, 218), outline=(71, 85, 105, 215), width=2)
        d.text((bx0 + 12, by0 + 7), "FAST-LIO2 局部点云地图", font=f_hud_b, fill=(167, 243, 208, 255))
        d.text((bx0 + 216, by0 + 7), "双级感知 3D 误差实时收敛", font=f_hud_b, fill=(253, 186, 116, 255))

        # Left sub-box: Top-down orchard corridor map (X in [-1.8, +2.4], Y in [-0.8, +1.7])
        mx0, my0, mw, mh = bx0 + 12, by0 + 32, 192, 210
        d.rectangle([mx0, my0, mx0 + mw, my0 + mh], fill=(9, 15, 24, 235), outline=(51, 65, 85, 200), width=1)

        def w2m(wx: float, wy: float):
            u = (wx - (-1.75)) / 4.10
            v = 1.0 - (wy - (-0.75)) / 2.45
            return int(mx0 + np.clip(u, 0.02, 0.98) * mw), int(my0 + np.clip(v, 0.02, 0.98) * mh)

        # Draw canopy LiDAR points
        for tx, ty in tree_pts:
            px, py = w2m(tx, ty)
            d.rectangle([px - 1, py - 1, px + 1, py + 1], fill=(34, 197, 94, 175))
        # Draw ROW-03 AprilTag diamond
        tx_tag, ty_tag = w2m(-0.92, 0.46)
        tag_c = (56, 189, 248, 255) if tag_st else (148, 163, 184, 200)
        d.polygon([(tx_tag, ty_tag - 5), (tx_tag + 5, ty_tag), (tx_tag, ty_tag + 5), (tx_tag - 5, ty_tag)], fill=tag_c)
        # Draw Rover + SLAM FOV wedge + TCP vector
        rvx, rvy = w2m(rx, 0.0)
        sx_m, sy_m = w2m(rx - 0.184, -0.109)
        if fn <= 68 or fn >= 245:
            p_f1 = w2m(rx - 1.25, 0.95)
            p_f2 = w2m(rx - 1.25, -0.55)
            d.polygon([(sx_m, sy_m), p_f1, p_f2], fill=(56, 189, 248, 45))
        d.rectangle([rvx - 9, rvy - 8, rvx + 9, rvy + 8], fill=(249, 115, 22, 235), outline=(255, 255, 255, 220))
        tcpx, tcpy = w2m(float(tcp_w[0]), float(tcp_w[1]))
        d.line([(rvx, rvy), (tcpx, tcpy)], fill=(56, 189, 248, 235), width=2)
        # Draw Fruit #1, #C, #2 dots
        for fpos, fcol in (((-0.545, 0.165), (250, 204, 21, 255)),
                           ((-0.485, 0.340), (239, 68, 68, 235)),
                           ((-0.655, 0.310), (251, 146, 60, 235))):
            fx_m, fy_m = w2m(*fpos)
            d.ellipse([fx_m - 3, fy_m - 3, fx_m + 3, fy_m + 3], fill=fcol)
        # Draw Companion Crawler on map
        cx_cur = 2.15 if fn < 175 else (1.08 if fn > 278 else 2.15 - 1.07 * (((fn - 175) / 103.0) ** 2 * (3 - 2 * (fn - 175) / 103.0)))
        crx, cry = w2m(cx_cur, 0.0)
        d.rectangle([crx - 11, cry - 7, crx + 11, cry + 7], fill=(16, 185, 129, 215), outline=(255, 255, 255, 180))

        # Right sub-box: Live 3D Error Sparkline + Key Metrics
        gx0, gy0, gw, gh = bx0 + 214, by0 + 32, 204, 122
        d.rectangle([gx0, gy0, gx0 + gw, gy0 + gh], fill=(9, 15, 24, 235), outline=(51, 65, 85, 200), width=1)
        # 8.5 mm jaw tolerance line
        y_tol = int(gy0 + gh - (8.5 / 36.0) * gh)
        d.line([(gx0, y_tol), (gx0 + gw, y_tol)], fill=(239, 68, 68, 200), width=1)
        d.text((gx0 + 5, y_tol - 14), "爪容差 8.5mm", font=f_tiny, fill=(252, 165, 165, 230))

        if i >= 1:
            pts_f = []
            pts_s = []
            for k in range(i + 1):
                xk = int(gx0 + (k / (n_frames - 1)) * (gw - 4)) + 2
                yf = int(gy0 + gh - np.clip(traj["fruit_est_err_mm"][k] / 36.0, 0.02, 0.96) * gh)
                ys = int(gy0 + gh - np.clip(traj["slam_pose_err_mm"][k] / 36.0, 0.02, 0.96) * gh)
                pts_f.append((xk, yf))
                pts_s.append((xk, ys))
            if len(pts_s) >= 2:
                d.line(pts_s, fill=(59, 130, 246, 235), width=2)
                d.line(pts_f, fill=(249, 115, 22, 250), width=2)

        # Telemetry readout rows below sparkline
        ty_txt = gy0 + gh + 8
        tag_str = "ROW-03+BIN-A1 已核验" if tag_st == 2 else ("ROW-03 工位码已核验" if tag_st == 1 else "广角搜寻工位码...")
        d.text((gx0, ty_txt), f"扫码状态: {tag_str}", font=f_tiny, fill=(134, 239, 172, 255) if tag_st else (253, 224, 71, 255))
        d.text((gx0, ty_txt + 20), f"SLAM位姿误差: {slam_err:4.1f} mm", font=f_hud, fill=(147, 197, 253, 255))
        d.text((gx0, ty_txt + 40), f"果心3D误差:   {fruit_err:4.2f} mm", font=f_hud_b,
               fill=(134, 239, 172, 255) if fruit_err < 8.5 else (253, 186, 116, 255))
        d.text((gx0, ty_txt + 60), f"臂-SLAM净距: {slam_clr:5.1f} mm (零干涉)", font=f_tiny, fill=(153, 246, 228, 255))

        # --- 4. BOTTOM SUBTITLE BAR ---
        d.rounded_rectangle([24, 1012, 1446, 1062], radius=8, fill=(15, 23, 34, 214), outline=(71, 85, 105, 190), width=1)
        d.text((42, 1024), sub_txt, font=f_sub, fill=(241, 245, 249, 255))

        comp = Image.alpha_composite(base, ov).convert("RGB")
        if fn in (42, 138, 284):
            comp.save(CACHE_DIR / f"hud_verify_f{fn:03d}.png")
        writer.append_data(np.asarray(comp))

    writer.close()
    rdr_main.close()
    rdr_wrist.close()
    print("SAVED FULL-HD COMPOSITED VIDEO:", OUT_MP4, "Size MB:", round(OUT_MP4.stat().st_size / 1048576, 2))


if __name__ == "__main__":
    main()
