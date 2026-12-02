"""
Composites engineering HUD telemetry & live 3-Layer x (4x5 = 20-Pocket) Honeycomb Matrix Status
onto `v6_raw_1080p.mp4` -> `v6_integrated_lift_and_auto_arraying_1080p.mp4`.
"""

from __future__ import annotations
from pathlib import Path

import imageio.v2 as iio
import numpy as np
from PIL import Image, ImageDraw, ImageFont

REPO = Path(r"C:\Users\Abandon\Desktop\ai factory\zyj3\zyj_repo")
OUT_DIR = REPO / "rear_auto_arraying_prototype"
CACHE_DIR = Path(r"C:\Users\Abandon\Desktop\ai factory\zyj3\blender_v4\anim_cache")
RAW_MP4 = CACHE_DIR / "v6_raw_1080p.mp4"
OUT_MP4 = OUT_DIR / "v6_integrated_lift_and_auto_arraying_1080p.mp4"


def smootherstep(u: float) -> float:
    u = max(0.0, min(1.0, float(u)))
    return u * u * u * (u * (u * 6.0 - 15.0) + 10.0)


def load_font(size: int, bold: bool = False):
    for fp in [
        r"C:\Windows\Fonts\msyhbd.ttc" if bold else r"C:\Windows\Fonts\msyh.ttc",
        r"C:\Windows\Fonts\simhei.ttf",
    ]:
        if Path(fp).exists():
            return ImageFont.truetype(fp, size)
    return ImageFont.load_default()


def main():
    f_title = load_font(20, bold=True)
    f_sub = load_font(21, bold=True)
    f_hud_b = load_font(15, bold=True)
    f_hud = load_font(13, bold=False)
    f_tiny = load_font(12, bold=False)

    rdr = iio.get_reader(str(RAW_MP4))
    writer = iio.get_writer(
        str(OUT_MP4),
        fps=24,
        codec="libx264",
        quality=8,
        pixelformat="yuv420p",
        macro_block_size=16,
    )

    for i in range(288):
        fn = i + 1
        t_s = i / 24.0
        rgb = rdr.get_data(i)
        base = Image.fromarray(rgb).convert("RGBA")
        ov = Image.new("RGBA", (1920, 1080), (0, 0, 0, 0))
        d = ImageDraw.Draw(ov)

        # Compute instantaneous lift height & tray status
        if fn <= 50:
            lz_mm = 0.0
        elif fn <= 78:
            lz_mm = 450.0 * smootherstep((fn - 50) / 28.0)
        elif fn <= 236:
            lz_mm = 450.0
        elif fn <= 258:
            lz_mm = 450.0 * (1.0 - smootherstep((fn - 236) / 22.0))
        else:
            lz_mm = 0.0

        out_deployed = (44 <= fn <= 248)
        l1_cnt = 19 if fn < 158 else 20
        l2_cnt = 0 if fn < 230 else 1
        step_mm = 0.0 if fn <= 166 else (68.0 if fn >= 190 else 68.0 * smootherstep((fn - 166) / 24.0))
        active_lane = "C4 (+96mm)" if fn <= 176 else "C1 (-96mm)"

        # Stage banner & subtitle
        if fn <= 48:
            st_col = (14, 165, 233, 235)
            st_txt = "STAGE 1/4 ｜ 整车紧凑进场 (车长仅 668mm) + 两侧电动翻转微驻锄展开稳车"
            sub_txt = "升降塔与机械臂微前移 48mm (X=-186mm)，后部原位替换为三层自排果匣 ｜ 驻停展开 +95mm 微驻锄将支承宽扩至 678mm"
        elif fn <= 129:
            st_col = (22, 163, 74, 235)
            st_txt = "STAGE 2/4 ｜ 二级同步套筒立柱升起 +450mm + 原装6轴臂直采 1.42m 高冠柑橘"
            sub_txt = f"二级套筒同步滑出 ΔZ = +{lz_mm:.0f} mm (J1升至 750mm) ｜ 不改一毫米臂长轻松摘取 1.42m 高果，随动胸前软斗免180°回摆"
        elif fn <= 237:
            st_col = (245, 158, 11, 235)
            st_txt = "STAGE 3/4 ｜ 波纹伸缩管缓冲落果 + 单舵机四道摆动拨嘴 + T8丝杠自动步进换层"
            if fn < 164:
                sub_txt = "柑橘#20 顺波纹硅胶管滑入舵机拨嘴 (对准第4道 C4)，重力滚入前穴补齐 L1 顶层 4×5=20 格满托！"
            elif fn <= 192:
                sub_txt = f"光电检出 L1 满 20 果 -> 尾部 T8 丝杠自动上移果匣架 +{step_mm:.0f}/68 mm 换层，同时分道舵机摆向第1道 C1！"
            else:
                sub_txt = "柑橘#21 经胸前软斗滑入已对齐的 L2 中层第1道 (C1)，沿 6° 微倾缓冲滑道自动滚至最尾端 #1 硅胶软穴"
        else:
            st_col = (147, 51, 234, 235)
            st_txt = "STAGE 4/4 ｜ 二级升降塔缩回 + 收拢微驻锄 + 快开尾门对接 180mm 极简换匣小车"
            sub_txt = "升降塔收拢至 0mm 恢复低重心 ｜ 电动后舱门开启 86°，超薄滚筒跑腿小车 (砍掉原副车复杂分选机构!) 就位整匣抽换"

        d.rounded_rectangle([24, 20, 915, 74], radius=10, fill=(15, 23, 34, 216), outline=st_col, width=2)
        d.rounded_rectangle([34, 30, 44, 64], radius=4, fill=st_col)
        d.text((56, 33), st_txt, font=f_title, fill=(248, 250, 252, 255))

        # Top-Right Live Rear Auto-Arraying Magazine 4x5 Matrix & Lift Status Widget!
        px0, py0, pw, ph = 1480, 20, 416, 268
        d.rounded_rectangle([px0, py0, px0 + pw, py0 + ph],
                            radius=10, fill=(15, 23, 34, 222), outline=(56, 189, 248, 210), width=2)
        d.text((px0 + 14, py0 + 8), "后方三层四道自排果匣实时矩阵 (3×20=60果)", font=f_hud_b, fill=(125, 211, 252, 255))
        d.text((px0 + pw - 86, py0 + 10), f"F{fn:03d} | {t_s:04.1f}s", font=f_tiny, fill=(203, 213, 225, 255))

        # Draw active tray 4x5 pocket grid (Left side of widget)
        show_l2 = (fn >= 186)
        grid_lbl = "当前对准装填层: L2 中托 (1/20)" if (show_l2 and l2_cnt > 0) else ("当前对准装填层: L2 中托 (0/20 待入)" if show_l2 else f"当前对准装填层: L1 顶托 ({l1_cnt}/20)")
        d.text((px0 + 14, py0 + 36), grid_lbl, font=f_tiny, fill=(134, 239, 172, 255))

        gx0, gy0 = px0 + 18, py0 + 62
        for r_lane in range(4):  # 0=C1 .. 3=C4
            for c_seat in range(5):  # 0=Front(#5) .. 4=Rear(#1)
                cx_s = gx0 + c_seat * 34 + 14
                cy_s = gy0 + (3 - r_lane) * 32 + 14
                if not show_l2:
                    filled = not (r_lane == 3 and c_seat == 0 and l1_cnt < 20)
                    is_new = (r_lane == 3 and c_seat == 0 and l1_cnt == 20)
                else:
                    filled = (r_lane == 0 and c_seat == 4 and l2_cnt >= 1)
                    is_new = filled
                fc = (34, 197, 94, 245) if is_new else ((249, 115, 22, 230) if filled else (30, 41, 59, 220))
                ec = (250, 204, 21, 255) if is_new else (148, 163, 184, 180)
                d.ellipse([cx_s - 12, cy_s - 12, cx_s + 12, cy_s + 12], fill=fc, outline=ec, width=2 if is_new else 1)

        # Right side of widget: Live Mechanical Telemetry Readouts
        rx_t = px0 + 206
        d.text((rx_t, py0 + 58), f"二级套筒抬升: +{lz_mm:5.1f} mm", font=f_hud_b, fill=(253, 224, 71, 255))
        d.text((rx_t, py0 + 84), f"翻转微驻锄:   {'已展开稳车' if out_deployed else '贴身收拢态'}", font=f_hud,
               fill=(134, 239, 172, 255) if out_deployed else (203, 213, 225, 255))
        d.text((rx_t, py0 + 110), f"分道舵机朝向: {active_lane}", font=f_hud, fill=(253, 186, 116, 255))
        d.text((rx_t, py0 + 136), f"T8丝杠换层:   +{step_mm:4.1f} mm", font=f_hud, fill=(192, 132, 252, 255))
        d.text((rx_t, py0 + 166), f"L1顶托: {l1_cnt:2d}/20  L2中托: {l2_cnt:2d}/20", font=f_tiny, fill=(226, 232, 240, 255))
        d.text((rx_t, py0 + 188), "L3底托:  0/20  总容量: 60果", font=f_tiny, fill=(148, 163, 184, 255))
        d.rounded_rectangle([px0 + 14, py0 + 220, px0 + pw - 14, py0 + 254], radius=6, fill=(22, 101, 52, 195))
        d.text((px0 + 24, py0 + 228), "仅需 2 个微型电机 (1摆嘴+1丝杠) 实现60果无损定格!", font=f_tiny, fill=(240, 253, 244, 255))

        # Bottom Subtitle Bar
        d.rounded_rectangle([24, 1012, 1896, 1062], radius=8, fill=(15, 23, 34, 216), outline=(71, 85, 105, 195), width=1)
        d.text((42, 1024), sub_txt, font=f_sub, fill=(241, 245, 249, 255))

        comp = Image.alpha_composite(base, ov).convert("RGB")
        if fn in (106, 162, 234):
            comp.save(CACHE_DIR / f"v6_hud_check_f{fn:03d}.png")
        writer.append_data(np.asarray(comp))

    writer.close()
    rdr.close()
    print("SAVED V6 COMPOSITED 1080P VIDEO:", OUT_MP4, "Size MB:", round(OUT_MP4.stat().st_size / 1048576, 2))


if __name__ == "__main__":
    main()
