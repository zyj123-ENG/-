"""Flat-ground planar kinematics of four wheel layouts on identical metric geometry.

Run: python turning_comparison.py
Requires only Python 3 standard library; writes outputs beside this file.
"""
import csv
import json
import math
from pathlib import Path


OUT = Path(__file__).resolve().parent
# Neutral-pose wheel center coordinates measured from project CAD. In the source CAD, longitudinal x decreases towards the front.
CAD = {"F": (-238.97500, 244.72550), "M": (-16.22468, 237.50000),
       "R": (223.09926, 243.51300)}  # (CAD x, half-track), mm
MIDPOINT_MM = (CAD["F"][0] + CAD["R"][0]) / 2
X = {axle: (MIDPOINT_MM - dims[0]) * 0.001 for axle, dims in CAD.items()}
WHEELS = [(axle+side, axle, X[axle], sign*half_width*.001)
          for axle, (_, half_width) in CAD.items() for side, sign in (("L", 1), ("R", -1))]
# Project lower wheel/bogie assembly, wheels straight in the CAD export. This
# rectangle bounds this pose, not the full moving robot, turret or extended arm.
CAD_BBOX_X = (-301.74194717407227, 287.81935119628906)
CAD_BBOX_Y = (-295.17549896240234, 295.17549896240234)
BOX = [((MIDPOINT_MM-cx)*.001, cy*.001) for cx in CAD_BBOX_X for cy in CAD_BBOX_Y]
LAYOUTS = {
    "rigid4_fixed": ("刚性四轮差速", {"F": "fixed", "R": "fixed"}),
    "independent4_fixed": ("独悬四轮差速", {"F": "fixed", "R": "fixed"}),
    "differential6_steer": ("差动摇臂六轮，四角转向，普通定向中轮",
                            {"F": "steer", "M": "fixed", "R": "steer"}),
    "project6_steer_omni": ("本车六轮，四角转向，自由滚子中轮",
                            {"F": "steer", "M": "omni", "R": "steer"}),
}
# ICR coordinates are body-relative: x forward from the front/rear axle midpoint,
# y to the left. The third radius is an operating example, not a minimum radius.
CASES = {
    "middle_axle_pivot": ("绕中轮轴中点原地转向", X["M"], 0.0, 1.0),
    "axle_span_center_pivot": ("绕前后轴纵距中点原地转向", 0.0, 0.0, 1.0),
    "middle_axle_arc_0p60m": ("中轮轴中点以0.60 m半径左转", X["M"], .60, .40),
}


def wheel_result(axle, x, y, cx, cy, yaw_rate, mode):
    vx, vy = -yaw_rate*(y-cy), yaw_rate*(x-cx)
    # A steerable wheel's forward and reverse rolling describe the same rolling
    # line. Select a heading in [-90°,90°), and keep the rolling speed signed.
    theta = 0.0
    if mode == "steer":
        theta = (math.atan2(vy, vx) + math.pi/2) % math.pi - math.pi/2
    along = vx*math.cos(theta) + vy*math.sin(theta)
    across = -vx*math.sin(theta) + vy*math.cos(theta)
    blocked = across if mode != "omni" else 0.0
    passive = across if mode == "omni" else 0.0
    # The yaw maneuver is described by an imposed twist even where fixed tires
    # are incompatible with pure rolling. No force, soil shear or traction solved.
    for closure in (along*math.cos(theta)-across*math.sin(theta)-vx,
                    along*math.sin(theta)+across*math.cos(theta)-vy):
        assert abs(closure) < 1.e-12
    assert mode != "steer" or abs(across) < 1.e-12
    return {"axle": axle, "type": mode, "wheel_x_m": x, "wheel_y_m": y,
            "wheel_path_radius_m": math.hypot(x-cx, y-cy), "vx_m_s": vx, "vy_m_s": vy,
            "steer_deg": math.degrees(theta), "along_m_s": along,
            "wheel_normal_m_s": across, "roller_accommodated_m_s": passive,
            "unsatisfied_normal_m_s": 0.0 if abs(blocked)<1.e-12 else blocked}


def write_csv(name, rows):
    with (OUT / name).open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def main():
    summary, details = [], []
    for cid, (case, cx, cy, yaw) in CASES.items():
        for lid, (layout, types) in LAYOUTS.items():
            key = {"case_id": cid, "case": case, "layout_id": lid, "layout": layout}
            per = []
            for wheel, axle, x, y in WHEELS:
                if axle not in types:
                    continue
                result = wheel_result(axle, x, y, cx, cy, yaw, types[axle])
                per.append(result)
                details.append(dict(key, wheel=wheel, **result))
            vmax = max(abs(w["unsatisfied_normal_m_s"]) for w in per)
            summary.append(dict(key, icr_x_m=cx, icr_y_m=cy, yaw_rad_s=yaw,
                # Each reference point traces a circle centered on the specified ICR.
                axle_span_center_path_r_m=math.hypot(cx, cy),
                mid_axle_center_path_r_m=math.hypot(cx-X["M"], cy),
                common_neutral_rect_outer_diameter_m=2*max(math.hypot(x-cx, y-cy) for x,y in BOX),
                max_front_angle_deg=max(abs(w["steer_deg"]) for w in per if w["axle"]=="F"),
                max_rear_angle_deg=max(abs(w["steer_deg"]) for w in per if w["axle"]=="R"),
                max_corner_rolling_speed_m_s=max(abs(w["along_m_s"]) for w in per if w["axle"]!="M"),
                max_unsatisfied_normal_m_s=vmax,
                max_roller_accommodated_m_s=max(abs(w["roller_accommodated_m_s"]) for w in per),
                max_unsatisfied_normal_path_per_wheel_180deg_m=vmax*math.pi/abs(yaw),
                all_wheels_pure_rolling_possible=vmax<1.e-10))
    lookup = {(r["case_id"],r["layout_id"]):r for r in summary}
    for cid in CASES:
        assert (lookup[cid,"independent4_fixed"]["max_unsatisfied_normal_m_s"] ==
                lookup[cid,"rigid4_fixed"]["max_unsatisfied_normal_m_s"])
        assert lookup[cid,"project6_steer_omni"]["all_wheels_pure_rolling_possible"]
    for cid in ("middle_axle_pivot","middle_axle_arc_0p60m"):
        assert lookup[cid,"differential6_steer"]["all_wheels_pure_rolling_possible"]
    assert math.isclose(lookup["axle_span_center_pivot","differential6_steer"]
                        ["max_unsatisfied_normal_m_s"], X["M"], abs_tol=1.e-12)
    assert math.isclose(lookup["axle_span_center_pivot","project6_steer_omni"]
                        ["max_front_angle_deg"],43.351973278083214, abs_tol=1.e-9)
    write_csv("turning_summary.csv",summary)
    write_csv("wheel_resolved.csv",details)
    document = {
        "geometry": {"wheelbase_mm": CAD["R"][0]-CAD["F"][0],
                     "tracks_mm": {k: 2*v[1] for k,v in CAD.items()},
                     "middle_axle_ahead_of_span_midpoint_mm": X["M"]*1000},
        "sources": ["车体中立姿态的 CAD 轮心坐标与舵轴",
                    "steering_geometry.json: neutral_bbox_min/max_mm",
                    "总装2构型：四角舵轮与两只自由滚子中轮"],
        "equations": ["v_i = omega_z * (-(y_i-y_ICR), x_i-x_ICR)",
                      "v_normal = -vx*sin(delta) + vy*cos(delta)",
                      "unaccommodated wheel-normal travel for 180 deg = abs(v_normal_blocked)*pi/abs(omega_z)"],
        "interpretation_zh": [
            "几何相同、平地中性姿态、点接触、恒定车体转速，舵轮先完成定向后可正反滚动。四种构型指控制/机构等效模型。",
            "普通定向轮的法向速度是指定车身运动所要求的侧滑速度。独立悬架改变竖向顺应性，此处轮面仍固定。每轮各自轮速可匹配纵向速度。",
            "本项目中轮纵向滚动，侧向滚子自由运动。对照六轮采用普通定向中轮与四角可转向轮。转轴落在该中轮轴线时，两者都允许平面理想纯滚动。",
            "表列转角相对车头方向，滚动速率可正可负。未代入舵角机械限位、轮胎变形、滑移-土壤作用、偏心主销、滚子损耗与瞬态调舵。",
            "外接直径按四车共用的本车低层中性姿态矩形算得。它描述固定矩形绕该中心回转的几何包络；整机转向所需净空还要核查伸臂、果箱和转舵扫掠。",
            "0.60 m为演示用指定半径。轨迹、侧拖需求系几何值；未求车辆物理最小半径、能耗、功率、转向时间、侧滑力或果园性能排名。"],
        "summary": summary}
    (OUT/"turning_comparison.json").write_text(json.dumps(document,ensure_ascii=False,indent=2),encoding="utf-8")
    print(f"{len(summary)} maneuvers, {len(details)} wheel solutions, all consistency checks passed.")


if __name__ == "__main__":
    main()
