# 自适应同轴解耦月球车底盘：通过性机理与主流移动小车多软件对比研究

本目录专用于深度论证项目采摘主车原创**“同轴嵌套双平行四边形姿态解耦 + 4WS/中置全向六轮月球车底盘”**的果园通过性与综合性能优势，融合了 **10 款国内外商用/科研移动平台调研、MATLAB R2023b+ 全套复算脚本、ANSYS APDL/Workbench 有限元脚本、Python `scikit-fem` 三维四面体有限元实算、多体时域减振与 Bekker-Wong 地面力学仿真、HTML5 交互仿真台以及 Blender 4.5 四车道同地形越障对比视频**。

- **【最新】竞赛《作品设计书》正式排版专章（严格遵循官方模板：宋体/Times 小四、25磅行距、标准三线表、全套高清图嵌入，可直接合并入申报书）**：
  👉 **[作品设计书专章_同轴解耦自适应月球车底盘设计与通过性论证.docx](./作品设计书专章_同轴解耦自适应月球车底盘设计与通过性论证.docx)** ｜ **[Markdown 在线阅览版](./作品设计书专章_同轴解耦自适应月球车底盘设计与通过性论证.md)**
- **核心专题研究报告（完整多软件推导与原始分析版）**：
  👉 **[00_自适应同轴解耦月球车底盘通过性与主流构型对比专项研究报告.md](./00_自适应同轴解耦月球车底盘通过性与主流构型对比专项研究报告.md)**
- **12 秒四车道同地形越障与主销解耦实时遥测对比视频**：
  👉 [`blender_showdown/chassis_4lane_obstacle_showdown.mp4`](./blender_showdown/chassis_4lane_obstacle_showdown.mp4)
- **浏览器实时双平行四边形运动学与越障交互台**：
  👉 [`interactive_chassis_comparator.html`](./interactive_chassis_comparator.html)

---

## 多软件工程代码与数据索引

| 软件 / 工具模块 | 目录与核心源码 | 求解内容与工程用途 |
| :--- | :--- | :--- |
| **MATLAB 运动学与地面力学** | [`matlab/rover_6chassis_trafficability_suite.m`](./matlab/rover_6chassis_trafficability_suite.m)<br>[`matlab/rover_adams_simscape_export.m`](./matlab/rover_adams_simscape_export.m) | 六类底盘垂直越障 $\mu\text{–}H/R$ 极限、主销解耦闭环、Bekker 软土沉陷牵引及 Simscape/ADAMS 多体硬点导出 |
| **ANSYS 三维结构冲击有限元** | [`ansys/rover_coaxial_suspension_apdl.mac`](./ansys/rover_coaxial_suspension_apdl.mac)<br>[`ansys/ansys_workbench_transient_setup.py`](./ansys/ansys_workbench_transient_setup.py) | `SOLID187` 二阶四面体 + `MPC184` 转动副，校核 `3.0g` 单轮撞石冲击应力、总变形与屈服安全系数 |
| **Python 多体动力学 + 3D-FEM** | [`python_sim/run_6chassis_terramechanics_and_dynamics.py`](./python_sim/run_6chassis_terramechanics_and_dynamics.py)<br>[`python_sim/run_3d_fem_on_cad_parts.py`](./python_sim/run_3d_fem_on_cad_parts.py) | 实跑 `RK45` 随机车辙机械臂末端减振响应、斜交排水沟轮地间隙与 `scikit-fem` 三维连续体应力云图 |
| **Blender 4.5 四车道光追对比台** | [`blender_showdown/build_4chassis_showdown.py`](./blender_showdown/build_4chassis_showdown.py) | 四类同尺度底盘同步驶过 `+68 mm` 单侧巨石与 `35°` 斜交 `-52 mm` 排水沟，直观展示贴地性与绿色激光主销零倾角 |
| **结构化对比数据库** | [`data/surveyed_commercial_ugvs.json`](./data/surveyed_commercial_ugvs.json)<br>[`data/six_archetype_benchmark_metrics.json`](./data/six_archetype_benchmark_metrics.json)<br>[`data/fea_ansys_stress_summary.json`](./data/fea_ansys_stress_summary.json) | 10 款主流商用小车实测参数库、六构型同尺度仿真指标与三维有限元校核结果 |
