# 2026 果园工况核查、主车升降/料箱深化与全流程异常恢复验证归档

本目录严格对照 [`docs/项目进度与待办.md`](../docs/项目进度与待办.md) 中的 **P0 / P1 / P2** 任务顺序，归档全部工程计算程序、标注剖面图、定量仿真 CSV/JSON、Blender 4.5 多工况关键帧以及含对接失败重定位的带字幕概念视频。

> **数据来源分级准则**：所有结果均明确标注其数据属性（`CAD STEP 实测网格`、`几何与动力学仿真样本`、`概念机械布置` 或 `文献实测先验`）；需赴实地拉尺获取的 **P0-1 目标果园实测** 保留未勾选状态，并配套提供标准化测园记录表与一键回填复算接口。

---

## 目录索引与交付证据对照表

| 阶段与任务项 | 数据属性标注 | 核心交付文档与证据文件 |
| :--- | :--- | :--- |
| **P0-1 · 目标果园测量准备** | `空白实测表 + 文献先验仿真样本` | [苏州蜜柑园实测规程](./p0_orchard_and_benchmark/01_苏州蜜柑园实测记录表模板与采样规范.md) · [`orchard_field_survey_sheet.csv`](./p0_orchard_and_benchmark/orchard_field_survey_sheet.csv) · [`suzhou_mikan_sim_samples.json`](./p0_orchard_and_benchmark/suzhou_mikan_sim_samples.json) |
| **P0-2 · 统一 CAD/Blender/MATLAB 基准** | `CAD STEP 200零件实测 + 运动学核查` | [三端统一基准规范与同轴轴承剖面](./p0_orchard_and_benchmark/02_主车CAD_Blender_MATLAB统一基准规范.md) · [`unified_rover_benchmark.m`](./p0_orchard_and_benchmark/unified_rover_benchmark.m) · [`fig_p0_coaxial_section_and_axes.png`](./p0_orchard_and_benchmark/fig_p0_coaxial_section_and_axes.png) |
| **P1-1 · 分档采摘高度与四段全路径复算** | `真6轴逆解 + 防碰撞仿真样本` | [分档筛选与120果全路径报告](./p1_lift_stability_and_bin_docking/01_分档采摘高度可达性与四段全路径复算.md) · [`reachability_grid_and_paths.csv`](./p1_lift_stability_and_bin_docking/reachability_grid_and_paths.csv) · [`fig_p1_reachability_matrix_and_lift.png`](./p1_lift_stability_and_bin_docking/fig_p1_reachability_matrix_and_lift.png) |
| **P1-2 · 主车升降载荷路径与悬架锁止校核** | `CAD空间核查 + 静/动力学仿真 + Blender工况` | [升降横坡稳定性与活动/锁止悬架对照](./p1_lift_stability_and_bin_docking/02_主车升降机构载荷路径与横坡稳定性校核.md) · [`fig_p1_lift_stability_and_active_vs_locked.png`](./p1_lift_stability_and_bin_docking/fig_p1_lift_stability_and_active_vs_locked.png) · [`kf_01` 三工况对照图](./p2_crawler_tray_and_exception_workflow/keyframes/kf_01_lift_comparison_0_200_300mm.png) |
| **P1-3 · 后料箱安装尺寸与喇叭滚轮浮动舌导向** | `CAD紧固尺寸概念深化 + 几何容差仿真` | [后料箱托架尺寸剖面与对接包络](./p1_lift_stability_and_bin_docking/03_后料箱托架尺寸标注与喇叭导向对接容差.md) · [`docking_tolerance_envelope.csv`](./p1_lift_stability_and_bin_docking/docking_tolerance_envelope.csv) · [`kf_02` 托架与导向特写](./p2_crawler_tray_and_exception_workflow/keyframes/kf_02_rear_bin_brackets_and_flared_rollers.png) |
| **P2-1 · 接货车三载况通行性与窄行重规划** | `地面力学仿真样本 + 拓扑重规划验证` | [空载/偏载/满载对比与重规划](./p2_crawler_tray_and_exception_workflow/01_接货车三载况通行性与窄行重规划验证.md) · [`cart_trafficability_comparison.json`](./p2_crawler_tray_and_exception_workflow/cart_trafficability_comparison.json) · [`fig_p2_cart_trafficability_and_replan.png`](./p2_crawler_tray_and_exception_workflow/fig_p2_cart_trafficability_and_replan.png) |
| **P2-2 · 39–59mm 连续排托与田头检重封箱** | `千果离散事件与接触应力仿真样本` | [20格果托选型、解堵节拍与千果能耗对标](./p2_crawler_tray_and_exception_workflow/02_39至59mm果径连续排托与田头检重封箱试验.md) · [`fig_p2_singulation_tray_and_energy.png`](./p2_crawler_tray_and_exception_workflow/fig_p2_singulation_tray_and_energy.png) · [`kf_05/06`](./p2_crawler_tray_and_exception_workflow/keyframes/kf_05_singulated_20pocket_tray_filling.png) |
| **P2-3 · 含对接超差重定位的全流程编排** | `状态机事件日志 + Blender 4.5 动态样机` | [全流程记录与6张高清关键帧](./p2_crawler_tray_and_exception_workflow/03_含对接失败重定位的全流程编排与事件日志.md) · [`event_log_full_workflow.csv`](./p2_crawler_tray_and_exception_workflow/event_log_full_workflow.csv) · [带字幕概念视频 MP4](./p2_crawler_tray_and_exception_workflow/full_workflow_with_docking_recovery.mp4) |

---

## 一键复算全部数据与渲染命令

在仓库根目录下运行：

```powershell
# 1. P0 三端基准统一、轴系剖面图与测园模板生成
python verification_2026/scripts/run_p0_benchmark_and_survey.py

# 2. P1 分档可达性、升降横坡稳定性与后料箱对接包络复算（支持 --survey 导入实测CSV）
python verification_2026/scripts/run_p1_all.py

# 3. P2 接货车三载况通行性、千果连续排托与全流程事件日志生成
python verification_2026/scripts/run_p2_all.py

# 4. Blender 4.5 多工况关键帧与带字幕异常恢复全流程视频渲染
blender --background --python verification_2026/scripts/build_and_render_v4_workflow.py -- all
```
