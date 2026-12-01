# V3 全系统深化设计、六轴/悬架仿真复算与写实无干涉数字样机

本目录汇总了针对 **2026 智能农业装备创新大赛 D 类概念设计《月球车式柑橘采摘与田间自动分级装箱系统》** 的全套深化报告、MATLAB/Python 定量仿真复算与 **Blender 4.5 LTS V3 写实零干涉总装工程脚本及渲染成果**。

---

## 一、 核心文档导航（建议按顺序阅读）

1. **[柑橘采摘与田间自动分级装箱系统：深度细化设计与仿真验证报告](./柑橘采摘与田间自动分级装箱系统_深度细化与仿真报告.md)**
   - **大车同轴嵌套解耦轴系还原**：完整解析 SolidWorks 总装树 `185~200` 号零件（标蓝机架不动基准件 `Lb` + 双级平行四边形姿态传递残差 `2.1e-6°` + 左右轮组法兰整侧快拆维护）与三维非对称农地越障姿态复算；
   - **找回漏绑第 4 轴（`J4 DM4310 + MT1233-S12 滑环`）**：恢复真实 `344.9 mm + 344.8 mm` 等长工业六轴机械臂运动学，完成 `100,000` 点蒙特卡洛碰撞剔除可达域与矮化柑橘冠层覆盖率计算（`Z ∈ [190.8, 1132.7] mm`，绕枝偏航窗口由 `2.5°` 扩展至 `90°`）；
   - **全系统闭环补齐**：远近场双视觉 + Amodal 球心拟合 + 腕部脉冲柔风吹叶辨识（Air-Jet）、`J5` 微折弯预加载 + `J6` `180°` 旋扭低损断柄、UWB+AprilTag+TOF 三级抗颠簸对接、双 CAN-FD + Wi-Fi 6 Mesh/Sub-1GHz 冗余通信，以及**履带式全地形自动分级—双周转筐定量整箱打包—田头单晶硅光伏滚筒自动换箱站**。
2. **[月球车式柑橘采摘与分装机器人：D 类优化与创新融合诊断分析](./月球车式柑橘采摘与分装机器人_D类优化与创新融合分析.md)**
   - 对标省赛/国赛 D 类评审细则的逐项诊断与数据自洽性校验清单。

---

## 二、 V3 写实无干涉总装渲染展示（`BVHTree` 三角面碰撞核验 `0` 重叠）

- **12 秒多机位全流程演示视频**：[`renders_v3/citrus_system_v3_realistic_zero_collision.mp4`](./renders_v3/citrus_system_v3_realistic_zero_collision.mp4)
- **可编辑 Blender 4.5 压缩总装工程（`.blend`）**：见仓库 **[Releases (citrus-rover-v3.0)](https://github.com/zyj123-ENG/-/releases)**。

### 1. 果园全系统协同作业鸟瞰
![果园全系统写实鸟瞰](./renders_v3/render_01_system_overview.png)

### 2. 前伸低矮悬臂舌斗无干涉对接特写（母车后轮/舵机/`-82°` 料门零碰撞）
![双车无干涉对接特写](./renders_v3/render_02_zero_collision_docking.png)

### 3. 工业级履带分选整箱打包机器人特写（12 齿链轮 + 放射尼龙毛刷辊 + 光学暗箱 + 敞口溯源双周转筐）
![履带分级整箱打包车特写](./renders_v3/render_03_realistic_crawler_packer.png)

### 4. 真 6 轴机械臂侧向绕枝、脉冲柔风吹叶与硅胶包络夹爪特写
![真6轴绕枝吹叶采摘特写](./renders_v3/render_04_six_axis_bypass_pick.png)

### 5. 田头 6×10 单晶硅光伏滚筒自动换箱与 24V 触点快充集散站
![田头光伏滚筒换箱站特写](./renders_v3/render_05_solar_station_exchange.png)

---

## 三、 MATLAB / Python 运动学与越障定量仿真

- MATLAB 源码：[`simulations/matlab/six_axis_workspace_sim.m`](./simulations/matlab/six_axis_workspace_sim.m)、[`simulations/matlab/decoupled_chassis_and_crawler_sim.m`](./simulations/matlab/decoupled_chassis_and_crawler_sim.m)
- Python 复算脚本：[`simulations/run_full_simulations.py`](./simulations/run_full_simulations.py)
- 关键仿真指标 JSON：[`simulations/outputs/simulation_metrics_summary.json`](./simulations/outputs/simulation_metrics_summary.json)
- 交互式网页推演器（下载后浏览器打开）：[`simulations/outputs/交互式六轴可达域与装箱吞吐推演.html`](./simulations/outputs/交互式六轴可达域与装箱吞吐推演.html)

![六轴机械臂可达空间与冠层覆盖率](./simulations/outputs/fig1_six_axis_workspace_and_canopy.png)

![三维非对称越障与履带底盘对比](./simulations/outputs/fig2_decoupled_chassis_and_crawler_cart.png)

---

## 四、 本地一键复现 V3 Blender 工程与无干涉校验

1. 先从 Release 下载 `citrus-rover-build-inputs.zip` 解压至仓库根目录（恢复 `process/blender/citrus_pick_blender/mesh/` 与 `process/blender/citrus_chassis_rough/groups/`）。
2. 确保 Blender 4.5 LTS 内置 Python 已安装 `scipy` 与 `Pillow`，在仓库根目录执行：

```powershell
blender --background --python v3_system_upgrade/blender_v3/build_and_render_v3.py -- build_and_stills
blender --background --python v3_system_upgrade/blender_v3/build_and_render_v3.py -- video
```
