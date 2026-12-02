# 月球车 3D-SLAM 扫码核验 + 腕部同光轴 RGB-D 视觉伺服闭环精准摘果写实操作仿真

本目录为经定型拍板后的**全套高写实闭环感知与动态摘果操作仿真交付包**，完整落实：
1. **最优宽敞位硬件定型**：将写实 **半球形非重复扫描 3D 激光雷达（Livox Mid-360 级）+ 4 点 50A 硅胶高频减振座 + CNC 8° 前倾散热台 + 共基座短基线扫码/色彩相机 + 顶部全镂空防刮枝导流环** 安装于原总装 CAD 完全空置的 **`35号 Climber-GC-02-01-存款装置支撑碳板`（`X=-184, Y=-109, Z=271.7 mm`）**，前向与作业树冠 `230°` 核心视场无遮挡率达 **`85.8%`**，全周期机械臂距 SLAM 护笼最小动态净距 **`317.6 mm`**（16 相位 `BVHTree` 三角面片碰撞检测结果：**`0` 干涉**）。
2. **双级异构接力闭环控制链**：
   - **第一级（车载 3D SLAM + 共座扫码相机）**：运行 `FAST-LIO2 + 六轮里程计 ZUPT + 行首 AprilTag (ROW-03) 回环锚定`，将果园长廊位姿误差由 `15.92 mm` 压降至 **`3.86 mm`**，完成树冠果簇粗筛并引导机械臂沿 `+26°` `OctoMap` 绕枝方向抵达 `16.5 cm` 观测位；
   - **第二级（机械臂 `J5` 腕部同光轴 RGB-D + 脉冲柔风气幕）**：发射 `0.45 s` 脉冲柔风吹开前景遮挡柑橘叶，基于 **`YOLOv8n-seg` 实例分割 + 去高光 `CIELAB (a*, b*)` 成熟度超平面** 精准剔除未熟深青果 `#C`（成熟度 `24.2%`），锁定全熟宫川蜜柑 `#1`（`94.6%`）并排队早熟黄绿转色果 `#2`（`82.5%`）；利用可见果面 **`RANSAC` 三维球冠拟合 + `PBVS` 位置基视觉伺服** 实时追随 `0.62 Hz` 微风摆动果枝，合爪瞬时三维对中误差仅 **`2.08 mm`**（远优于 `±8.5 mm` 爪容差），随后执行 `J5` 弯折 `24°` + `J6` 旋扭 `180°` 无损断蒂（真实还原断蒂瞬间减载母枝 `+11 mm` 阻尼弹性回弹！）。

---

## 核心交付成果导航

| 交付类别 | 文件路径 | 说明 |
| :--- | :--- | :--- |
| **1080p 多视图+腕部第一视角+实时SLAM雷达图仿真视频** | 👉 **[`slam_pbvs_realistic_picking_1080p.mp4`](./slam_pbvs_realistic_picking_1080p.mp4)** | `1920×1080 @ 24fps`（`12.5 s`），含右上角 **`J5` 腕部相机真实三维第一视角 PiP** 与右下角 **`FAST-LIO2` 实时点云地图及误差收敛示波器** |
| **竞赛《作品设计书》感知与采摘控制正式专章** | 👉 **[`作品设计书专章_双级异构SLAM扫码与视觉伺服精准采摘系统设计.docx`](./作品设计书专章_双级异构SLAM扫码与视觉伺服精准采摘系统设计.docx)**<br>👉 **[`Markdown 在线阅览版`](./作品设计书专章_双级异构SLAM扫码与视觉伺服精准采摘系统设计.md)** | 严格遵循官方申报书格式规范（小四宋体/Times、固定行距 25 磅、标准三线表、全套高清图嵌入），可直接并入总设计书 |
| **闭环仿真六宫格定量遥测总图** | [`fig_slam_pbvs_closedloop_telemetry.png`](./fig_slam_pbvs_closedloop_telemetry.png) | 车辙自适应姿态、双级误差收敛、微风追随与断蒂回弹、6轴连续关节角、臂-SLAM净距及 CIELAB 分级超平面 |
| **结构化遥测日志与复算源码** | [`run_slam_pbvs_closedloop_sim.py`](./run_slam_pbvs_closedloop_sim.py)<br>[`closedloop_slam_pbvs_summary.json`](./closedloop_slam_pbvs_summary.json)<br>[`closedloop_slam_pbvs_events.csv`](./closedloop_slam_pbvs_events.csv) | 300 帧完整数学闭环求解器、汇总指标 JSON 与逐帧遥测 CSV |
| **Blender 4.5 高写实场景与 HUD 合成源码** | [`build_and_render_slam_picking.py`](./build_and_render_slam_picking.py)<br>[`compose_slam_hud_video.py`](./compose_slam_hud_video.py) | 含风化碎石、地面落叶、黄绿转色果皮材质、`BVHTree` 零干涉校核与双通道渲染管线 |

---

## 一、 双级异构 SLAM 扫码 + 腕部视觉伺服闭环仿真遥测图

![双级异构SLAM扫码与腕部RGB-D视觉伺服闭环遥测](./fig_slam_pbvs_closedloop_telemetry.png)

---

## 二、 全流程 6 大关键里程碑光追高清静帧（Blender 4.5 Cycles 1080p）

### 1. Stage 1（`F042`）：同轴六轮顺应泥泞碎石车辙 + `35号` 碳翼 3D-SLAM 花瓣扫描与行首 `ROW-03` 扫码回环核验
![Stage1 SLAM越障与行首扫码核验](./keyframes/kf_01_slam_rut_and_apriltag_scan.png)

### 2. Stage 2（`F098`）：脉冲柔风气幕吹开遮挡叶 + 同冠三态柑橘（全熟橙果 `#1` / 未熟深青果 `#C` 拒采 / 早熟黄绿转色果 `#2` 排队）甄别
![Stage2 脉冲气幕吹叶与三果成熟度甄别](./keyframes/kf_02_canopy_cielab_screening.png)

### 3. Stage 3A（`F142`）：腕部同光轴 RGB-D 球冠拟合锁定 + `PBVS` 实时追随微风摆动蜜柑精准合爪（对中误差 `2.08 mm`）
![Stage3A 视觉伺服追随风摆合爪特写](./keyframes/kf_03_pbvs_wind_tracking_grasp.png)

### 4. Stage 3B（`F161`）：`J5` 弯折 `24°` + `J6` 旋扭 `180°` 离层脆断分离与减载母枝 `+11 mm` 弹性回弹瞬间
![Stage3B 旋扭断蒂与果枝弹性回弹特写](./keyframes/kf_04_bend_twist_branch_rebound.png)

### 5. Stage 4（`F190`）：沿 `-Y` 外弧高拱无干涉回摆入筐（距左前翼 SLAM 镂空导流橙环净距 `>317 mm`）
![Stage4 高拱无干涉越过SLAM模组回摆](./keyframes/kf_05_high_arch_slam_clearance.png)

### 6. Stage 5（`F284`）：履带分级打包转运车协同就位扫码（`BIN-A1`）+ 机械臂平滑转向早熟转色次果 `#2` 连续预瞄
![Stage5 双车扫码协同与次果连续预瞄](./keyframes/kf_06_crawler_dock_and_fruit2_preaim.png)
