# 验证结果与复算

## 底盘通过性、上装姿态和转向

MATLAB 在 2.80 m 双轮迹上每 5 mm 取一站，共 561 站。各构型采用 462 mm 轴距、488 mm 轮距、55 mm 轮半径，路面包括 52 mm 非对称斜交沟。全轮接触判据是最大轮地间隙不超过 0.5 mm。上装测点在车架姿态参考点上方 400 mm，合成倾角和垂向峰峰值由逐站几何解计算。 [工况、程序和原始数据](simulation/chassis/)

| 同尺度构型 | 全轮接触站数 | 上装合成倾角峰值 | 上装测点垂向峰峰值 |
| --- | ---: | ---: | ---: |
| 刚性四轮 | 168/561 | 5.56° | 34.65 mm |
| 独悬四轮 | 561/561 | 4.62° | 30.99 mm |
| 差动摇臂六轮 | 561/561 | 5.68° | 24.18 mm |
| 本车联动六轮 | 561/561 | 3.34°–4.48° | 26.14–26.27 mm |

本车数值为 8 组俯仰闭合系数比较，垂向峰峰值范围为 8 组中的最低与最高值。相同 MATLAB 路形另有同车悬架锁定对照，为 102/561 站。Blender 的正向越障视频使用 **45 mm 凸起、33 mm 浅坑**，上栏为悬架活动，下栏为同车悬架锁定。以上结果用于几何比较，动态减振需用加速度与载荷响应验证。 [MATLAB 轮地间隙结果](simulation/chassis/rough_ground_summary.csv) · [上装指标](simulation/chassis/four_platform_summary.csv) · [8 组俯仰设定](simulation/chassis/pitch_policy_sensitivity.csv) · [Blender 正向越障对比](media/chassis-active-vs-locked.mp4)

平地转向按相同转心和 1 rad/s 角速度求各轮的几何速度分量。转心位于前后轴距中点，两种采用固定轮的四轮对照最大侧滑需求均为 **231.04 mm/s**，普通定向中轮的差动六轮为 **8.29 mm/s**，本车理想自由滚子中轮容纳横向分量后为 **0 mm/s**。转心移到中轮轴线时，两种四角可转向六轮模型都可满足该工况滚动几何。实车表现取决于可用舵角、滚阻和附着。 [转向工况与汇总](simulation/chassis/steering/turning_summary.csv) · [逐轮速度分量](simulation/chassis/steering/wheel_resolved.csv)

## 前后机构与安装检查

| 检查 | 结果与适用范围 | 记录 |
| --- | --- | --- |
| 前部链式升降 | 长行程数字样机沿导轨从 0 到 140 mm 每 2 mm 检查一站，共 71 站。所检部件相对初始装配的新增交叠数为 0，二级臂台行程为 280 mm。 | [扫程明细](simulation/mechanisms/lift_sweep.json) · [链条与姿态校核](simulation/mechanisms/lift_verified.json) · [低位](figures/lift-low.png) · [高位](figures/lift-high.png) |
| 软管与整箱交接 | 机构动画抽查 12 个关键帧，指定部件对交叠为 0，管口距示例箱沿 22.0 mm。展板引用外观版的 148 帧抽检结果，该版管口净空为 21.9 mm。后滑架下降 55 mm，满箱落台才松爪，空箱抬离后小车退出。 | [机构检查记录](simulation/mechanisms/swap_verified.json) · [外观版检查记录](simulation/mechanisms/appearance_verified.json) · [原动作片](media/mechanism-demo.mp4) |
| 雷达与腕部相机 | 左前 173 号架固定雷达，131 号腕部短支架随臂动作。检查对象为装车后的前向水平扫描面和腕部相机的几何取景。 | [安装视角和相机画面](figures/sensor-installation.jpg) · [果园与传感器工程](README.md#工程文件) |

## 行段去重与换箱续作

四行各 18 m，每行分为三个 6 m 作业段，每条通道作业一侧冠层。重放在第二行一次换箱，原断点与行口相距 6 m。任务完成 **12/12 段**，已完成段重复作业 **0 次**，模拟的重复回执被去重。72 m 有效作业、9 m 地头连接和 12 m 换箱往返合计 **93 m**。定位和循迹误差仍待传感器闭环仿真获取。 [重放源码](simulation/navigation/coverage_demo.py) · [事件序列](simulation/navigation/coverage_events.csv) · [测量方案](navigation-validation-plan.md)

## 复算入口

在 `simulation/chassis` 中用 MATLAB 运行以下函数，生成基线轮迹及 8 组逐站俯仰结果。归档时使用的版本为 MATLAB R2023b。

```matlab
v6_rough_ground_compare
sweep_platform_pitch
```

仍在该目录运行下列命令，可以从归档输入数据重建上装指标、转向数据和任务事件。三个 Python 脚本仅使用标准库。

```text
python platform_metrics.py
python steering/turning_comparison.py
python ../navigation/coverage_demo.py
```

将 [Release 的 Blender 文件](README.md#工程文件)下载到归档目录后，用 Blender 4.5 的后台模式可复核动作抽帧和前升降链条运动。扫程原始记录提供 0–140 mm 的逐站交叠与余量。

```text
blender -b assembly-2-mechanisms.blend --python-exit-code 1 --python simulation/mechanisms/check_swap.py
blender -b assembly-2-lift-and-sensors.blend --python-exit-code 1 --python simulation/mechanisms/check_lift_sweep.py
blender -b assembly-2-lift-and-sensors.blend --python-exit-code 1 --python simulation/mechanisms/check_lift_motion.py
```
