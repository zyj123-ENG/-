# 设计与仿真过程

- [Blender](blender/)包含扭摘、底盘越障、果园路线和输送装盒各阶段积累的脚本及参数。脚本保留各阶段目录名，以便定位相互引用。涉及底层几何重建的脚本还需要 CAD 转换得到的网格分组或前一阶段场景。Release 中提供三份可独立打开的 Blender 4.5 LTS 工程。
- [MATLAB](matlab/)包含悬架运动学、报告图重绘脚本、509 点复算轨迹、指标 JSON 与图表。用 MATLAB R2023b 从该目录运行以下命令。
- [原理图](figures/)包含整机作业、悬架闭环、腕部传动、输送、树行覆盖、SLAM/Nav2 和 RGB-D 逆解图。

```matlab
out = fullfile(pwd, 'recalculated');
stats = chassis_kinematics(out);
format_report_charts(fullfile(out, 'chassis_trace.csv'), out);
```
