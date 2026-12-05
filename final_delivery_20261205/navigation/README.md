# 总装2果园雷达闭环仿真

[返回最终归档](../README.md) · [查看验证口径](../verification.md#雷达闭环定位循迹与续采)

- [试验说明与结论](experiment-notes.txt)记录果行布置、先验地图、传感器采样、标称和加扰条件及任务通过判据。
- [汇总 CSV](trial-summary.csv)含 18 条试验记录。雷达闭环 9 条，独立纯推算对照 9 条。同轨迹纯推算定位误差保存在雷达组的 `replay_dead_rmse_m` 列。
- [完整结果 JSON](simulation-results.json)与[答辩关键指标](key-metrics.json)便于程序读取。
- [复算代码与先验地图](reproduction/)含保存好的地图，可在已有地图上运行闭环试验。启动命令、环境要求和输出字段见[原复算说明](reproduction/README.md)。
- [附件 A–D](https://github.com/zyj123-ENG/-/releases/download/citrus-rover-final-20261205/submission-attachments-A-D.zip)中的附件 C 还包含逐步姿态、逐段轨迹校验和触发、回执、续采等事件日志。

定位误差基于软件场景中的真值。箱体交换在任务层以确认事件表示，动态障碍与实地建图列入样机联调。早期的[行段离散重放](../../final_design_20261204/simulation/navigation/)可用于查看去重和恢复任务逻辑。
