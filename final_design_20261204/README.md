# 月球车式柑橘采摘机器人 总装2归档

> 最新报告、答辩终稿、仿真附件与完整流程请查看 [总装2最终归档](../final_delivery_20261205/)。

2026-12-04 · 第十二届江苏省大学生智能农业装备创新大赛 D 类

总装2采用六轮联动悬架、前置链式二级升降和六轴采摘臂。果实由固定软管进入车尾周转箱，后置夹箱架配合接驳小车更换整箱。主车的导航方案按果园行段记录作业进度，换箱后返回断点继续采摘。

![总装2在低冠果园行间的数字样机](figures/orchard-rover.jpg)

| 资料 | 内容 |
| --- | --- |
| [最终设计说明](design.md) | 底盘、链式升降、软管导果、双车换箱、传感器布置与全流程 |
| [设计演变与过程文档](development-history.md) | 早期接果、V3、V6、固定果托和总装2的版本关系，附上阶段研发报告和机构图 |
| [验证结果与复算](validation.md) | 底盘接地、上装姿态、转向几何、升降扫程、换箱抽帧和四行任务重放 |
| [导航仿真测量方案](navigation-validation-plan.md) | 定位误差、循迹偏差和换箱断点恢复的对照工况、指标和记录要求 |
| [17 秒机构演示](media/mechanism-demo.mp4) · [正向越障对比](media/chassis-active-vs-locked.mp4) | 总装2动作流程与同一底盘悬架活动、锁定的分屏对照 |
| [80 × 180 cm 匿名果园展板](presentation/orchard-poster-800x1800mm.pdf) · [展板高清 PNG](presentation/orchard-poster-150dpi.png) · [五分钟答辩稿](https://github.com/zyj123-ENG/-/releases/download/citrus-rover-assembly-2-20261204/defense-5min-zh.pptx) | 展板与 12 页答辩稿，答辩稿自带逐页讲稿、图表和越障视频 |

## 工程文件

| 下载 | 用途 |
| --- | --- |
| [总装2 STEP](https://github.com/zyj123-ENG/-/releases/download/citrus-rover-assembly-2-20261204/assembly-2-cad-step.zip) | 原总装的中性 CAD 几何，新增软管及传感器安装见 Blender 工程 |
| [机构动作 Blender](https://github.com/zyj123-ENG/-/releases/download/citrus-rover-assembly-2-20261204/assembly-2-mechanisms.blend) | 前侧 18→36 mm 示例，后侧固定软管落果和同一小车两次对接换箱 |
| [长行程与传感器 Blender](https://github.com/zyj123-ENG/-/releases/download/citrus-rover-assembly-2-20261204/assembly-2-lift-and-sensors.blend) | 同机位对照第 1 帧低位、第 63 帧高位，一级架 140 mm、二级臂台 280 mm |
| [果园与传感器 Blender](https://github.com/zyj123-ENG/-/releases/download/citrus-rover-assembly-2-20261204/assembly-2-orchard-and-sensors.blend) | 果园行间、升降够果和田头交接场景，第 62 帧查看腕部相机对果几何视角 |

[Release 附件总览](https://github.com/zyj123-ENG/-/releases/tag/citrus-rover-assembly-2-20261204) · [附件 SHA-256](SHA256SUMS)
