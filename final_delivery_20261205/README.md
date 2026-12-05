# 月球车式柑橘采摘与分装机器人｜总装2最终归档

2026 年第十二届江苏省大学生智能农业装备创新大赛 D 类概念设计。采摘主车负责行间通行、驻停采摘和按箱集果，接驳小车负责运走满箱并送回空箱。换箱前保存作业断点，换箱后继续未完成的行段。

![总装2采摘主车及接驳小车交接接口](figures/assembly-interface.jpg)

| 从哪里开始 | 可以看懂什么 |
| --- | --- |
| [整机设计与作业流程](design.md) | 六轮悬架、二级抬升、腕部相机、固定软管、换箱接口、雷达循航与续采如何配合 |
| [验证结果与复算路径](verification.md) | 仿真用的尺寸、路形、判据、对照数据及源文件位置 |
| [对话工程纪要与常见问答](design-decisions.md) | 从早期闸门卸果、V6排托到总装2整箱交接的改变，以及答辩中的数据口径 |
| [已知地图雷达仿真](navigation/) | 地图、代码、逐次汇总与测试结果 |
| [最终资料下载](#最终资料下载) | 研发报告、答辩、附件A–D、视频及可编辑工程 |

## 四项设计

1. **六轮随动与四角舵轮。** 主、副摇臂补偿轮下高差，两级平行四边形维持舵轴相对车架的安装方向。中轮自由滚子容纳横向速度分量。
2. **链式二级抬升。** 行驶时收低臂台，驻停后按果位抬升。长行程数字样机中，一级架移动 140 mm，二级臂台相对底盘移动 280 mm。
3. **固定软管与整箱交接。** 果实落入车尾工作位周转箱。尾架下放满箱至接驳滚筒台，确认承托后松爪。空箱返回后夹紧抬升。
4. **雷达循航与断点续采。** 前置雷达修正里程与惯性推算，控制器按行段登记进度。换箱后返回原断点，跳过已经完成的行段。

## 最终资料下载

| 材料 | 下载或阅读 |
| --- | --- |
| 研发报告 | [公开版 PDF](https://github.com/zyj123-ENG/-/releases/download/citrus-rover-final-20261205/assembly2-report-public.pdf) · [公开版 Word](https://github.com/zyj123-ENG/-/releases/download/citrus-rover-final-20261205/assembly2-report-public.docx) |
| 五分钟答辩 | [含部件导览、换箱与全流程视频的12页 PPT](https://github.com/zyj123-ENG/-/releases/download/citrus-rover-final-20261205/defense-final-zh.pptx) · [口语版讲稿](https://github.com/zyj123-ENG/-/releases/download/citrus-rover-final-20261205/defense-script-zh.docx) |
| 附件 A–D | [底盘复算、升降换箱工程、导航代码和日志、演示视频](https://github.com/zyj123-ENG/-/releases/download/citrus-rover-final-20261205/submission-attachments-A-D.zip) |
| 果园全流程 | [38.4 秒关节修正版视频](https://github.com/zyj123-ENG/-/releases/download/citrus-rover-final-20261205/orchard-workflow-joint-fixed.mp4) · [可编辑 Blender 工程](https://github.com/zyj123-ENG/-/releases/download/citrus-rover-final-20261205/orchard-workflow-joint-fixed.blend) |
| 分项演示 | [14.4 秒部件导览](https://github.com/zyj123-ENG/-/releases/download/citrus-rover-final-20261205/component-tour.mp4) · [9.6 秒升降换箱](https://github.com/zyj123-ENG/-/releases/download/citrus-rover-final-20261205/shuttle-exchange.mp4) |
| 基础模型 | [总装2 STEP、换箱机构、长行程升降、果园与传感器 Blender 工程](https://github.com/zyj123-ENG/-/releases/tag/citrus-rover-assembly-2-20261204) |
| 匿名展板 | [80 × 180 cm 印刷 PDF](../final_design_20261204/presentation/orchard-poster-800x1800mm.pdf) · [150 dpi PNG](../final_design_20261204/presentation/orchard-poster-150dpi.png) |

公开技术版报告保留 21 页研发正文、20 幅图和 10 张表，作者署名为项目组。发布附件可用 [SHA-256 校验表](SHA256SUMS.txt) 核对。早期方案可从[设计演变](../final_design_20261204/development-history.md)查阅。
