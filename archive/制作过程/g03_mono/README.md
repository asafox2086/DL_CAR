# 第 3 组校园垃圾捡拾机器人阶段实验报告

报告依据 2026 年 12 月 12 日的实机记录整理。

## 编译

- 将整个压缩包导入 Overleaf，主文件选 `main.tex`，编译器选 XeLaTeX。
- 本地使用含中文宏包的 TeX Live 时，在项目根目录连续执行两次 `xelatex main.tex`，以更新页数和交叉引用。
- 使用 Tectonic 时，执行 `tectonic main.tex`。本版以 Tectonic 编译验证。

## 组内更新

首页表格对应修订版任务书第四节的 15 个任务点。修改状态时，请同时更新首页统计、分项结果与末页待办。成员在“个人贡献与自评”表中按实际情况填写，可复制空白行增补成员。

## 图表来源

- `figures/map_before.png`、`figures/map_after.png` 对应第 3 页的两次地图记录。
- `figures/rgb_1.jpg`、`figures/rgb_2.jpg` 是第 5 页的两张车载相机原始图。报告以黑白版式排印，图像在 PDF 中显示为灰度。
- `figures/elbow.dat` 为 TikZ 绘图数据，分别是记录时间（秒）及相对起点偏转角（度）。`figures/elbow.tsv` 同时保存原始位置刻度。共 253 帧，来自 `arm_trace_20261212T090700729827Z.json`。
- 系统架构图和肘关节曲线均在 `main.tex` 中以 TikZ 绘制。

原始运行日志和实机视频归档在小组的实测材料中。