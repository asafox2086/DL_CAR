# 第 3 组 · 校园垃圾捡拾机器人实验

**[阅读机器人实验报告（PDF，3 页）](report/report.pdf)**　·　**[观看抓放全程识别录像（96 秒）](media/videos/atlas-trial.mp4)**　·　**[观看夹爪现场录像](media/videos/grasp-side.mp4)**

2026 年 12 月，第 3 组使用 TurtleBot 4、OAK-D、五轴机械臂和 Atlas 200I DK A2 完成底盘运动、局部建图、空瓶三维定位与定点抓放。最后一次抓放期间，Atlas 返回 376 条瓶子检测结果，全部匹配到原始图像。板端推理耗时中位数为 23.12 ms。

![第 3 组实验平台与空瓶](media/photos/platform.jpg)

## 怎么看抓放实验

打开[车载录像](media/videos/atlas-trial.mp4)，从 **00:41** 看夹爪在瓶口处的位置，**00:51** 看瓶身抬起，**01:06** 看瓶身回到放置面。下面三张图来自同次试验，白框按 Atlas 原始坐标绘制。

| 抬升前 · 源帧 161 | 抬起 · 源帧 201 | 放回后 · 源帧 261 |
|---|---|---|
| ![抬升前](media/photos/frame-161.jpg) | ![抬起](media/photos/frame-201.jpg) | ![放回后](media/photos/frame-261.jpg) |
| 框下缘 477 px | 框下缘 451 px | 框下缘 478 px |

[现场录像](media/videos/grasp-side.mp4)从外侧拍摄夹爪和瓶口。公开版保留手机原片从 1.5 秒到结束的实验画面，裁去了开头的电脑终端，采用无声导出。两段录像各自计时，上表时间对应车载录像。

## 按任务查材料

| 关口 | 已记录的结果 | 可核对的材料 |
|---|---|---|
| E01 设备与环境 | 车端 19 个模块导入成功，建图、相机及导航软件包可用 | [环境自检](data/robot/environment.txt) |
| E02 底盘 | 三段直行累计 13.778 cm，左转 13.335° | [四段里程计摘要](data/robot/movement-summary.json) · [底盘与识别演示](media/videos/drive-and-detect.mp4) |
| E03 机械臂 | 肘部点动、连续键控和抓放路径示教 | [点动实拍](media/videos/elbow.mp4) · [分段采样](data/robot/E03-elbow-samples.csv) · [连续键控曲线数据](data/robot/elbow-continuous.tsv) |
| E04 局部建图 | 两段直行前后，空闲栅格增加 2,423 个 | [移动前地图](data/maps/before) · [移动后地图](data/maps/after) |
| E05 空瓶识别与定位 | 近距检测首轮 14 帧，13 帧配对深度。另一次停车复核得到瓶身表面点和三次雷达匹配结果 | [深度统计](data/robot/depth-round1.json) · [停车复核](data/robot/stationary-depth.txt) |
| E06 定点抓放 | 现场示教后夹瓶、抬升和原位放回 | [车载识别录像](media/videos/atlas-trial.mp4) · [现场录像](media/videos/grasp-side.mp4) · [逐帧数据](data/trial) |

## 如何复核最后一次识别

数据来自 2026-12-15 **17:44:43.106 至 17:46:18.796**（北京时间）。[frames.csv](data/trial/frames.csv) 每行对应一次板端返回。按 `seq` 可找到 [detections.jsonl](data/trial/detections.jsonl) 中的检测框、类别与置信度。CSV 的 `image` 列相对于该 CSV 所在目录，可直接定位到 [rgb/](data/trial/rgb/) 中的原始 JPEG。

- `inference_ms` 是板端推理耗时。`round_trip_ms` 是车端发出请求到收到结果的往返耗时。
- `bbox` 按左、上、右、下排列，单位为像素，图像宽 640、高 480。`source_ns` 是源图像时间戳。
- [complete.json](data/trial/complete.json) 汇总了 376 条结果、376 张匹配原图、376 个含瓶源帧。检出比例描述本轮采集画面。

## Atlas 板端实验

[板端实验报告（PDF）](atlas-labs/report.pdf) 收录垃圾图像分类、表情生成、财经文本分类和 YOLO26n 目标检测四项实验。对应的[实验图片](atlas-labs/figures)和 [LaTeX 源码](atlas-labs/Atlas板端实验报告.tex)一并归档。机器人抓放视频采用 YOLOv5s-COCO 与 AscendCL；板端课程报告中的 YOLO26n 采用 ONNX Runtime CPU 服务。

## 重新编译报告

安装带 `ctex`、Fandol 中文字体和 XeLaTeX 的 TeX Live。在 `report/` 下运行两次 `xelatex report.tex` 可生成机器人报告。在 `atlas-labs/` 下运行两次 `xelatex Atlas板端实验报告.tex` 可生成板端报告。保留仓库目录结构，正文图片通过相对路径加载。
