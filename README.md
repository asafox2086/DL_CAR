# 写在前面（此部分为人类写的）

1. 小车非常容易没电，虽然很多操作在座不能操作，但在ai工作的时候请把车上座充电 ，不然一个多小时就倒闭了
2. 电池在桌上，但是也是非常容易没电，在不需要移动的时候直接用插座就行
3. 机械臂的供电时那个电池，底座的供电时那个座
4. 机械臂一断电就直接软了
5. 该实验不要用gpt做


# shy 干的事情

1. 重构后的代码在 archive/car5-code-20261230
2. 最后的视频在 video/final.mp4
3. 完成了自动定位瓶子和夹瓶子


# 第 3 组 · 校园垃圾捡拾机器人实验

**[机器人实验报告 · 14 页](report/report.pdf)**　·　[抓放全程识别录像](media/videos/atlas-trial.mp4)　·　[夹爪现场录像](media/videos/grasp-side.mp4)

2026 年 12 月，第 3 组用 TurtleBot 4、OAK-D、机械臂和 Atlas 200I DK A2 做了空瓶识别与定点抓放实验。车载相机提供彩色图和深度图，Atlas 标出瓶子，车端把瓶壁上的测量点换算到底盘坐标系。停车后，机械臂按本车示教的六步路径下探、夹持、抬升，再把瓶子放回原处。

## 当前使用 5 号车（资产编号 23009403）

**[5 号车原车程序](https://github.com/asafox2086/DL_CAR/tree/car5-original)　[单独下载 ZIP](https://github.com/asafox2086/DL_CAR/archive/refs/heads/car5-original.zip)　[连接和诊断](docs/car5.md)**　接入实验室内网后，在 Windows 双击 [5号车.cmd](5号车.cmd)。新电脑先选 **1 登记公钥**，再选 **2 登录** 或 **3 综合自检**。无线地址为 `ubuntu@10.255.0.248`。组内 Atlas 为 `lab_c1g03@10.254.30.107`，端口 2222。根目录的 `Login.cmd` 对应旧车。

| 入口 | 用途 |
| --- | --- |
| 4 | 检查 Atlas 识别 |
| 5、6 | 比对 5 号车原有的定点示教，取回原工位参考图 |
| 7、8 | 查看巡航配置文件、读取原车五轴状态 |

5 号车当前运行原车程序。原始源码和仅整理排版的版本分别记录在独立分支的两个提交中。主分支保留本组历史实验和移植资料。请通过专用分支下载车端代码，按[原车说明](docs/car5.md)接续实验。

## 新组员从这里开始

**同步实验进度**　已有仓库的成员在根目录运行 `git pull --ff-only`，随后查看[六关进度](docs/progress.md)和[交班记录](docs/session.md)。[历史资料索引](archive/README.md)可查原版上手说明、旧报告、原始视频、制作脚本及 4,098 项交接清单。

**选择车辆**　使用 5 号车请按[新车指南](docs/car5.md)操作。复核第 3 组原有实验时使用[旧车交接指南](docs/README.md)和原始记录。

**[交接指南](docs/README.md)** 提供新电脑配置、实车连接、识别与示教流程、录像导出和中断接续。按 [任务书与操作手册](docs/course/) 查验收要求，按 [随车说明和识别指南](docs/kit/) 查具体模块。

| 目的 | 入口 |
| --- | --- |
| 复核已经完成的实验 | [从报告页码找代码和原始材料](code/) · [统一复核脚本](code/verify.py) |
| 换电脑接手已部署的车 | [本机准备工具](tools/prepare_team.py) · [成员入口](tools/team.ps1) · [组内配置格式](tools/team.example.json) |
| 接续试夹和原路放回 | [六步示教与抓放](code/turtlebot/robot/bottle_pick.py) · [工位记录](code/turtlebot/arm_observations/station_teach.txt) · [试夹录像](data/trial/) |
| 按验收项目交接 | [实验进度和下一步](docs/progress.md) · [交班记录模板](docs/session.md) |

![第 3 组实验平台与目标瓶](media/photos/platform.jpg)

## 小车实验代码

[按手册和报告页码查源码](code/)　·　[车端与机械臂](code/turtlebot/)　·　[采集和仿真](code/experiments/)　·　[复现四段录像](code/media/)

要跟一遍空瓶抓放，可依次查看 [Atlas 推理桥](code/turtlebot/robot/atlas_bridge.py)、[三维定位](code/turtlebot/robot/bottle_localize.py)、[示教记录](code/turtlebot/fixtures/teaching/bottle_pick_profile.json)、[抓放程序](code/turtlebot/robot/bottle_pick.py)和[逐帧结果](data/trial/)。仓库根目录运行 `python code/verify.py`，可在电脑上复核报告数据、程序摘要和示教记录。车载检测使用本组 Atlas 服务上的 YOLOv5s-COCO，后端为 AscendCL。5 号车工具单独生成在 .car5 目录。个人 SSH 私钥由每台电脑自行生成。

## 先看识别

[11.6 秒实时识别录像](media/videos/bottle-live.mp4)里，45 个源帧都检出了瓶子。下图左边是一次单图请求的结果，右边是桌面三维定位时的检测结果。细框标示 Atlas 返回的像素坐标，框上方是类别和置信度。

![单图和桌面实时识别，置信度分别为 0.6454 和 0.8441](report/figures/recognition.png)

车端使用检测框筛选瓶身深度。以右图为例，程序在 247 个采样点中取得 236 个有效深度值，筛选后保留 169 个点。连续三帧定位得到瓶身表面在车前 35.29 cm、左侧 2.80 cm、高 10.17 cm。后续调整工位后，示教目标位于车前 32.09 cm、左侧 3.08 cm、高 11.09 cm。

## 再看一次完整抓放

[96 秒车载录像](media/videos/atlas-trial.mp4)按源图时间戳回放。下表列出同一轮试验的三个时刻，框下缘的纵坐标从图像顶端向下计算。

| 00:40.9 · 抬升前 | 00:51.1 · 抬起 | 01:06.4 · 放回后 |
|---|---|---|
| ![抬升前](media/photos/frame-161.jpg) | ![抬起](media/photos/frame-201.jpg) | ![放回后](media/photos/frame-261.jpg) |
| [源帧 161](data/trial/rgb/000161.jpg) · 477 px | [源帧 201](data/trial/rgb/000201.jpg) · 451 px | [源帧 261](data/trial/rgb/000261.jpg) · 478 px |

抬起时框下缘上移 26 像素，放回后与起点相差 1 像素。[现场录像](media/videos/grasp-side.mp4)从外侧记录了瓶口与夹爪的相对位置，单独计时。公开版从手机原片的 1.5 秒开始，裁去开头的终端画面并静音。

![376 个源帧的瓶子置信度](report/figures/confidence.png)

**为什么要在抓放过程中复测阈值？** 两轮静止实验中，置信度下限设为 0.90 时，每轮都保留了 50 帧。抓放录像中最高置信度为 0.8927，最低值 0.5404 出现在第 208 帧，此时夹爪与瓶口重叠。用 0.80 离线筛选这段录像可保留 312 帧。报告第 9–10 页给出了不同阈值的比较。

## 按操作手册查实验与原始材料

| 手册章节 | 报告页码 | 实测结果 | 对应材料 |
|---|---|---|---|
| 1–14、18 · 环境与自检 | 2 | 19 个模块导入成功，43 份部署文件通过摘要比对，12 月 15 日上午版通过 138 项离线测试 | [环境](data/robot/environment.txt) · [部署清单核对](data/robot/packages.json) · [ROS 2 话题和 TF](data/robot/ros-health.json) |
| 15 · 底盘键控 | 3 | 三段直行合计 13.778 cm，左转 13.335° | [分段原片与 1224 条里程计](data/drive/) · [四段里程计读数](data/robot/movement-summary.json) · [底盘与识别演示](media/videos/drive-and-detect.mp4) |
| 16–17 · 五轴标定 | 4、14 | 五轴初始位附近的往返误差最大为 2 刻度 | [五轮通信](data/robot/readback.json) · [标定](data/robot/calibration.json) · [保持](data/robot/hold.json) · [手腕与空爪](data/robot/wrist-jaw.csv) · [夹爪复测](data/robot/jaw-test.json) · [近照对照](code/experiments/offline/jaw/) · [松爪与回撤](code/turtlebot/arm_observations/station_teach.txt) |
| 16–17 · 肘部键控 | 4 | 三段点动累计约 1.49°，另一次连续键控最大偏转 16.26° | [分段录像](media/videos/elbow.mp4) · [分段采样](data/robot/E03-elbow-samples.csv) · [连续反馈回放](media/videos/elbow-trace.mp4) · [253 个采样点](data/robot/elbow-continuous.tsv) |
| 19–20、21.1 · 建图与补图规划 | 3 | 保存 8 份地图。两次规划分别给出直行 0.15 m 和先转 20° 再前进 0.24 m 的首段目标 | [地图文件](data/maps/) · [方案一](data/maps/plan-a.txt) · [方案二](data/maps/plan-b.txt) · [地图更新](data/maps/map-stream.txt) |
| 21.2–3 · 部署与识别 | 5 | 直连与定位复测各收到 10 帧结果。实时录像的板端推理耗时中位数为 23.13 ms | [单图](data/recognition/photo-response.txt) · [直连](data/recognition/atlas-direct.txt) · [定位复测](data/recognition/atlas-bottle-recheck.txt) · [AscendCL](data/recognition/live-10.txt) · [45 帧结果](data/recognition/live-45.json) · [源图](data/recognition/live-rgb/) |
| 21.4、21.7 · 近距深度与定位 | 6–7 | 两次配对复测的时间差均为 0.07 ms。停车复核测得前向 32.39 cm，三次雷达匹配点为 6、9、8 | [相机内参](data/recognition/camera.json) · [配对](data/recognition/pairing.json) · [桌面首轮](data/recognition/E05_table_run1/) · [标签测距](data/recognition/label-depth.json) · [停车复核](data/robot/stationary-depth.txt) |
| 21.7–9 · 本车示教和定点抓取 | 7–8、12 | 空爪开位 5213、闭位 6297。自动抓取时在 5660 刻度出现夹持反馈，六步抬升回到示教高位 | [验收位置与路径](data/robot/teaching.json) · [抬升记录](data/robot/lift.txt) · [下探照片](media/photos/low.jpg) · [持瓶照片](media/photos/held.jpg) |
| 拓展 · 置信度与场景对照 | 9–10 | 两轮各 50 帧，另以 19 张图片核对跨场景表现 | [阈值一](data/recognition/conf_test_1797299155298790061/) · [阈值二](data/recognition/conf_test_1797299228122443272/) · [跨场景结果](data/recognition/cross-scene.json) |
| 拓展 · 离线仿真与回放 | 11 | 三种瓶径共采样 270 个姿态，比较两种转向路径和四轴归位顺序。18 组模拟夹持反馈符合预期 | [瓶径](data/robot/simulation.json) · [转向](data/robot/transit_comparison.json) · [归位](data/robot/home_simulation.json) · [夹持判定](data/robot/E06-replay-result.json) |

手册第 21 章第 1 节的记录包含补图规划和保存的地图，实际底盘位移来自键盘控制。第 17 章区分标定附近的小幅回位、示教高位回撤和跨姿态归位仿真。第 18 章的记录是网页服务依赖自检。

## 如何复核抓放记录

采集时段为 2026-12-15 **17:44:43.106 至 17:46:18.796**（北京时间）。[frames.csv](data/trial/frames.csv) 每行对应一次板端返回。按 `seq` 查找 [detections.jsonl](data/trial/detections.jsonl) 中的检测框、类别与置信度。CSV 的 `image` 列相对于文件所在目录，指向 [rgb/](data/trial/rgb/) 下的原始 JPEG。

- `inference_ms` 是板端推理耗时，中位数 23.12 ms。`round_trip_ms` 是车端请求的往返耗时，中位数 186.7 ms。
- `bbox` 按左、上、右、下排列，单位为像素，原图宽 640、高 480。`source_ns` 是源图时间戳。
- [采集汇总](data/trial/complete.json)包含 376 条结果、376 张匹配原图、376 个含瓶源帧。这个比例描述本次录像中的检出情况。识别录像按原始帧和日志重新绘制细框，以 10 fps 编码。

## 复核数据与生成报告

在仓库根目录运行 `python report/verify.py`，可用 Python 3.9 及以上版本的标准库复核地图、里程计、关节读数、图片摘要和识别统计。

[机器人报告源码](report/report.tex)使用 XeLaTeX 和 ctex，优先选用宋体和黑体，系统缺少这两款字体时使用 Fandol。仓库内已保存[矢量图和高清 PNG](report/figures/)。如需重画，安装 Matplotlib、NumPy 和 Pillow 后运行 `python report/plot.py`。保留目录结构和 `code/experiments/offline/jaw/` 中的近照，在 `report/` 内运行两次 `xelatex report.tex` 即可生成 PDF。
