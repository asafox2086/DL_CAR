# 校园垃圾捡拾机器人 · DL_CAR

**将端侧视觉、三维定位、自主探索与机械臂抓放连接成可追溯的实机闭环。**

[📄 最终实验报告 · 11 页](实验报告/report.pdf) · [▶ 全流程实拍](实验报告/videos/final.mp4) · [▶ 定点抓放录像](实验报告/videos/atlas-trial.mp4) · [核心源码](code/turtlebot/robot/) · [tb4 重构包](archive/car5-code-20261230/tb4/)

基于 **TurtleBot 4 + OAK-D + RPLIDAR + 五轴机械臂 + Atlas 200I DK A2**，以透明塑料空瓶为目标，完成从环境感知到移动抓放的六大关口验证。3 号车完成第 1–5 关实测、定点抓放闭环与置信度阈值对照；5 号车通过分层 `tb4` 包完成自主探索，以及自动定位、靠近、展臂对准、夹持抬起与转臂放下。

## 核心实测指标

以下数据对应[最终报告源码](实验报告/report.tex)中的实机记录。

| 能力 | 实测结果 | 场景 |
| :--- | :--- | :--- |
| 自主探索 | **0.14 m** 栅格；**360°** 旋转建图；**4 段**自动前进共 **0.969 m** | 5 号车，保存 **89 × 119** 格地图 |
| 自动靠近 | 初始定位 **x = 0.882 m**；停靠后深度复测 **x = 0.325 m、y = −0.010 m** | 5 号车，地面直立空瓶 |
| 端侧识别 | **45/45** 源帧检出；板端推理中位耗时 **23.13 ms** | 3 号车，**11.6 s** 实时录像 |
| RGB–深度配对 | 两次复测时间差均为 **0.07 ms** | 3 号车，源时间戳配对 |
| 三维定位 | 四组场景三帧离散度 **0.7–9.7 mm** | 3 号车，检测框内深度聚类 |
| 机械臂标定 | 五轴初始位往返误差 **0–2 刻度** | 3 号车，关节回读 |
| 定点抓放 | **95.69 s** 内 **376/376** 次推理检出瓶子；放回后框下缘较起点相差 **1 px** | 3 号车，车载画面与现场侧拍互证 |

## 实机演示画廊

### 5 号车 · 自动靠近到抓取放下

| 自动靠近目标瓶 | 停车展臂对准 | 夹持抬起空瓶 | 转臂平稳放下 |
| :---: | :---: | :---: | :---: |
| ![5 号车自动靠近目标瓶](实验报告/figures/final-approach.jpg) | ![5 号车停车展臂对准](实验报告/figures/final-reach.jpg) | ![5 号车夹持抬起空瓶](实验报告/figures/final-lift.jpg) | ![5 号车转臂放下空瓶](实验报告/figures/final-place.jpg) |

**[观看全流程实拍 →](实验报告/videos/final.mp4)**

### 3 号车 · 识别、定点抓放与阈值实验

| 单图识别与桌面定位 | 抓放过程置信度 |
| :---: | :---: |
| ![Atlas 单图检测与桌面三维定位](report/figures/recognition.png) | ![376 帧抓放过程的瓶子置信度](report/figures/confidence.png) |

| 抬升前 | 夹持抬起 | 原位放回 |
| :---: | :---: | :---: |
| ![3 号车抬升前画面](实验报告/figures/frame-161.jpg) | ![3 号车夹持抬起画面](实验报告/figures/frame-201.jpg) | ![3 号车放回后画面](实验报告/figures/frame-261.jpg) |
| 框下缘 **477 px** | 框下缘 **451 px** | 框下缘 **478 px** |

[车载抓放录像](实验报告/videos/atlas-trial.mp4) · [现场侧拍](实验报告/videos/grasp-side.mp4) · [实时识别](实验报告/videos/bottle-live.mp4)

**阈值选择来自动态场景实测。** 两轮静止实验各 50 帧，在 0.90 阈值下均保留全部瓶框；抓放录像在 0.80 阈值下保留 312/376 帧，在 0.40 下保留 376/376 帧。系统以较低检测阈值维持遮挡期观测，再通过深度聚类与连续帧空间一致性校验抑制定位跳变。

## 系统架构与代码亮点

```mermaid
flowchart LR
    CAM["OAK-D · RGB / 深度 / 内参"]
    LIDAR["RPLIDAR · 激光扫描"]
    BASE["Create 3 · 底盘"]
    ATLAS["Atlas 200I DK A2<br/>YOLOv5s · AscendCL"]

    subgraph TB4["车端 ROS 2 Humble · tb4"]
        HW["hardware<br/>传感器 / 推理桥 / 舵机总线"]
        PER["perception · bottle.py<br/>时间配对 / 深度聚类 / 三维定位"]
        SLAM["slam_toolbox<br/>占用栅格 / 位姿"]
        NAV["nav · approach.py<br/>自主探索 / 两阶段靠近"]
        TASK["mission · runner.py<br/>任务状态机 / 日志归档"]
        ARM["arm · pick.py<br/>示教轨迹 / 夹持反馈"]
        APP["apps · 网页监控"]
    end

    CAM --> HW
    HW <-->|图像 / 检测结果| ATLAS
    HW --> PER
    LIDAR --> SLAM
    BASE -->|里程计| SLAM
    LIDAR --> NAV
    SLAM --> NAV
    PER -->|目标坐标| TASK
    TASK --> NAV
    NAV -->|速度指令| BASE
    NAV -->|停靠反馈| TASK
    TASK --> ARM
    ARM <-->|位置 / 电流| SERVO["五轴机械臂"]
    TASK --> APP

    classDef device fill:#e0f2fe,stroke:#0284c7,color:#0c4a6e
    classDef logic fill:#eef2ff,stroke:#6366f1,color:#312e81
    class CAM,LIDAR,BASE,ATLAS,SERVO device
    class HW,PER,SLAM,NAV,TASK,ARM,APP logic
```

`tb4` 按硬件接口、感知、导航、机械臂、任务编排和监控分层：`hardware` 统一底层通信，`perception` 输出目标空间位置，`nav` 与 `arm` 分别执行移动和操作，`mission` 组织状态跃迁，`apps` 展示运行状态。视觉结果保留源时间戳，本地控制结合雷达、里程计与关节反馈闭环运行。

| 核心模块 | 关键工程实现 |
| :--- | :--- |
| [perception/bottle.py](archive/car5-code-20261230/tb4/perception/bottle.py) | 采用 `raw=True` 订阅与显式反序列化；以源时间戳配对深度，结合三级 ROI 回退、近距分位数聚类和连续帧确认，处理大图像消息与透明瓶背景穿透。 |
| [nav/approach.py](archive/car5-code-20261230/tb4/nav/approach.py) | 将靠近拆分为远距停车定位、分段前进与近距低速接近；融合视觉目标、雷达瓶身回波和里程计，停车后复核目标位置。 |
| [arm/pick.py](archive/car5-code-20261230/tb4/arm/pick.py) | 从示教姿态提取主导关节，按轨迹下探并逆序抬升；以位置和电流确认夹持，异常中断时保持已夹持状态。 |
| [mission/runner.py](archive/car5-code-20261230/tb4/mission/runner.py) | 用显式任务状态机连接目标锁定、对准停车、抓取与持瓶动作；将状态跃迁、耗时及关键读数归档为 JSON，支持逐阶段追溯。 |

## 六大关口 · 成果与证据

| 关口 | 状态 | 实机成果 | 证据入口 |
| :--- | :---: | :--- | :--- |
| 1 · 连接与自检 | ✅ 完成 | 硬件身份核对；19 个依赖模块通过检查，43 份部署文件摘要一致 | E01 · [环境记录](data/robot/environment.txt) · [部署清单](data/robot/packages.json) |
| 2 · 底盘与感知 | ✅ 完成 | 三段直行累计 13.778 cm，左转 13.335°；运动与传感器反馈闭环 | E02 · [里程计汇总](data/robot/movement-summary.json) · [底盘与识别演示](实验报告/videos/drive-and-detect.mp4) |
| 3 · 机械臂 | ✅ 完成 | 五轴标定、点动与保持验证；肘部连续键控最大偏转 16.26° | E03 · [标定记录](data/robot/calibration.json) · [点动实拍](实验报告/videos/elbow.mp4) · [反馈回放](实验报告/videos/elbow-trace.mp4) |
| 4 · 建图与自主探索 | ✅ 完成 | 3 号车保存 8 份地图；5 号车完成旋转建图与分段自主探索 | E04、E08 · [地图数据](data/maps/) · [最终报告](实验报告/report.pdf) |
| 5 · 识别与定位 | ✅ 完成 | Atlas 实时检测、RGB–深度配对、三维定位及视觉—雷达交叉复核 | E05 · [识别数据](data/recognition/live-45.json) · [配对记录](data/recognition/pairing.json) · [定位复核](data/robot/stationary-depth.txt) |
| 6 · 系统联合验证 | ✅ 完成 | 3 号车定点抓放闭环；5 号车自动定位、靠近、夹取抬升与放下 | E06–E08 · [示教记录](data/robot/teaching.json) · [逐帧数据](data/trial/frames.csv) · [全流程实拍](实验报告/videos/final.mp4) |

## 仓库导览与数据复核

| 路径 | 内容 |
| :--- | :--- |
| [实验报告/](实验报告/) | 最终 PDF、LaTeX 源码、配图、7 段视频及排查附件 |
| [code/](code/) | 车端控制、感知算法、实验采集与离线分析源码 |
| [archive/car5-code-20261230/tb4/](archive/car5-code-20261230/tb4/) | 5 号车分层重构包 |
| [data/](data/) | 地图、里程计、关节反馈、识别结果与抓放源帧 |
| [report/figures/](report/figures/) | 识别、置信度与关节反馈图表 |
| [report/verify.py](report/verify.py) | 基于 Python 标准库的数据一致性复核脚本 |

在仓库根目录使用 Python 3.9 及以上版本运行：

```bash
python report/verify.py
```

脚本复核地图与里程计统计、示教读数、识别耗时、图片摘要、阈值对照，以及 376 条抓放记录与源图的对应关系。

## 团队成员

**第 3 组 · 深度学习与强化学习课程实践**

| 成员 | 主要贡献 |
| :--- | :--- |
| 胡文锦 | 3 号车部署、感知与定位、标定示教、定点抓放、阈值实验及雷达诊断 |
| 苏泓宇 | 5 号车 `tb4` 重构、自主探索、图像订阅修复、机械臂恢复与全流程实机联调 |
| 陶赞宇 | 现场安全监护、夹口与瓶底承重核验、侧拍采集、实验记录与报告核对 |
