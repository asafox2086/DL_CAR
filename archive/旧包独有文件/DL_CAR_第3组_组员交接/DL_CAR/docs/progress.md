# 第 3 组机器人实验进度

截至 2026 年 12 月 15 日，**第 1–5 关均有本组实机记录，第 6 关已完成固定工位抓放**。下一轮从自动靠近瓶子开始，把行驶、抓取、运输投放和恢复巡航串在同一台车上验收。

[修订任务书与操作手册](course/) · [实验报告](../report/report.pdf) · [源码索引](../code/)

## 按修订任务书查证据

下表分值是任务书第四节规定的满分。证据编号对应报告第 13 页。

| 关口 | 本组实测结果 | 原始材料 |
|---|---|---|
| 1 连接与自检（5 分） | 本车 SSH 登录和工具包自检通过。19 个模块成功导入，43 份部署文件通过摘要核对。 | E01 [环境](../data/robot/environment.txt)、[部署清单](../data/robot/packages.json) |
| 2 底盘与感知（5 分） | 键控三段直行合计 13.778 cm，左转 13.335°，四段结束时速度均为零。相机、雷达和里程计持续更新。第 18 章对应网页服务依赖自检。 | E02 [原片与里程计](../data/drive/)、[ROS 2 自检](../data/robot/ros-health.json) |
| 3 机械臂（5 分） | 五轴连续五轮通信正常。初始位附近往返最大误差为 2 刻度，肘部连续键控最大偏转 16.26°。[跨姿态归位](../data/robot/home_simulation.json)为离线仿真。 | E03 [五轮读数](../data/robot/readback.json)、[初始位标定](../data/robot/calibration.json)、[键控回放](../media/videos/elbow-trace.mp4) |
| 4 建图与地图（5 分） | 启动 SLAM，保存 8 份栅格地图。12 月 15 日记录到 6 次不同时间戳的地图更新。 | E04 [地图文件](../data/maps/)、[更新日志](../data/maps/map-stream.txt) |
| 5 实时识别与定位（10 分） | 45 个源帧均检出瓶子。示教时连续三帧定位到瓶身表面，位于车前 32.09 cm、左侧 3.08 cm、高 11.09 cm。 | E05 [实时识别录像](../media/videos/bottle-live.mp4)、[深度配对](../data/recognition/pairing.json)、[示教坐标](../data/robot/teaching.json) |
| 6 系统联合验证（10 分） | 底盘停稳后，机械臂沿六步路径下探，夹持、抬升并原位放回。全程识别录像覆盖 376 个源帧。 | E06 [夹持反馈](../data/robot/lift.txt)、[车载识别](../media/videos/atlas-trial.mp4)、[现场侧拍](../media/videos/grasp-side.mp4) |

## 按操作手册第 21 章接续

| 节次 | 归档结果或下一轮验收条件 |
|---|---|
| 21.1 自主补图 | `ExploreCheck` 给出[直行 0.15 m](../data/maps/plan-a.txt)和[先转 20° 再前进 0.24 m](../data/maps/plan-b.txt)两项首段规划。自主探索实走待验收，需同步留存 `Explore` 轨迹与结束时的地图。 |
| 21.2 Atlas 部署 | 核对本组 Atlas 推理服务，车端[直连复测](../data/recognition/atlas-direct.txt)收到 10 帧结果，[后端记录](../data/recognition/live-10.txt)可核对模型和 AscendCL。 |
| 21.3 相机实时识别 | [45 帧检测记录](../data/recognition/live-45.json)对应 11.6 秒录像，板端推理耗时中位数 23.13 ms。 |
| 21.4 近距深度 | [桌面首轮](../data/recognition/E05_table_run1/result.json)从 247 个采样点中筛出 169 个瓶身点。另以[标签区域](../data/recognition/label-depth.json)对照测距。[停车复核](../data/robot/stationary-depth.txt)测得瓶身前向距离 32.39 cm。 |
| **21.5 自动靠近** | **待验收。** 留存 [BottleApproach](../code/turtlebot/robot/bottle_approach.py) 自动对准、分段行驶、雷达与深度复核、最后停车的连续记录。 |
| **21.6 抓放验收** | **固定工位抓放已有录像，远距联动待验收。** 同车连续记录远处定位、接近、夹起、持瓶前行 1 m，并从侧面核对放稳后两指分离。 |
| 21.7 三维识别与定点抓取 | [自动抓取记录](../data/robot/lift.txt)显示 15 号夹爪在 5660 刻度出现夹持反馈，14 号手腕分六步回到示教高位。 |
| 21.8 本车示教 | [本车记录](../data/robot/teaching.json)保存空爪开位 5213、闭位 6297 和从高位到低位的七个姿态。 |
| 21.9 引导试夹 | [工位日志](../code/turtlebot/arm_observations/station_teach.txt)记录试夹预检、松爪和回撤。[逐帧数据](../data/trial/)支持复核抓放过程。 |
| **21.10 巡航准备** | **待验收。** 在同一次建图会话中核对网页地图、相机、雷达及 Atlas 实时数据，保留起点附近已知空地的截图。 |
| **21.11 选区与路径示教** | **待验收。** 用 [MissionZones](../code/turtlebot/robot/bottle_mission.py) 保存巡航区和区内投放区，用 [MissionTeach](../code/turtlebot/robot/mission_arm.py) 记录收拢、展开和投放位置。 |
| **21.12 预检与首轮运行** | **待验收。** 保存 `MissionCheck` 结果、[MissionTrial 与 MissionRun](../code/turtlebot/robot/bottle_mission.py) 日志以及瓶子落入指定区域的连续视频。 |
| **21.13 联调与验收报告** | **待验收。** 导出 [MissionReport](../code/turtlebot/robot/mission_report.py)，核对投放次数、现场落稳确认与地图保存结果。复测投放后恢复巡航并识别区外第二瓶。 |

第 6 关的四项分值依次为巡航识别及接近 3 分、抓取 3 分、运输投放 3 分、恢复巡航 1 分。交班时将同一轮的日志、任务报告、地图和投放视频放在一起。若中断，保留 `last_phase` 和 `reason`，方便下一位组员接续。
