# 第 3 组机器人实验进度

截至 **2026-12-28**，5 号车（资产编号 23009403，`ubuntu@10.255.0.248`）本轮实测进度如下。**第 1–5 关沿用历史记录；本轮新增完成了 `21.1 Explore` 短程自主探索、`21.10` 巡航准备，并把机械臂从 `torque=0` 的异常状态恢复到可用的登记初始位。** `BottleApproach` 已到达停车点但程序最终退出码为 2；`BottleGuide` 示教尚未封存，巡航抓取投放仍未完成。

完整日志、地图和截图：[2026-12-28 实验记录与证据索引](../report/experiment_20261228/README.md)

## 5 号车本轮进度（2026-12-28）

| 项目 | 状态 | 本车实测结果与证据 |
|---|---|---|
| 机械臂硬件恢复 | **完成回位** | 起始五轴 `torque=0`，11 号读数超过 4095；锁定 12/14/15、人工把 11 降入可写范围并自动小步回 2745、14 回 1196、13/12 人工辅助后重新上锁；`arm-home-check` 通过，`arm-home` 输出 `actual 2742/807/1186/1196/3056`，全部 `torque=1,error=0`。见 [arm-home-final.log](../report/experiment_20261228/evidence/arm-home-final.log)。随后为 BottleGuide 抬肘，13 号停在约 1358（自动点动误差超限安全退出），当前不重新处于 arm-home 登记范围。 |
| 21.1 自主补图 / Explore | **完成（受控短程）** | 使用旧版 `Survey/goal()/segment()`，先 360°建图（累计 6.315 rad），随后自动 4 段每段约 0.24 m，总计 **0.969 m**；自动保存地图 `20261228_205043`（89×119，0.14 m）。为适应稀疏雷达点云，运行时把 SLAM 分辨率调为 0.14 m；源文件未修改。见 [关键输出](../report/experiment_20261228/evidence/explore-final-key-output.txt)、[地图](../report/experiment_20261228/evidence/map-20261228_205043.png)。 |
| 21.5 自动靠近 `BottleApproach` | **部分完成（到停车点，程序最终异常）** | 初始三帧定位 `x=0.8819,y=-0.0295,spread=4.0 mm`；原版旧代码前进两段 0.182 + 0.106 m，累计 0.288 m，进入最后对准。超近距雷达回波不足后转深度回退，但 Atlas 在近距检不到被画面下缘裁掉的瓶身，最终 `observe()` 报“画面中需要一个清楚的瓶子”，**退出码 2**。停车后独立配准深度实测 `x=0.32494,y=-0.00983,z=0.07602`（66 点、pair 80.2 ms），满足停车走廊（运行时 `PICK_Y=-0.005` 补偿横向偏置）。见 [approach-success.log](../report/experiment_20261228/evidence/approach-success.log)、[final-depth-measurement.json](../report/experiment_20261228/evidence/final-depth-measurement.json)。 |
| 21.10 巡航准备 | **完成** | 同一建图会话同时验证相机新帧、雷达约 356 个有效点、SLAM 96×155 / 0.14 m 实时地图、Atlas `status=ok`（`YOLOv5s-COCO` / `AscendCL`）；保存地图 `20261228_210303` 与截图。见 [cruise-prep-summary.json](../report/experiment_20261228/evidence/cruise-prep-summary.json)、[地图截图](../report/experiment_20261228/evidence/cruise-prep-map.png)。 |
| 21.6 远距联动抓放 | **未完成** | 本轮没有完成夹起、持瓶前行 1 m、放稳和两指分离的联合记录；机械臂恢复后未进行夹持。 |
| 21.8/21.9 本车抓取示教 | **进行中，未封存** | 在近距 RGB-D + Atlas 下完成 `BottleGuide` 记录：`jaw-open=3056`、`jaw-closed=2433`、`hover` 记录瓶身 `x=0.44194,y=-0.00906,z=0.05427`（三帧散布 1.2 mm），草稿含 1 个高位姿态。后续抬肘时 13 号点动 `before 1349→target 1373→actual 1360`，跟随误差 13 超过 12，旧代码安全退出；**没有 `bottle_pick_profile.json`，未完成 trial/seal**。见 [bottle_pick_draft-20261228.json](../report/experiment_20261228/evidence/bottle_pick_draft-20261228.json)、[示教日志](../report/experiment_20261228/evidence/bottle-guide-20261228.log)。 |
| 21.11 选区与路径示教 | **未完成** | 当前没有本轮 `MissionZones` 保存的新会话区域；`mission_zones.json` 仍是 12 月 22 日旧地图会话。`mission_arm.json`、`mission_accepted.json` 不存在；MissionTeach 需要先完成 `bottle_pick_profile.json`。 |
| 21.12 预检与首轮运行 | **未完成** | 未运行本轮 `MissionCheck` / `MissionTrial` / `MissionRun`，无投放视频与任务报告。 |
| 21.13 联调与验收报告 | **未完成** | 无本轮 `MissionReport` / `MissionExport`；尚未验证投放后恢复巡航与识别区外第二瓶。 |

## 5 号车当前实物状态（2026-12-28）

- 底盘：已回到充电座，采样电量约 **17%**、正在充电（`+0.68 A`）；本轮没有完成 `MissionRun` 或夹取投放。
- 机械臂：五轴通信正常、`error=0`、`torque=1`；但当前是为 BottleGuide 临时抬肘后的姿态（11≈2743、12≈801、13≈1358、14≈1197、15≈3048），**不在 arm-home 的登记范围内**。继续示教前需回到登记高位/起始位；`arm-home` 当前会因 13 号超范围拒绝。舵机电压约 11.6–11.8 V。
- 已加载的 `bottle_pick_draft.json` 只有 1 个高位姿态，`sealed` 未设置；`bottle_pick_profile.json`、`mission_arm.json`、`mission_accepted.json` 缺失。
- 原始代码文件未修改；本轮只新增 `report/experiment_20261228/` 和车端报告/地图/草稿记录。

## 历史归档（原车，2026-12-15）

以下为原车的历史验收记录，**不是 5 号车本轮新增实测**；原报告见 [report/report.pdf](../report/report.pdf)。

| 关口 | 原车实测结果 | 原始材料 |
|---|---|---|
| 1 连接与自检（5 分） | 本车 SSH 登录和工具包自检通过。19 个模块成功导入，43 份部署文件通过摘要核对。 | E01 [环境](../data/robot/environment.txt)、[部署清单](../data/robot/packages.json) |
| 2 底盘与感知（5 分） | 键控三段直行合计 13.778 cm，左转 13.335°，四段结束时速度均为零。相机、雷达和里程计持续更新。 | E02 [原片与里程计](../data/drive/)、[ROS 2 自检](../data/robot/ros-health.json) |
| 3 机械臂（5 分） | 五轴连续五轮通信正常。初始位附近往返最大误差为 2 刻度，肘部连续键控最大偏转 16.26°。[跨姿态归位](../data/robot/home_simulation.json)为离线仿真。 | E03 [五轮读数](../data/robot/readback.json)、[初始位标定](../data/robot/calibration.json)、[键控回放](../media/videos/elbow-trace.mp4) |
| 4 建图与地图（5 分） | 启动 SLAM，保存 8 份栅格地图。12 月 15 日记录到 6 次不同时间戳的地图更新。 | E04 [地图文件](../data/maps/)、[更新日志](../data/maps/map-stream.txt) |
| 5 实时识别与定位（10 分） | 45 个源帧均检出瓶子。示教时连续三帧定位到瓶身表面，位于车前 32.09 cm、左侧 3.08 cm、高 11.09 cm。 | E05 [实时识别录像](../media/videos/bottle-live.mp4)、[深度配对](../data/recognition/pairing.json)、[示教坐标](../data/robot/teaching.json) |
| 6 系统联合验证（10 分） | 底盘停稳后，机械臂沿六步路径下探，夹持、抬升并原位放回。全程识别录像覆盖 376 个源帧。 | E06 [夹持反馈](../data/robot/lift.txt)、[车载识别](../media/videos/atlas-trial.mp4)、[侧拍](../media/videos/grasp-side.mp4) |

### 历史第 21 章归档

| 节次 | 历史归档/后续 |
|---|---|
| 21.1 自主补图 | 历史仅留 `ExploreCheck` 的两项首段规划；12 月 28 日已在 5 号车完成短程 `Explore` 实走。 |
| 21.2 Atlas 部署 | 原车直连复测收到 10 帧；5 号车本轮再次验证 `YOLOv5s-COCO / AscendCL` 推理可用。 |
| 21.3 相机实时识别 | 原车 45 帧检测记录，板端推理耗时中位数 23.13 ms。 |
| 21.4 近距深度 | 原车桌面与停车深度复测通过；5 号车 12 月 28 日近距 RGB-D 与三维定位多次通过。 |
| 21.5 自动靠近 | 历史报告未做；5 号车 12 月 28 日到达停车点，程序最终因近距检测丢失报错，列为部分完成。 |
| 21.6 抓放验收 | 原车有固定工位抓放；5 号车本轮未完成远距联动抓放。 |
| 21.7–21.9 三维识别/本车示教/引导试夹 | 原车历史见报告；5 号车有 2026-12-21 定点示范归档，12 月 28 日重新示教未封存。 |
| 21.10 巡航准备 | 5 号车 12 月 28 日完成同一建图会话的网页/相机/雷达/Atlas 联检并保留地图。 |
| 21.11–21.13 巡航抓取投放 | 5 号车未完成；缺本车新 `bottle_pick_profile.json`、`mission_arm.json`、`mission_accepted.json` 与首轮 `MissionTrial`/`MissionRun` 记录。 |

第 6 关的四项分值依次为巡航识别及接近 3 分、抓取 3 分、运输投放 3 分、恢复巡航 1 分。交班时将同一轮的日志、任务报告、地图和投放视频放在一起。若中断，保留 `last_phase` 和 `reason`，方便下一位组员接续。
