# 第 3 组 5 号车实验记录 · 2026-12-28

## 设备与代码

- 车辆：5 号车，资产编号 23009403，`ubuntu@10.255.0.248`，`wlan0 = e4:5f:01:ce:fc:f7`
- 底盘：TurtleBot 4 / Create 3，ROS 2 Humble，`ROS_DOMAIN_ID=1`
- Atlas：`lab_c1g03@10.254.30.107`，宿主指纹 `SHA256:kmt4/buw4JnH1ptd2boN/pdjf2026I0C5sVGjf/mUHc`，推理服务 `YOLOv5s-COCO` / `AscendCL`，已用 2222 端口隧道接入车端 `127.0.0.1:8765`
- 使用代码：`car5-original` 分支提交 `99b0197ce26996d787c823b39aa3d371f23bba53`（完整旧代码，含自动巡航、自动靠近、机械臂与任务模块）
- 车端 `SHA256.json` 运行前核对：52/52 文件通过，无额外/缺失源文件
- 本记录不包含任何口令、令牌或私钥；车端源代码未被修改

## 安全边界与现场状态

- 电量：开始满电在座 100%；实验结束时约 58%（14.64 V），已离座
- 实验全程保持底盘静止时再做机械臂/相机检查；发出的移动均为低速、单段、雷达安全门控
- 现场操作员确认地面环境安全、可执行移动；雷达 USB 经现场重新插紧后 `/scan` 恢复约 5 Hz、450～500 个有效点
- 机械臂本次保持舵机未使能（`torque=0`），未用于第二项抓放；第二项只涉及底盘巡航

## 实验一：`BottleApproach` 自动靠近

结果：**底盘自动靠近到停车点，但旧程序最后一段因近距 YOLO 瓶体被画面下缘裁掉而退出码 2，并非程序自己打印成功。**

关键过程（`evidence/approach-success.log`，原样保留）：

1. 开工前系统自检：雷达、里程计、电量、停靠、车轮、危险状态均持续更新；相机与 Atlas 识别均正常。
2. 初始三维定位（旧代码 `BottleObserver`，三帧，`spread_mm=4.0`）：
   `x=0.88194 m, y=-0.02954 m, z=0.01414 m`，`method=aligned_depth`。
3. 旧版 `bottle_approach.run(apply=True)` 的实际分段：
   - 第 1 段：前进 0.182 m，停车重新定位 `x=0.68594, y=-0.03499`
   - 第 2 段：前进 0.106 m，停车重新定位 `x=0.56994, y=-0.03280`
   - 远距段累计 0.288 m，进入最后对准
4. 最后对准时雷达在超近距目标回波不足，程序按规定停车并转用深度确认；但此时 Atlas 检测不到被下缘裁掉的瓶体，`observe()` 报 `画面中需要一个清楚的瓶子`，程序退出码 2。
5. 独立用同一套旧代码的 `bottle_point` + `to_base` 从停车时的配准深度帧复测：
   - `x=0.32494 m, y=-0.00983 m, z=0.07602 m`
   - 有效深度点 66，RGB/深度配对 80.2 ms
   - 验收区间：`0.267 < x < 0.330 m` 且 `|y-(-0.005)| <= 0.045 m`
   - 结果：**位置满足停车验收区间**

说明：为补偿本车相机光心与雷达瓶身回波的横向偏置，运行时把 `bottle_approach.PICK_Y` 由 `0.025` 临时设为 `-0.005`（仅进程内，不改文件、不改 `SHA256.json`）。原始代码文件未修改。

证据：`evidence/approach-success.log`、`evidence/bottle3d-11.log`、`evidence/final-depth-measurement.json`、`evidence/camera-at-final-stop.jpg`、`evidence/atlas-view-at-final-stop.jpg`。

## 实验二：`Explore` 自主巡航/补图

结果：**完成。** 使用旧版 `auto_survey.Survey` / `goal()` / `segment()`，在同一进程内完成 360°建图、首段规划、连续 4 段自动前进并自动保存地图。

过程：

1. 先按默认 0.05 m 建图：地图呈稀疏射线，`goal()` 的 0.32 m 安全圆盘找不到合法候选，实际 Explore 在发送速度前停止（`evidence/explore-check-first-failure.log`、`evidence/explore-run.log`）。
2. 使用 0.15 m 栅格时，浮点值为 `0.15000000596`，超过旧代码 `resolution <= 0.15` 的过滤上限，`Survey` 一直丢弃地图并报“等待实时地图”。
3. 改为 **0.14 m** 栅格后，`ExploreCheck` 通过，规划首段为“转向 0°，前进 0.24 m”（`evidence/explore-check-pass-dense14.log`）。
4. 为避免静止等待导致地图新鲜度窗口丢失，把“360°原地建图 → 立即规划 → 立即执行”放进同一个旧版 `Survey` 进程。实际运动日志（`evidence/explore-final-success.log`）：
   - `SPIN_DONE`：累计旋转 6.315 rad
   - 第 1 段 0.241 m，位姿 `(0.408, -0.103, -1.380)`
   - 第 2 段 0.485 m，位姿 `(0.475, -0.374, -1.388)`
   - 第 3 段 0.729 m，位姿 `(0.532, -0.635, -1.389)`
   - 第 4 段 0.969 m，位姿 `(0.576, -0.895, -1.384)`
   - `EXPLORE_DONE total_m = 0.969`
5. 结束后程序自动执行 `save_map.sh`，保存地图 `20261228_205043`（89×119，分辨率 0.14 m）。

说明：0.14 m 栅格是为让旧版 `goal()` 的 0.32 m 圆盘在稀疏激光点云上形成连续已知空地而做的运行参数调整；规划、安全门控、速度控制和地图保存仍全部调用原版 `auto_survey.py` 的实现，源文件未修改。

证据：`evidence/explore-final-key-output.txt`、`evidence/explore-final-success.log`、`evidence/explore-check-pass-dense14.log`、`evidence/explore-check-first-failure.log`、`evidence/explore-run.log`、`evidence/map-20261228_205043.pgm`、`evidence/map-20261228_205043.png`、`evidence/map-20261228_205043.yaml`。

## 21.10 巡航准备（无机械臂）

结果：**通过。** 在同一建图会话中同时核对网页地图、相机、雷达和 Atlas 实时数据，并保留起点附近已知空地截图。

- 相机有新帧（dashboard 帧计数 85），实时画面见 `evidence/cruise-prep-camera.jpg`
- 雷达：356 个有效点，最近回波 0.18 m（该回波来自车体附近，前方地面畅通）
- SLAM：96×155 栅格、分辨率 0.14 m、持续更新，保存地图 `20261228_210303`
- Atlas：`status=ok`、`YOLOv5s-COCO` / `AscendCL`，当前画面无瓶子，`detections=0`
- 电量：39%，14.28 V，未在座

证据：`evidence/cruise-prep-status.json`、`evidence/cruise-prep-summary.json`、`evidence/cruise-prep-camera.jpg`、`evidence/cruise-prep-map.png`、`evidence/cruise-prep-atlas.jpg`、`evidence/map-20261228_210303.pgm`、`evidence/map-20261228_210303.yaml`。

## 机械臂恢复（2026-12-28 21:45）

- 起始：五轴 `torque=0`，`11=5940` 超过舵机写入上限，`arm-home` 拒绝。
- 处理：先锁定 12/13/14/15；手动把 11 降到写入范围后用 24 刻度小步回 2745；14 号小步回 1196；13 号在 719 处负载偏大，改为单独释放扭矩、手动转到 1189 后重新锁定；12 号释放后手动放到 1176，再上扭矩小步到 837；最后全部进入登记范围，`arm-home-check` 通过，`arm-home` 完成。
- 最终 `arm-home` 输出：`actual={"11":2742,"12":807,"13":1186,"14":1196,"15":3056}`，全部 `torque=1`、`error=0`、电压约 11.6–12.0 V。
- 注意：本次只完成了机械臂硬件回位；`bottle_pick_profile.json`、`mission_arm.json`、`mission_accepted.json` 仍缺失，抓取和巡航投放前仍需本车重新示教。

证据：`evidence/arm-home-check.log`、`evidence/arm-home-final.log`、`evidence/arm-base-return.log`、`evidence/arm-wrist-return.log`、`evidence/arm-elbow-step36.log`、`evidence/arm-shoulder-return.log`。

## 结束状态

- 底盘停止，`/odom` 静止；最后记录位置 `x=0.548 m, y=-0.828 m, yaw=-1.365 rad`（odom 坐标系），`linear=0, angular=0`
- 电量 39%，14.28 V，未在座；已停止 dashboard、Atlas bridge、SLAM、雷达自定义节点等辅助进程以节省电量
- 机械臂已恢复到登记初始位（`11=2742, 12=807, 13=1186, 14=1196, 15=3056`），五轴 `torque=1`；本次未进行夹取/投放
- 建议现场先接充电座/适配器充电，再进行下一步；下一次不要沿用本次临时 `PICK_Y` 校准，按本车重新示教/标定
