# 专项实验与离线复核

本目录保留第 3 组在 12 月 12 日和 15 日使用的采集脚本、地图规划、瓶身定位回放、夹持判据及几何仿真。报告中识别帧数、耗时、阈值和抓放录像的统计见 [report/verify.py](../../report/verify.py)。车端公用模块见 [turtlebot/robot](../turtlebot/robot/)。

| 入口 | 用途 | 配套数据 |
| --- | --- | --- |
| [capture](capture/) | 查看现场的采样方法、置信度对照和试验条件 | [识别记录](../../data/recognition/) · [机械臂读数](../../data/robot/) |
| [offline](offline/) | 从历史地图和传感器记录复算路径、瓶身匹配和接触判断 | [地图](../../data/maps/) · [回放结果](../../data/robot/E06-replay-result.json) |
| [simulation](simulation/) | 检查模型、拟合关系与仿真姿态 | [输入快照](simulation/inputs/) · [夹爪](../../data/robot/simulation.json) · [归位](../../data/robot/home_simulation.json) · [中转](../../data/robot/transit_comparison.json) |

## 在电脑上复核

下列命令从本目录运行。使用 Python 3.12，保留仓库的目录结构和 Python 默认断言。离线程序只读取文件，结果输出到终端或各自的 `results/`。只回放识别与夹持判据时，使用 Python 标准库即可。

```sh
python offline/E06-replay.py
python ../../report/verify.py
```

[E06-replay.py](offline/E06-replay.py) 从本仓库的 `rgbd_check.py` 和 `bottle_pick.py` 中提取时间配对、抓取范围、同一目标和接触判断函数。输入包括同步帧时间戳、两处瓶身的测量值及一次同位置复测。6 组时间配对用例覆盖 60 ms 边界。18 组模拟反馈覆盖两个夹爪方向下的稳定接触、空合、瞬态电流、滑移等情况。实测配对时差为 66,705 ns，同位置两次测量的横向差为 8.469 mm，高度差为 13.04 mm。

地图和几何复核需要 NumPy、Pillow 和 python-fcl。建议在独立环境中安装[本次复算所用版本](requirements.txt)。

```sh
python -m pip install -r requirements.txt
python offline/E04-plan.py
python offline/E06-map-review.py live_grid_06
python offline/E06-map-review.py live_grid_06_second
python offline/E06-map-review.py live_grid_1215a
```

- [E04-plan.py](offline/E04-plan.py) 读取 [PGM 和 YAML](../../data/maps/20261212_144254/)，从最大连通区选取测试起点并逐段校验路径。共 320 个可达网格，规划路径分为 3 段，总长 0.40 m。这是离线规划长度。
- [E06-map-review.py](offline/E06-map-review.py) 复查三组共 15 帧地图样本。每组包含位姿与栅格元数据 `samples.json`，以及按帧编号的 `grid*.npz`。程序逐帧核对底盘周围的未知格和占用格，计算最近可用中心的距离。

## 两次夹爪点动的近照对照

12 月 15 日，15 号舵机依次到达 [4007](offline/jaw/jaw_4007.jpg) 和 [3983](offline/jaw/jaw_3983.jpg) 刻度。对两块防滑垫的纹理分别做 SIFT 特征匹配，使用 RANSAC 估计两次拍摄之间的平面变换，再比较三个参考点处的相对位移。以 3669 像素宽为基准，匹配比率取 0.80 时，两侧各有 1048 和 554 个内点，三个参考点的水平相对位移绝对值为 20.70、20.47、20.47 像素。手持相机视角和海绵形变会影响结果，实际开度需要独立标尺。

在本目录用安装了 NumPy 和 OpenCV 的 Python 运行下面的[图像对照程序](offline/jaw/compare.py)。[拟合记录](offline/jaw/fit.json)包括三种比率的结果，[照片索引](offline/jaw/photo_index.json)记录时间和摘要。不同 OpenCV 版本的特征数量可能略有变化。

~~~sh
python offline/jaw/compare.py
~~~

## 机械臂几何与路径仿真

从本目录进入 `simulation` 后运行。回归程序会生成示例场景供静态查询使用。

```sh
cd simulation
python -m unittest geometry_fit_tests geometry_tests test_joint_fit test_capture
python regression.py
python check_scene.py results/fixtures.json
python geometry_audit.py
python home_audit.py
python height_review.py
python elbow_sweep_30.py
python home_simulation.py
python pick_simulation.py
python grip_sweep.py
python transit_comparison.py
```

本次复算通过了 32 项单元测试与 14 项几何回归检查。模型来自 [组合 URDF](simulation/combined_checked_unverified.urdf) 和 [8 个碰撞网格](simulation/meshes/)。几何试算采用名义安装位置与关节零位，结果用于比较候选姿态。实车轨迹需依据对应车辆的标定、示教记录和当前工位核验。

| 脚本 | 输入及输出 |
| --- | --- |
| `geometry_audit.py`、`home_audit.py` | 核对模型关节、碰撞几何、舵机记录、原始双向测试和当前位置差值 |
| `height_review.py`、`elbow_sweep_30.py` | 由关节读数、相机内参、彩色图和深度图比较指尖高度与模型投影，30° 为模型中的扫描范围 |
| `home_simulation.py` | 对照参考姿态和归位预览，在 3 种夹爪滑移设置下抽样检查 |
| `pick_simulation.py`、`grip_sweep.py`、`transit_comparison.py` | 以实测瓶身表面点、夹爪反馈和假设的瓶身半径，分别比较俯仰可达范围、进爪间隙和中转路径 |
| `geometry_fit.py` | 读取按 [CSV 模板](simulation/mount_points_template.csv) 填写的成对三维点，至少 3 个非共线点，以毫米计算刚体配准及残差 |
| `joint_fit.py` | 运行 `python joint_fit.py inputs/trace.json` 输出关节测量模板。每轴填写标定样本和独立验证样本后，将文件名作为第二个参数。11–14 轴用度，15 号用毫米 |

碰撞网格保留原始许可说明，见 [OpenManipulator](simulation/LICENSE_open_manipulator.txt) 和 [iRobot Create](simulation/copyright_irobot_create_description.txt)。模型中的可视化资源引用沿用 ROS 包路径，离线检查只读取随仓库提供的碰撞几何。

## 现场采集脚本索引

`capture/` 记录采集时的车端环境。脚本依赖 Linux、ROS 2、[车端模块](../turtlebot/robot/)及对应消息包。视觉部分还使用 OpenCV、TF 和 Atlas 推理桥，机械臂读数使用 DYNAMIXEL SDK。多个脚本在载入时直接访问 ROS、串口或本机推理接口，复核历史结果请使用上面的离线入口。

| 实验 | 采集脚本及内容 |
| --- | --- |
| 底盘与整机状态 | `E02-odom.py` 对照里程计和速度指令，`independent_read.py` 汇总电池、离座、雷达、视频、识别话题与舵机通信 |
| 机械臂复核 | `E03-power-*` 采样供电，`E03-home-*`、`E03-live-ranges.py`、`E03-nearby-*` 对照关节姿态，`E03-station-diagnostic.py` 记录底盘状态时效 |
| 模型与夹爪 | `model_readonly.py` 核对模型描述，`jaw_limits_read.py`、`jaw_reference_read.py` 读取限位和参考姿态。[单次关节与夹爪试验源码](capture/joint_history.md) 绑定当时工位和姿态，按历史记录保存 |
| 近距三维定位 | `E05-sample.py`、`E05-measure-table.py` 保存检测、帧配对与深度点。 `E05-record-live.py` 按源时间戳匹配检测框和原图，输出视频和帧表，展示样式采用黑白细框 |
| 置信度与跨场景对照 | `live_yolo.py` 与 `live_yolo_2.py` 分别按两组阈值统计单瓶帧和连续定位结果。 `cross_scene.py` 对 5 组图像取同一 384 × 384 像素区域，保存原图摘要及检测框 |
| 静止工位和地图 | `E06-static-bottle.py`、`static01.py` 复测车前瓶身。 `E06-map-first.py`、`E06-map-second.py`、`map_check.py` 分别对应上面的 3 组栅格 |

采集目录沿用当时车端工作目录下的 `reports/`、标定文件和互斥锁。公开版本将设备标识替换为示例，按公开参考数据重新计算配置摘要。整机诊断从 `EXPECTED_ROS_DOMAIN_ID` 读取预期域编号。跨场景脚本从 `CAPTURE_ROOT` 指定的目录取图，默认使用 `reports/`，并从 `ATLAS_TOKEN_FILE` 指定的本机文件读取授权值。
