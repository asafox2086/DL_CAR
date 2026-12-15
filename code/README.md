# 从实验结果查源码

[机器人报告](../report/report.pdf)按手册编排，[Atlas 板端报告](../atlas-labs/report.pdf)按四项课程实验编排。下表给出每项结果对应的程序入口。机器人识别使用 YOLOv5s-COCO 和 AscendCL，课程目标检测使用 YOLO26n。

| 看哪一项 | 从哪里读代码 | 记录与复核 |
| --- | --- | --- |
| 部署与自检，机器人第 2 页 | [Windows 入口](turtlebot/run_modules.ps1) · [车端分发](turtlebot/robot/run.sh) · [ROS 2 检查](turtlebot/robot/health.py) · [网页服务](turtlebot/robot/dashboard.py) | [部署环境和话题](../data/robot/) |
| 底盘、地图与补图规划，第 3 页 | [键控](turtlebot/robot/keyboard.py) · [SLAM](turtlebot/robot/slam_session.py) · [存图](turtlebot/robot/save_map.py) · [探索规划](turtlebot/robot/auto_survey.py) | [底盘原片和里程计](../data/drive/) · [八份地图](../data/maps/) · [栅格复核](experiments/offline/) |
| 五轴标定、点动与角度，第 4、14 页 | [舵机控制](turtlebot/robot/arm_control.py) · [连续键控](turtlebot/arm_wide_keys.py) · [采样](turtlebot/robot/arm_route_capture.py) · [角度复核](turtlebot/arm_angle_review.py) | [25 段轨迹](turtlebot/arm_observations/) · [两张近照与 SIFT](experiments/offline/jaw/) |
| 识别与定位，第 5–7 页 | [板端服务代码](turtlebot/Atlas/) · [推理桥](turtlebot/robot/atlas_bridge.py) · [帧配对](turtlebot/robot/rgbd_check.py) · [三维定位](turtlebot/robot/bottle_localize.py) | [单图、实时识别和深度数据](../data/recognition/) |
| 六步示教与抓放，第 7–8 页 | [示教键控](turtlebot/station_keys.py) · [工位记录](turtlebot/robot/station_teach.py) · [抓放和回撤逻辑](turtlebot/robot/bottle_pick.py) | [示教过程](turtlebot/fixtures/teaching/) · [抓取反馈](../data/robot/lift.txt) · [现场录像](../media/videos/grasp-side.mp4) |
| 识别对照和抓放全程，第 8–10 页 | [采集与对照](experiments/capture/) · [试夹录像采集](turtlebot/robot/atlas_trial_record.py) · [复现四段标注视频](media/) | [逐帧记录](../data/trial/) · [录像](../media/videos/) |
| 几何建模、路径比较与夹持回放，第 11 页 | [URDF、碰撞网格与仿真](experiments/simulation/) · [夹持判据回放](experiments/offline/E06-replay.py) | [复算方法](experiments/) · [原始结果](../data/robot/) |
| Atlas 四项课程实验 | [共用客户端](atlas-labs/client.py) · [训练、导出、低照度和车流实验](atlas-labs/yolo26_lab/) | [板端输出与训练日志](atlas-labs/records/) · [模型](atlas-labs/models/) · [复现说明](atlas-labs/) |
| 报告图表 | [绘图](../report/plot.py) · [数据核验](../report/verify.py) | [机器人 LaTeX](../report/report.tex) · [Atlas LaTeX](../atlas-labs/Atlas板端实验报告.tex) |

## 在电脑上复核

在仓库根目录用 Python 3.12 运行下列命令。第一条用标准库核对两个报告的数据、车端文件摘要、轨迹、模型和照片，并回放夹持判据。第二条使用模拟设备运行车端单元测试。

~~~sh
python code/verify.py
python -m unittest discover -s code/turtlebot -p "test_*.py"
~~~

[视觉测试与示教回放](turtlebot/)、[仿真与地图复算](experiments/)和[录像重建](media/)分别列出附加依赖和命令。各项测试以归档样本为输入。

## 源码范围

仓库保留课程工具包和本组采集、调试、分析使用的代码。手册中的自动靠近、巡航区、任务路径和投放也有配套模块，可从 [bottle_approach.py](turtlebot/robot/bottle_approach.py)、[patrol_region.py](turtlebot/robot/patrol_region.py)、[mission_plan.py](turtlebot/robot/mission_plan.py) 和 [bottle_mission.py](turtlebot/robot/bottle_mission.py) 阅读。实测范围以报告、时间戳和原始反馈为准。第 21 章第 1 节对应两次探索规划和保存的地图，底盘位移来自四段键控记录。第 17 章分别列出标定附近的回位测试和跨姿态归位仿真，第 18 章对应网页依赖自检。

公开副本使用示例地址与设备标识。基础镜像、ROS 2 环境和课程板上的服务由实验室提供。个人密钥、令牌和设备授权留在各自的实验环境中。
