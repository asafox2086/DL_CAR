# 车端、控制端与示教实验

这份源码来自第 3 组 2026 年 12 月 15 日保存的工具包及调试目录。车端程序运行在 TurtleBot 4 的 ROS 2 Humble 环境，控制端包括 PowerShell、Windows 键盘采集程序和导出脚本。录像和反馈按采集时间归档。成员接手时先读[通用交接指南](../../docs/README.md)；本组私有仓库已包含 `.local` 配置和工具，无需再单独还原。

## 识别与抓放的数据流

1. [atlas_bridge.py](robot/atlas_bridge.py) 发送相机画面，发布 `/atlas/yolo/detections`。[atlas_check.py](robot/atlas_check.py) 统计检测帧数、标签、板端耗时和往返耗时。
2. [rgbd_check.py](robot/rgbd_check.py) 核对 RGB 与深度图的时间戳，[bottle_localize.py](robot/bottle_localize.py) 计算可见瓶壁在 `base_link` 下的三维位置。对照[直连识别](../../data/recognition/atlas-direct.txt)和[十帧识别与三帧定位](../../data/recognition/atlas-bottle-recheck.txt)可查看不同采样批次。
3. [station_keys.py](station_keys.py)、[station_teach.py](robot/station_teach.py) 与 [bottle_pick.py](robot/bottle_pick.py) 完成工位示教和抓取流程。12 月 15 日下午的[现场日志](arm_observations/station_teach.txt)包含试夹预检、松爪和手腕回撤。第 14 页列出对应时间。
4. [atlas_trial_ready.sh](robot/atlas_trial_ready.sh) 与 [atlas_trial_record.py](robot/atlas_trial_record.py) 属于车端录制程序。[atlas_trial_export.py](atlas_trial_export.py) 是现场导出工具。报告用的黑白标注视频可从 [media](../media/) 离线重建。

## 如何区分各轮记录

- [示教样本](fixtures/teaching/)保留多个时刻的草稿、夹持和松爪读数。用 [bottle_pick_profile.json](fixtures/teaching/bottle_pick_profile.json) 核对验收记录。其开位 5213、闭位 6297、三维目标和七个姿态与[报告用路径](../../data/robot/teaching.json)一致。早期草稿中的开闭位属于当时的参考。
- [arm_observations](arm_observations/) 内有 25 段关节原始轨迹、6 份角度摘要和 17 段底盘电池采样。文件名中以 Z 结尾的时刻为 UTC，示教日志采用北京时间。
- [history](history/) 保存特定时刻的放置复核、松爪和回撤程序、上沿测距版本及测试。历史程序依赖对应会话、校验值和现场姿态，只供阅读和模拟回放。归档的 [return_to_hover.py](return_to_hover.py) 也绑定当时的工位。
- [robot/SHA256.json](robot/SHA256.json) 校验公开版 47 份文件，包括 43 份原部署清单对应文件、两个工位与手腕采集模块及两个录像模块。第 2 页的 43 份校验和 138 项测试是当时的现场部署记录。本次复核使用 12 月 15 日留存的较新版本。录像记录帧时间与识别结果，源码版本按本地归档时间整理。

## 离线测试

进入 `code/turtlebot/` 后运行。以下命令用模拟输入和本地文件复核控制逻辑，测试环境为 Python 3.12。

~~~sh
python -m unittest discover -s . -p "test_*.py"
python -m pip install numpy opencv-python-headless
python -m unittest history.test_label_depth_current history.test_label_depth
python history/test_held_pose.py fixtures/teaching/bottle_pick_profile.json history/place_held_once.py .
python history/test_release_here.py fixtures/teaching/bottle_pick_profile.json history/release_here.py .
python history/test_resume_place.py fixtures/teaching/bottle_pick_profile.json history/resume_place.py .
~~~

第一条覆盖 204 项测试。两组深度测试共 28 项，分别加载车端和历史上沿测距代码，真实运行 OpenCV 与 NumPy 运算。后面三组用模拟总线回放持瓶和放置流程。Windows 上的 `test_preflight.ps1` 用模拟 SSH 和控制台检查预检退出码与询问顺序。几何测试另见[专项实验](../experiments/)。

## 设备配置

公开副本将地址、板端用户名、主机公钥、网卡地址、串口标识与上电会话号替换为示例，校验摘要按公开副本重算。示例文件和测量轨迹仅用于实验复核。现场部署需要对应车辆的私有配置、实测标定、当前工位的示教记录和课程提供的授权。实际控制脚本会访问硬件，离线复核请使用上面的测试命令。
