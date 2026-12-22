# 5 号车连接与实验接续

车身资产编号 **23009403**，由第 3 组使用。最近一次实车核对为 2026 年 12 月 22 日。原车的历史报告和六步抓放视频见[仓库首页](../README.md)。本页专门记录 5 号车。

## 在新电脑上连接

连接能访问实验室内网的网络。Windows 需要 OpenSSH 客户端和 Python 3.10 以上版本。第一次在 PowerShell 执行以下命令，已有仓库的同学在根目录执行 `git pull --ff-only` 即可。

```powershell
git clone https://github.com/asafox2086/DL_CAR.git
cd DL_CAR
.\5号车.cmd
```

1. 双击根目录的 [5号车.cmd](../5号车.cmd)，核对屏幕显示的地址和车身编号。根目录的 `Login.cmd` 仍然指向旧车。
2. 新电脑先选 **1 登记本机公钥**。按提示创建本机 SSH 密钥，在终端中输入老师分配的小车登录口令。看到 `SSH_KEY_OK` 表示已登记。已有授权的电脑可以直接选 **2 登录**。输入 `exit` 回到 Windows。
3. 重新打开入口，选 **3 综合自检** 看雷达、相机、底盘和五轴反馈。选 **4** 检查 Atlas 推理。选 **8** 才进入原有的实验模块菜单，两个菜单的编号各自独立。

| 连接对象 | 本次配置 | 验证方法 |
| --- | --- | --- |
| 5 号车 | `ubuntu@10.255.0.248`，SSH 端口 22 | `Test-NetConnection 10.255.0.248 -Port 22` |
| 第 3 组 Atlas | `lab_c1g03@10.254.30.107`，SSH 端口 2222 | `Test-NetConnection 10.254.30.107 -Port 2222` |
| 本机工具 | `.car5/<小车IP>/turtlebot/` | `Info` 核对 72 份文件及主机指纹 |
| 车端运行目录 | `~/tb4_start` | 登录后执行 `cd ~/tb4_start` |

首次登记需要已获授权的课堂账号。每台电脑自行生成密钥。给密钥设置了口令时，可在已启用 ssh-agent 的电脑运行 `ssh-add "$env:USERPROFILE\.ssh\id_ed25519_tb4_start"`。需要在本机导出录像时运行 `py -3 -m pip install pillow imageio-ffmpeg`。

[设备登记表](../tools/car5/profile.json)只提供连接参数和主机公钥。两台车的系统镜像共用了 SSH 主机公钥，入口会额外核对无线网卡标识。如果地址变化，请先从车端的 `ip -4 addr show wlan0` 或实验室登记表取得新地址，后续每次调用加上 `-RobotAddress 实际地址`。新地址会生成独立配置。主机身份冲突时先核对车辆和登记表。

## 从 PowerShell 运行

以下命令在仓库根目录按需逐条执行。若系统限制脚本，可使用 `powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\5号车.ps1 -Module Info`，将最后一项替换为对应模块名。

```powershell
.\5号车.ps1 -Module Info
.\5号车.ps1 -Module Enroll
.\5号车.ps1 -Module Login
.\5号车.ps1 -Module Ready
.\5号车.ps1 -Module ArmStatus
.\5号车.ps1 -Module RgbdCheck
.\5号车.ps1 -Module AtlasCheck
.\5号车.ps1 -Module Bottle3D
```

`Ready` 先读实时图像，缺少数据且本次后台识别会话已结束时才尝试初始化近距 RGB-D。各项检查独立输出。退出码 2 代表至少一项需要处理。只想看五轴电压、温度及位置可用 `ArmStatus`。

**开关 Atlas**　`AtlasCheck` 读取车端识别话题。重启后可在单独窗口运行 `.\5号车.ps1 -Module AtlasStart -NearView`，按提示输入第 3 组 Atlas 口令并保持窗口打开。相机图像通过 SSH 隧道送至组内板卡。前台运行时按 Ctrl+C 退出。本次配置的后台会话为 `g03_5_atlas`，可用 `.\5号车.ps1 -Module AtlasStop` 结束。后台会话已存在时，启动命令会先检查识别结果。

**验收数据**　无线自检一次采集到 70 条雷达消息，末帧有效回波 478 个。相机采集 73 帧，RGB 为 480×480，深度为 1280×720。Atlas 连续收到 10 帧 YOLOv5s-COCO 推理结果，推理耗时中位数为 23.1 毫秒。当时末帧瓶子列表为空。验证瓶身位置请用 `Bottle3D` 查看稳定三帧的结果。

## 复用 5 号车自己的定点示教

原程序和记录在车端 `~/tb4_group3_23009403/previous_install`，备份为同级的 `before.tar`。原目录内 `reports/demo_pick_20261221/` 下的 `air_dry.log`、`live.log` 和 `place.log` 分别记录了 12 月 21 日的空载、抓瓶及放瓶通过结果。这是本车原有的固定工位示范，和第 3 组在旧车上的六步示教分开保存。

```powershell
.\5号车.ps1 -Module DemoReference
.\5号车.ps1 -Module CompareDemo
.\5号车.ps1 -Module MissionStatus
```

- **DemoReference** 将原工位照片取回本机，核对文件摘要后输出 JPG 路径。原图中红标签瓶位于画面右下方。可用它核对瓶型、背景、相机视角和摆位。
- **CompareDemo** 读取旧计划、空载报告和参考图，核对计划摘要、串口、驱动模式、零点偏移、原高位、电压和三帧画面。旧程序只接受 250×250 画面。比对工具将方形预览缩放到原尺寸供诊断。图像相似度只能辅助恢复布置，无法证明相机内参、三维位置或路径净空。此命令只读，结果为 0 也仅代表比较项符合要求。
- **MissionStatus** 列出当前运行目录的五个巡航配置文件是否存在。完整验收以 MissionCheck 和现场试验为准。

| 关节 | 11 底座 | 12 肩 | 13 肘 | 14 腕 | 15 爪 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 5 号车原示范高位 | 4084 | 797 | 1983 | 1203 | 3064 |
| 12 月 22 日只读样本 | 4072 | 687 | 1989 | 1204 | 3057 |
| 差值（刻度） | −12 | −110 | +6 | +1 | −7 |

五轴驱动模式与零点偏移匹配。原程序直接从高位进入的容差是每轴 ±12 刻度。肩关节偏差 110 刻度，采样电压为 10.3～10.5 V，程序要求 10.8～13.5 V。三帧标签相似度为 0.250～0.256，原匹配门槛为 0.70。表内刻度仅供比较。

机械臂使用独立电源。五轴保持时由现场老师稳固承托并按设备流程处理供电。恢复原工位后，先复测供电、空爪姿态与视野，再由现场人员核对空载路径。旧程序的定点示范与本组巡航系统采用不同格式，巡航程序读取本车验收的抓取配置。

## 自动靠近、抓取和投放

5 号车原目录及现行程序都包含以下功能。

| 目的 | 对应文件和入口 |
| --- | --- |
| 识别瓶子、自动靠近后停车 | [bottle_approach.py](../code/turtlebot/robot/bottle_approach.py) 的 BottleApproach |
| 停车后按本车示教抓取 | [bottle_pick.py](../code/turtlebot/robot/bottle_pick.py) 的 BottleGuide、BottlePick |
| 巡航找瓶、靠近、停车、伸臂、抓取、搬运和投放 | [bottle_mission.py](../code/turtlebot/robot/bottle_mission.py) 的 MissionTrial 和 MissionRun |
| 收拢和展开、夹持检查、松爪 | [mission_arm.py](../code/turtlebot/robot/mission_arm.py) |

原车另有 `auto_grasp.py`，使用 Atlas 识别框或红色标签辅助停车抓取。查询自动行驶流程请看 `bottle_mission.py` 的 `handle_bottle`，它把定位、靠近和抓放串在一起。

**巡航接续顺序**　先用 MissionStatus 看文件。12 月 22 日新旧目录中以下五项均待配置。执行涉及运动的步骤前，须在合适的地面工位由现场人员检查供电、底盘和机械臂活动范围。

1. `arm_config.json` 对应 5 号车本机初始位验收。ArmSetup 会使关节往返运动，位置模式各轴需留出双向至少 36 刻度。原示范底座 4084 靠近上界，首次标定请由现场老师另选起始姿态。
2. `bottle_pick_profile.json` 对应 BottleGuide 本车抓取验收。旧车六步路径可作动作参考，程序会检查设备身份、模式和偏移。
3. 建图后用完整菜单第 28 项 MissionZones 记录 `mission_zones.json`，第 29 项 MissionTeach 记录 `mission_arm.json`。
4. 第 30 项 MissionCheck 静态预检。第 31 项 MissionTrial 进行首次监督实车验收，成功后写入 `mission_accepted.json`。第 32 项 MissionRun 用于后续自动运行。

## 代码和复核

[专用源码](../tools/car5/robot/)覆盖 5 号车所需的差异文件，其他代码由[通用工具包](../code/turtlebot/)提供。入口按清单校验后生成当前地址专用的工具目录。录像也按地址保留。重新生成前请将原目录改名留档。离线检查可在仓库根目录执行以下命令。

```powershell
py -3 -B -m unittest discover -s tools/car5 -p "test_*.py"
```
