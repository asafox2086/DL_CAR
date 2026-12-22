# 第 3 组小车交接指南

> **当前使用 5 号车**　请先看[专用连接指南](car5.md)，双击根目录的 `5号车.cmd`。以下 Login.cmd、旧配置与六步示教对应原车。

[原始资料与旧版报告](../archive/README.md) · [4,098 项交接清单](../archive/资料清单.csv) · [历史文件还原工具](../tools/restore_materials.py)

**先选入口。** 看结果用[14 页报告](../report/report.pdf)、[六关进度](progress.md)和[视频与实测记录](../README.md)。现场操作从下方第 1 节开始。每位组员在自己的电脑上接入同一台车，沿用车上的配置和六步示教。

[修订任务书与手册](course/) · [随车说明](kit/) · [车端及控制程序](../code/turtlebot/) · [交班记录](session.md)

## 1　从解压到第一次登录

**旧车的快速入口**　仓库已包含 `.local/team.json`、`.local/turtlebot` 和 `.local/组内原件`。连接实验室网络，克隆到本机可写目录后在仓库根目录双击 [Login.cmd](../Login.cmd)，按提示输入小车课堂口令和验证信息。这个入口只用 Windows PowerShell 和系统 OpenSSH 客户端。口令位置见下方“密码登录小车”。

使用实验模块时，再准备 Python 3.9 及以上（建议 3.12）。在包含 `tools`、`code`、`report` 的 **DL_CAR 根目录**打开 PowerShell。每个窗口都从这个位置执行命令。建议选较短的目录名，避免旧版解压程序截断路径。

~~~powershell
Get-Command python.exe,ssh.exe,scp.exe,ssh-keygen.exe
python --version
python -m pip install cryptography Pillow imageio-ffmpeg numpy
~~~

| 手上的资料 | 接入方法 |
|---|---|
| 旧车交接目录，已含 `.local/team.json`、`.local/turtlebot`、`.local/组内原件` | 直接双击 `Login.cmd` 登录。运行实验模块前用 `python tools/prepare_team.py --check` 核对工具。 |
| 公开镜像或只拿到 ZIP 的旧副本 | 从 GitHub Release 的 `DL_CAR_group3_unlock.key` 取得解锁文件，保存在 **DL_CAR 文件夹外**。下例按它与 DL_CAR 文件夹同级编写。 |
| 只复核结果 | 直接运行 `python code/verify.py`。报告、照片、录像、测量数据及代码均能独立查阅。 |

**公开镜像或只拿到 ZIP 的旧副本运行一次。** 如解锁文件放在别处，把命令最后一项换成其完整路径。

~~~powershell
python tools/open_team.py "..\DL_CAR_组内解锁.key"
~~~

[还原工具](../tools/open_team.py)验证加密文件，把本车地址、无线网卡、串口、账号和两台设备的主机公钥写到 `.local/team.json`，还原组内原件并生成 `.local/turtlebot`。需要原始试验分卷时在命令末尾加 `--records`，包括原声手机录像、四批 AtlasTrial 和中间调试记录。重复执行会比对已有文件，遇到冲突会保留现有版本。

**密码登录小车。** 先接入实验室网络。小车默认登录资料在 `.local/组内原件/新车从零完整操作手册 (2).docx`，在 Word 中搜索 `ubuntu` 和“默认密码”。板卡账号与课堂口令说明在同目录的 `第3组Atlas自助推理指南.md`。口令有过变更时以课程管理员当前发放值为准。

~~~powershell
.\tools\team.ps1 -Action Login
~~~

首次连接会将交接包中的小车 ED25519 主机公钥登记到当前账户的 `known_hosts`。已有登记冲突时会停止。按 SSH 提示输入口令和验证信息，输入密码时终端不回显。登录后可运行下面的只读命令，最后一行回到 Windows。

~~~bash
hostname
cat /sys/class/net/wlan0/address
ls /dev/serial/by-id
ls -l ~/tb4_start/run.sh
exit
~~~

如果 Windows 阻止脚本，审核来源后可以只对当前命令使用 `powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\tools\team.ps1 -Action Login`。后续命令可以同样带上该前缀。单独启动的 PowerShell 环境变量只在该进程生效。

## 2　为自己的电脑开通模块

`Login` 适合进入车端终端。键控、视频取回和自动检查需要能连续发起多次 SSH 连接。每台新电脑执行一次 **Enroll**，随后执行两项检查。

~~~powershell
.\tools\team.ps1 -Action Enroll
.\tools\team.ps1 -Action Check
.\tools\team.ps1 -Module Group3Check
~~~

1. `Enroll` 复用或创建 `$env:USERPROFILE\.ssh\id_ed25519_tb4_start`。新建时提示设置的是本机密钥口令。首次登记时在 SSH 提示里输入小车登录口令。脚本核对车辆网卡和工具目录，向车端登记本机**公钥**，成功显示 `SSH_KEY_OK`。其他成员可依次完成自己的登记。
2. 如果设置了密钥口令，在本机启用 OpenSSH Authentication Agent 服务后，先执行 `ssh-add "$env:USERPROFILE\.ssh\id_ed25519_tb4_start"`，再执行 `Check`。若账号策略要求每次交互验证，请联系设备管理员为本机公钥开通允许的模块访问方式。
3. `Check` 检查免交互连接、车辆身份、`~/tb4_start`、ROS 环境及部署文件。`identity.json` 和 `arm_config.json` 用于车辆与五轴标定。`bottle_pick_draft.json` 和 `bottle_pick_profile.json` 对应示教草稿与验收路径。`atlas_trial_ready.sh` 和 `atlas_trial_record.py` 用于录像。对照 `MISSING` 项排查。
4. `Group3Check` 检查停靠、电量、里程计、五轴、图像、雷达、地图、示教及脚本版本。底盘电量与机械臂供电分开看。读数一旦提示过期，以恢复后的新采样为准。

日常运行 `.\tools\team.ps1` 会显示本组设备与目录，载入 `$env:TB4_ROBOT_IP`、`$env:TB4_ATLAS_IP` 和 `$env:TB4_ATLAS_USER`。使用 `-Module` 时入口会自动载入配置。旧版随车说明中直接调用 `run_modules.ps1` 的示例在 `.local/turtlebot` 里执行。

## 3　启动识别，核对工位

**窗口 A** 逐条执行，看到近距图像与深度配对后再开识别桥。`RgbdNear` 会切换相机模式。若相机已经处于近距状态，可从 `RgbdCheck` 开始。

~~~powershell
.\tools\team.ps1 -Module RgbdNear
.\tools\team.ps1 -Module RgbdCheck
.\tools\team.ps1 -Module AtlasStart -NearView
~~~

保留窗口 A。[车端直连程序](../code/turtlebot/robot/atlas_group3.sh)按需通过板卡 SSH 22 获取推理令牌，令牌存在车端用户目录，权限为 600。SSH 2222 将接口转发至车端 `127.0.0.1:8765`。看到板端认证提示时使用课堂板卡口令。相机图像通过车端直接送到 Atlas，板端 YOLOv5s 返回检测框，车端用配准深度和 TF 求坐标。服务和模型排查见[识别指南](kit/第3组Atlas自助推理指南.md)。

**窗口 B** 依次查看实时检测、瓶身三维点与关节状态。

~~~powershell
.\tools\team.ps1 -Module AtlasCheck
.\tools\team.ps1 -Module Bottle3D
.\tools\team.ps1 -Module ArmCheck
~~~

观察 `bottle`、时间戳、`valid_points` 和 `spread_mm`。`base_link` 下 x 向前，y 向左，z 向上，单位米。测量点落在可见瓶壁上。第 6 关停车示教要求前向 27.5–32.5 cm、横向偏差绝对值至多 7.5 cm，实际复现还要符合本车标定与三帧稳定条件。[12 月 15 日示教点](../data/robot/teaching.json)在车前 32.09 cm、左侧 3.08 cm、高 11.09 cm。

## 4　复现定点抓取、放回和回撤

使用同一工位、同类轻质空瓶和已验收的开爪高位。底盘离座停稳，退出其他运动控制窗口。现场人员能连续观察两指、瓶底和整段路径后，在窗口 B 运行下列入口。底盘行驶类实验只在地面开展。

~~~powershell
.\tools\team.ps1 -Module BottleGuide
~~~

按提示输入大写 `GO`，进入 `抓取示教>`。逐项执行。以下每一行都以当前观测为准。

| 当前情况 | 操作 | 核对内容 |
|---|---|---|
| 刚接手 | `state`、`progress`、`locate` | 五轴状态、空爪开度、已记录步数、现场瓶位 |
| 车载系统重启过 | 在确认空爪处于原高位后输入 `recheck` | 原标定与草稿匹配，复核原路径。机械臂独立断电还要重新核对夹爪圈数 |
| 原路径复现 | `preview`，然后 `check` | 对照六步路径，核对高位、瓶位、三维定位和现场间隙 |
| 监督试夹 | `trial` | 观察空爪下探，按下表逐个响应现场提示 |
| 结束后 | `state`，然后 `q` | 记录末态，等录像导出完成 |

| 现场观察结果 | 对应提示 | 下一段动作 |
|---|---|---|
| 瓶身在两指之间，手已移开 | `CLAMP` | 合爪和抬升 |
| 瓶底离开承载面，夹持稳定 | `LIFTED` | 记录抬升验收 |
| 原放置点和原路净空，瓶子仍夹稳 | `PLACE` | 持瓶下探 |
| 瓶底落稳，承载面独立承重，手已移开 | `SUPPORTED` | 复测瓶位并松爪 |
| 瓶子独立站稳，两指已分离，原路净空 | `CLEAR` | 空爪回到示教高位 |

每个词只在对应提示出现后输入，避免连贴。放回阶段回车或超时会保持。完整抓放选 `BottleGuide` 的 `trial`。`BottlePickCheck` 用于单独复核验收配置，`BottlePick` 的结束位置是持瓶高位。空爪示教高位与五轴初始位分别由抓取记录和原位标定定义。

**更换瓶型、工位或重新示教**时，先备份车端草稿和验收文件。`jaw-open` 会重建草稿，`jaw-closed` 记录空爪闭位。恢复开位后选 `hover`，巡航工位选 `mission-hover`。每个单轴短步经观察后输入 `step`，用 `preview` 核对逆序并逐步回到开爪高位，最后用 `check` 和 `trial` 验收。细节见[本组实验接续](kit/第3组_实验接续.md)。

上一轮开位 5213、闭位 6297。14 号腕部由 1651 经 1676、1702、1728、1753、1779 到 1812。数字供比对历史日志，控制目标由车端本次有效的验收文件确定。

## 5　从固定工位接到地面联合任务

| 目的 | 入口与材料 |
|---|---|
| 查看网页和建图 | `-Module Web` 启动车载网页，默认端口 8090。`Slam` 启动建图，另一个窗口用 `ExploreCheck` 读首段规划。`SaveMap` 保存，`DownloadMap` 下载至桌面“小车/地图存档” |
| 键盘驾驶 | 地面、收臂固定、离座且无线缆牵连后，在同一窗口先运行 `.\tools\team.ps1`，再用 `python .\.local\turtlebot\键盘控制.py --host $env:TB4_ROBOT_IP --arm-stowed`。先查[连续键控说明](kit/连续键控修正说明.txt) |
| 自动补图及靠近 | 按手册 21.1、21.5 布置地面试验。`Explore` 和 `BottleApproach` 会驱动底盘，分别保留地图与停车记录 |
| 巡航投放 | 按[巡航说明](kit/巡航抓取投放_先读.txt)完成 `MissionZones`、`MissionTeach` 和 `MissionCheck`，首次监督验收用 `MissionTrial -RecordVideo`，通过本车验收后再用 `MissionRun -RecordVideo` |
| 保存结果 | `MissionReport` 下载最近任务报告，`MissionExport` 取回实际录像和时间戳。每次按[交班表](session.md)登记最终位置和材料目录 |

表内模块名统一接在 `.\tools\team.ps1 -Module` 后。用 `.\tools\team.ps1 -Module Menu` 可查看 38 项菜单。地图中的投放区、巡航区与现场地图对应。更换地图后先按第 21 章重新核对区域。

## 6　中断时按现象处理

| 现象 | 处理方式 |
|---|---|
| SSH 超时或退出码 255 | 从 `.\tools\team.ps1` 核对地址和网络。检查 `Test-NetConnection $env:TB4_ROBOT_IP -Port 22`，连通后再用 `Login`。若主机公钥变化，请管理员核实新指纹与车辆 |
| `Permission denied` | 区分小车 ubuntu 登录、板卡课堂登录和个人密钥口令。优先试 `Login`，再检查 `Enroll`、`ssh-add -l` 以及课程账号授权 |
| 相机有图，等待 Atlas | 看窗口 A 是否仍在运行。核对板端授权和服务，再运行 `AtlasCheck`。同一时刻只保留一套桥接 |
| 三帧深度不稳定或混杂 | 只保留单个目标，检查标签朝向、反光、遮挡及相机配对。定点抓取中断时先判明是否仍持瓶，保留现场原位 |
| 读数过期、在座或静止核对失败 | 查看 `Group3Check`、里程计、底盘停靠和其他控制窗口。退出码是外层结果，保留上方第一条具体原因 |
| 松爪中断 | 仅在程序明确打印“已保存松爪中断”时使用 `.\.local\turtlebot\ResumeOpen.ps1` 只读复核。要求同次启动、一小时内、匹配记录和脚本摘要。在现场核清支撑、夹持及路径且复核通过后，按脚本提示使用 `-Operator` 单次接续 |
| 已松爪或位置变化 | 保留供电，核对现时关节、瓶底和两指间隙。按现场指导选择回撤或重新示教。`history` 的其他一次性脚本绑定旧工位 |
| 本地摘要不符 | 保留录像后将 `.local/turtlebot` 改名留档，再运行 `python tools/prepare_team.py` 生成新工具，核对车端版本 |

## 7　材料位置与维护边界

- `.local/turtlebot/AtlasTrial/<场次>/` 含 `Atlas.mp4`、`frames.csv`、`detections.jsonl`、`complete.json` 和 `rgb/`。`seq` 对应源帧，`source_ns` 对应拍摄时刻。巡航导出见 `mission_evidence`，车端报告见 `~/tb4_start/reports/`。
- 既有小车交接使用 `Login`、`Enroll` 和 `Check` 即可。重新部署属于设备维护。先备份车端 `identity.json`、`arm_config.json`、示教、场景、任务区域、地图和报告。检查 `prepare.sh` 的开机归位安装逻辑与服务状态，避免启动时改变机械臂行为。`fixtures`、`随车配置留档` 和历史脚本用于对照。
- 既有板卡使用课堂 YOLO 服务。`PrepareAtlas.ps1`、`DeployAtlas.ps1` 属于其他安装环境，详见[原包说明](kit/)。单次工位工具 `WristTeach.ps1`、`station_keys.py` 的条件取决于旧版本和姿态，日常接手统一走 `BottleGuide`。
- 更新项目时保留个人录像，成员私钥存放在当前 Windows 账户目录。设备授权资料由获授权的组员单独管理。
