# 5 号车连接与原车程序

5 号车的资产编号是 **23009403**。车端运行目录为 `~/tb4_start`。本组历史实验材料在 main 分支，5 号车的软件单独放在 [car5-original 分支](https://github.com/asafox2086/DL_CAR/tree/car5-original)。

**[下载原车程序 ZIP](https://github.com/asafox2086/DL_CAR/archive/refs/heads/car5-original.zip)**　[查看接手时的源码](https://github.com/asafox2086/DL_CAR/tree/85ecb474af8f2bce41f8fff51f6da727a85e215a/tb4_start)　[查看排版变更](https://github.com/asafox2086/DL_CAR/commit/99b0197ce26996d787c823b39aa3d371f23bba53)

## 用 Windows 连接

连接实验室内网，使用 Windows PowerShell 和 OpenSSH 客户端。在 main 分支根目录执行 `git pull --ff-only`，双击 [5号车.cmd](../5号车.cmd)。另一个入口 `Login.cmd` 仍指向原来实验使用的车。

| 选择 | 功能 | 操作说明 |
| --- | --- | --- |
| 1 | 登记本机公钥 | 新电脑按终端提示生成本机密钥，输入获授权的小车登录口令，看到 SSH_KEY_OK 即可 |
| 2 | 登录 5 号车 | 输入 `cd ~/tb4_start` 进入原车目录，输入 `exit` 退出 |
| 3 | 综合自检 | 调用原车 doctor 查看底盘、雷达、相机和舵机通信 |
| 4 | Atlas 检查 | 检查现有识别话题，推理服务和识别桥需已启动 |
| 5 | 只读比对 | 比对原工位的五轴位置、供电、相机背景和瓶身标签 |
| 6 | 获取参考图 | 保存至本机 `.car5/<小车IP>/`，命令行输出完整路径 |
| 7 | 巡航配置清单 | 检查配置文件是否存在，验收结果以现场核验为准 |
| 8 | 五轴状态 | 原车 arm-check 读取关节反馈并检查本车标定 |

5 号车为 `ubuntu@10.255.0.248`，SSH 端口 22。第 3 组 Atlas 为 `lab_c1g03@10.254.30.107`，SSH 端口 2222。若 SSH 密钥有口令，先在已启用 ssh-agent 的电脑上运行 `ssh-add "$env:USERPROFILE\.ssh\id_ed25519_tb4_start"`。每人使用自己的密钥。

如果需要定位网络问题，可在 PowerShell 中逐条执行以下命令。

```powershell
Test-NetConnection 10.255.0.248 -Port 22
.\5号车.ps1 -Module Info
.\5号车.ps1 -Module Login
.\5号车.ps1 -Module Ready
.\5号车.ps1 -Module ArmStatus
.\5号车.ps1 -Module MissionStatus
```

若系统限制脚本，可使用 `powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\5号车.ps1 -Module Info`。地址变化时从现场网管或车端 `ip -4 addr show wlan0` 核对实际 IP，后续命令加上 `-RobotAddress 实际地址`。车辆镜像可能共用主机公钥，登录入口同时核对无线网卡标识。

## 只取原车源码

单独克隆到新目录可以使已有报告和当前源码相互独立。只需登录已部署的 5 号车时，直接使用上面的入口。

```powershell
git clone --single-branch --branch car5-original https://github.com/asafox2086/DL_CAR.git DL_CAR_5
```

原车分支中的 [README](https://github.com/asafox2086/DL_CAR/blob/car5-original/README.md) 列出了 SSH 直连方法、校验命令及各功能源码。运行版本包含 51 份程序和页面、1 个原有依赖包。SHA256.json 可用于比对全部 52 个文件。

## 本车实验记录

- 车身登记、机械臂标定、原工位记录分别位于 `~/tb4_start/identity.json`、`~/tb4_start/arm_config.json`、`~/tb4_start/reports/`。恢复后原车 arm-check 已载入本车五轴标定。
- 12 月 21 日的定点抓取示范位于 `~/tb4_start/reports/demo_pick_20261221/`。参考图和原计划保留在车上。菜单第 5 项按原参考画面尺寸比较当前画面，仅作诊断。第 6 项可以取回原图。
- 自动靠近停车、定点示范、巡航抓放分别见 `bottle_approach.py`、`demo_pick.py` 和 `bottle_mission.py`。巡航还需核对地图、抓取路径、投放区和验收记录。
- 车上原始备份为 `~/tb4_group3_23009403/before.tar`。旧的 Windows 移植指南保存在[历史提交](https://github.com/asafox2086/DL_CAR/blob/e7fd801828392b934d96f8abf9928a70ad53f464/docs/car5.md)，仅供核对历史实验。
