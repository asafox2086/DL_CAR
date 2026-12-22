# 5 号车原车程序

这里保存 5 号车交接时已有的车端程序。源码位于 [tb4_start](tb4_start/)，车端运行位置为 `~/tb4_start`。本分支独立维护，原作者信息以各文件原有署名为准。引用实验结果时请区分原车历史记录和本组实测。

- [接手时的原始源码](https://github.com/asafox2086/DL_CAR/tree/85ecb474af8f2bce41f8fff51f6da727a85e215a/tb4_start)包含 51 份程序、脚本和页面，以及 1 个原有软件源安装包。校验清单依据实存文件重新生成。
- 分支当前版本整理了 12 个 Python 文件和 2 个网页文件的排版。Python 语法树和指令比对、网页脚本与页面结构检查均通过。校验范围限于源码和静态检查。
- 车身身份、标定、账户凭据、原工位照片及实验记录由车端单独保存。恢复程序时保留 `identity.json`、`arm_config.json`、`passive_wrist_arm_calibration.json`、`maps/` 和 `reports/`。

## 取得这一版

```powershell
git clone --single-branch --branch car5-original https://github.com/asafox2086/DL_CAR.git DL_CAR_5
cd DL_CAR_5
```

## 连接 5 号车

接入实验室网络，在 PowerShell 里检查 SSH。若小车无线地址变化，使用现场登记的最新地址。

```powershell
Test-NetConnection 10.255.0.248 -Port 22
ssh -o HostKeyAlgorithms=ssh-ed25519 ubuntu@10.255.0.248
```

已在本机登记过公钥的组员可以直接指定自己的密钥。

```powershell
ssh -o IdentitiesOnly=yes -i "$env:USERPROFILE\.ssh\id_ed25519_tb4_start" ubuntu@10.255.0.248
```

小车 ED25519 主机指纹为 `SHA256:wa7G4Smu8CUMorApXqBux+7kCy9PLUh29+DDVCFVGIc`。多台小车可能共用系统镜像，登录后还需核对 `cat /sys/class/net/wlan0/address` 输出为 `e4:5f:01:ce:fc:f7`。遇到身份不符请停止操作，核对登记信息。

## 在车端检查

进入 SSH 会话后，以下命令可以逐条执行。5 号车已部署，日常使用从自检开始。`prepare.sh` 用于维护安装，会更改依赖，有标定文件时还会安装开机归位服务。

```bash
cd ~/tb4_start
bash run.sh doctor --seconds 8
bash run.sh arm-check
bash run.sh arm-home-status
bash run.sh rgbd-check
bash run.sh atlas-check
```

`arm-check` 读取五轴反馈并加载车端标定。`atlas-check` 需要现场已有识别服务和识别桥。连接问题请先核对课堂板卡和车端环境。

## 找代码

| 用途 | 入口 |
| --- | --- |
| 模块调度与诊断 | [run.sh](tb4_start/run.sh)、[health.py](tb4_start/health.py) |
| 机械臂初始位与归位规划 | [arm_control.py](tb4_start/arm_control.py)、[arm_home_planner.py](tb4_start/arm_home_planner.py)、[arm_home_scene.py](tb4_start/arm_home_scene.py) |
| 车端网页与机械臂网页 | [base_web.py](tb4_start/base_web.py)、[arm_web.py](tb4_start/arm_web.py)、[dashboard.py](tb4_start/dashboard.py) |
| Atlas 推理与三维定位 | [atlas_bridge.py](tb4_start/atlas_bridge.py)、[bottle_localize.py](tb4_start/bottle_localize.py)、[bottle_localize_color.py](tb4_start/bottle_localize_color.py) |
| 定点示范与视觉抓取 | [demo_pick.py](tb4_start/demo_pick.py)、[auto_grasp.py](tb4_start/auto_grasp.py)、[bottle_pick.py](tb4_start/bottle_pick.py) |
| 靠近瓶子、停车、抓取与投放 | [bottle_approach.py](tb4_start/bottle_approach.py)、[bottle_mission.py](tb4_start/bottle_mission.py)、[mission_arm.py](tb4_start/mission_arm.py) |
| 地图、巡航、路线规划 | [slam_session.py](tb4_start/slam_session.py)、[patrol_frontier.py](tb4_start/patrol_frontier.py)、[mission_plan.py](tb4_start/mission_plan.py) |

原车 12 月 21 日的定点示范位于 `~/tb4_start/reports/demo_pick_20261221/`。原计划与空载结果分别是 `plan.json`、`dry_run.json`。定点示范依赖原工位参考画面，巡航任务另读本车地图、机械臂路径及任务区域配置。

## 复核源码完整性

在车端或分支的 `tb4_start` 目录下，用以下命令核对 [SHA256.json](tb4_start/SHA256.json) 中的 52 个文件。

```bash
python3 - <<'PY'
from pathlib import Path
from hashlib import sha256
import json
manifest = json.loads(Path("SHA256.json").read_bytes())
bad = [name for name, expected in manifest.items()
       if not Path(name).is_file() or sha256(Path(name).read_bytes()).hexdigest() != expected]
if bad:
    raise SystemExit(bad)
print(f"Verified {len(manifest)} files")
PY
```
