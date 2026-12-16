# 第 3 组 Atlas 自助推理指南 · 小车相机识别

本指南说明如何检查小车使用的 YOLO 服务、验证单图、使用车载相机识别，以及按授权维护板端模型。组员各自在本机依照[通用交接说明](../README.md)准备环境。每个 PowerShell 窗口都要读得到 `$env:TB4_ROBOT_IP`、`$env:TB4_ATLAS_IP` 和 `$env:TB4_ATLAS_USER`。需要学院教学网访问权限和对应设备的有效授权。

首次连接小车或 Atlas 的各个 SSH 端口时，对照课程管理员提供的 ED25519 主机指纹。指纹匹配后登记该主机。主机指纹发生变化时，先向管理员核对。各组员在自己的终端完成登录，认证信息只保存在授权环境。

## 1. 小车直接连接 Atlas

第 3 组实验使用车端直连。小车把 OAK 相机图像送到板卡，Atlas 返回类别、置信度和边界框。车端将结果发布到 `/atlas/yolo/detections`，再由本机深度和坐标变换得到可见瓶壁的位置。

先在已配置好的本机 `.local/turtlebot` 工具目录启动近距识别，保持本窗口运行。

~~~powershell
.\run_modules.ps1 -Module AtlasStart -RobotAddress $env:TB4_ROBOT_IP -AtlasAddress $env:TB4_ATLAS_IP -NearView
~~~

另开 PowerShell 窗口，进入同一工具目录后检查识别消息与三维定位。

~~~powershell
.\run_modules.ps1 -Module AtlasCheck -RobotAddress $env:TB4_ROBOT_IP
.\run_modules.ps1 -Module RgbdCheck -RobotAddress $env:TB4_ROBOT_IP
.\run_modules.ps1 -Module Bottle3D -RobotAddress $env:TB4_ROBOT_IP
~~~

普通全幅识别可以省略 `-NearView`。近距工位要保证相机已有配对深度，按需使用菜单 10 `RgbdNear`。`AtlasCheck` 检查检测消息和板端耗时，`Bottle3D` 另需稳定的瓶身深度。夹爪遮挡、瓶身透明或检测框混入背景时，检测结果和深度有效性可能不同。

[车端直连脚本](../../code/turtlebot/robot/atlas_group3.sh)先核对车辆与板端主机身份。板卡 SSH 22 端口提供模型管理及授权，2222 端口提供隧道。车端将推理接口转发到本机回环地址的 8765 端口，再由[相机桥接程序](../../code/turtlebot/robot/atlas_bridge.py)调用。公开副本使用示例设备身份，现场应使用通用交接配置生成的本机副本。直连时电脑只运行控制窗口，图像通路由小车与板卡建立。

## 2. 用单张照片定位服务问题

在一个单独的 PowerShell 窗口建立电脑到 Atlas 的本地隧道。命令会常驻前台。

~~~powershell
ssh -NT -p 2222 -o ExitOnForwardFailure=yes -L 127.0.0.1:18765:127.0.0.1:8765 "$($env:TB4_ATLAS_USER)@$env:TB4_ATLAS_IP"
~~~

在第二个窗口准备一张当前目录下的 `test.jpg`。按原课程服务限制，JPEG 大小至多 512,000 字节，总像素至多 200 万。可以选瓶身轮廓和标签清晰的图片。先查看当前模型与服务状态。

~~~powershell
ssh "$($env:TB4_ATLAS_USER)@$env:TB4_ATLAS_IP" "atlas-yolo status"
curl.exe --noproxy "*" -fsS --max-time 8 http://127.0.0.1:18765/health
~~~

模型状态应显示当前模型名和 `"ready": true`，健康检查预期返回 `"status": "ready"`。出厂模型名为 `factory`。若其他组员正在使用不同模型，先核对组内安排，避免中断现有推理。

在第二个窗口获取本次请求授权并发送图片。以下代码仅把授权值传给本地隧道中的请求，结束后清理本次变量。

~~~powershell
$atlasSessionValue = $null
try {
    $atlasSessionValue = ssh -T "$($env:TB4_ATLAS_USER)@$env:TB4_ATLAS_IP" "atlas-yolo token"
    if ($LASTEXITCODE -ne 0 -or $atlasSessionValue -isnot [string] -or [string]::IsNullOrWhiteSpace($atlasSessionValue)) {
        throw '无法获取本次推理授权'
    }
    $jpeg = Get-Item -LiteralPath .\test.jpg -ErrorAction Stop
    if ($jpeg.Length -gt 512000) { throw '图片超过 512000 字节' }
    Invoke-RestMethod -Method Post -Uri 'http://127.0.0.1:18765/detect' -ContentType 'image/jpeg' -InFile $jpeg.FullName -Headers @{Authorization = 'Bearer ' + $atlasSessionValue.Trim()} -TimeoutSec 15 -MaximumRedirection 0 -ErrorAction Stop | ConvertTo-Json -Depth 8
} finally {
    Remove-Variable atlasSessionValue -ErrorAction SilentlyContinue
}
~~~

返回结果中的 `backend` 为 `AscendCL`，`detections` 列出识别框。检查瓶子的 `label`、`confidence` 和 `bbox`。对照数据见[单图](../../data/recognition/photo-response.txt)、[实时 45 帧](../../data/recognition/live-45.json)和[抓放过程逐帧记录](../../data/trial/detections.jsonl)。单图检查完成后，在第一个窗口按 Ctrl+C 关闭电脑侧隧道。

## 3. 管理车载识别服务使用的模型

这部分供拥有板端维护权限的组员按需使用。切换模型或重启会影响本组所有使用者，先安排共享时段。现有 YOLO 服务可直接供第 1 节使用。

原课程接口接受与 YOLOv5s 脚本兼容、可在当前 CANN 环境加载的模型。输入为 FP16 `[1,3,640,640]`，输出为 FP16 `[1,25200,85]`。模型文件至多 128 MiB。标签文件为 UTF-8，每行一个类别，共 80 行，按模型类别索引排列。

示例模型名为 `demo`。名称由英文字母或数字开头，允许英文字母、数字、点、下划线和连字符，最长 48 个字符。`factory` 为出厂模型保留名称。进入含 `demo.om` 和 `labels.txt` 的本机目录后，连接上传入口。

~~~powershell
sftp -P 2222 "$($env:TB4_ATLAS_USER)@$env:TB4_ATLAS_IP"
~~~

在 `sftp>` 提示符后执行以下三行。

~~~text
put demo.om
put labels.txt demo.labels.txt
exit
~~~

两个文件上传完毕后，在 PowerShell 切换模型并查看当前状态。

~~~powershell
ssh "$($env:TB4_ATLAS_USER)@$env:TB4_ATLAS_IP" "atlas-yolo activate demo"
ssh "$($env:TB4_ATLAS_USER)@$env:TB4_ATLAS_IP" "atlas-yolo status"
~~~

看到 `"model": "demo"` 和 `"ready": true` 后，用第 2 节同一张图片复测。新模型加载失败时服务会尝试恢复上一版，用 `status` 核对当前模型。维护时按需选择对应的命令。

- 重启当前模型用 `ssh "$($env:TB4_ATLAS_USER)@$env:TB4_ATLAS_IP" "atlas-yolo restart"`。
- 切回出厂模型用 `ssh "$($env:TB4_ATLAS_USER)@$env:TB4_ATLAS_IP" "atlas-yolo activate factory"`。

## 4. 原版电脑中转方式

原指南曾使用电脑维持两条隧道。这里保留其接线关系供旧环境排障。第 1 节的车端直连已负责本机 8765 端口，两种方式不能同时占用同一车端端口。

旧方式要求电脑同时能 SSH 到小车和板卡，小车已部署相机桥接程序，并具备本机推理授权。第一个窗口保留第 2 节的 18765 隧道。第二个窗口建立车端回环端口到电脑的反向转发。

~~~powershell
ssh -NT -o ExitOnForwardFailure=yes -R 127.0.0.1:8765:127.0.0.1:18765 "ubuntu@$env:TB4_ROBOT_IP"
~~~

旧车端从 `~/.config/tb4-atlas/127.0.0.1.token` 读取本机授权，权限为 600。若授权缺失或失效，应使用本组正式的授权流程重新配置。仓库版本的 `atlas_bridge.py` 已接受回环地址，可以省去早期指南中的源码替换步骤。

在第三个 PowerShell 窗口检查车端访问并保持相机桥接程序运行。

~~~powershell
ssh "ubuntu@$env:TB4_ROBOT_IP" 'curl -fsS --max-time 8 http://127.0.0.1:8765/health'
ssh -t "ubuntu@$env:TB4_ROBOT_IP" 'bash ~/tb4_start/run.sh atlas-start 127.0.0.1'
~~~

另一个窗口运行 `ssh "ubuntu@$env:TB4_ROBOT_IP" 'bash ~/tb4_start/run.sh atlas-check'`。若报告 `remote port forwarding failed`，先检查是否已有桥接服务占用车端端口，并由管理员核对 SSH 转发设置。反馈故障时附上已隐去地址和身份的失败命令、报错阶段、模型名与就绪状态，切勿附上推理授权值或登录凭据。
