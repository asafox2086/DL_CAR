# 第 3 组 Atlas 自助推理指南

本指南使用第 3 组的开发板 `10.254.30.107` 和课堂账号 `lab_c1g03`。先用出厂模型跑通一张图，再试自己的模型。电脑应能访问学院教学网，在 Windows PowerShell 中操作，登录时使用原课堂口令。接小车相机时，按第 4 节用电脑中转。

第一次登录时，先核对终端显示的 ED25519 主机指纹。以下指纹同时适用于 `22` 和 `2222` 端口。核对一致后输入 `yes`。

```text
SHA256:kmt4/buw4JnH1ptd2boN/pdjf2026I0C5sVGjf/mUHc
```

## 1. 先跑一张图

打开第一个 PowerShell 窗口，建立推理隧道并保持窗口打开。命令运行后停在前台是正常的。

```powershell
ssh -N -p 2222 -o ExitOnForwardFailure=yes -L 127.0.0.1:18765:127.0.0.1:8765 lab_c1g03@10.254.30.107
```

打开第二个 PowerShell 窗口，把一张 JPEG 图片保存为当前目录下的 `test.jpg`。图片不超过 512,000 字节，总像素不超过 200 万。想看出厂模型的识别效果，可以选一张有清晰瓶子的图。

```powershell
ssh lab_c1g03@10.254.30.107 "atlas-yolo status"
curl.exe -fsS http://127.0.0.1:18765/health
```

第一个命令会显示当前模型名和 `"ready": true`。首次验收可用 `factory`。如果状态显示组员已切换到其他模型，先在组内确认是否需要切回出厂模型。第二个命令应返回 `"status": "ready"`。

在第二个窗口获取推理令牌并发送图片。令牌保存在当前窗口的变量里，反馈问题时请保管好令牌和登录口令。

```powershell
$token = ssh lab_c1g03@10.254.30.107 "atlas-yolo token"
if ($LASTEXITCODE -ne 0 -or -not $token) { throw "获取推理令牌失败，请检查课堂账号登录" }
$token = $token.Trim()
curl.exe -fsS --max-time 15 -H "Authorization: Bearer $token" -H "Content-Type: image/jpeg" --data-binary "@test.jpg" http://127.0.0.1:18765/detect
```

返回含有 `"backend": "AscendCL"` 和 `"detections"` 的 JSON，就跑通了板端推理。图片中有识别目标时，再检查检测框的 `label`、`confidence` 和 `bbox` 是否符合预期。

## 2. 上传并切换自己的模型

模型要能在本板的 CANN 环境中加载，并与原 YOLOv5s 推理脚本的接口兼容。输入为 FP16 `[1,3,640,640]`，输出为 FP16 `[1,25200,85]`。模型文件最大为 128 MiB，标签文件使用 UTF-8，每行一个类别，共 80 行，顺序与模型的类别索引一致。

下面以 `demo` 为模型名。模型名以英文字母或数字开头，可以包含英文字母、数字、点、下划线和连字符，最多 48 个字符。名称 `factory` 用于出厂模型。

在第二个窗口进入本地模型文件所在目录，确认其中有 `demo.om` 和 `labels.txt`，然后连接上传入口。

```powershell
sftp -P 2222 lab_c1g03@10.254.30.107
```

看到 `sftp>` 提示符后，依次输入以下三行。上传时将本地的 `labels.txt` 保存为板上的 `demo.labels.txt`。

```text
put demo.om
put labels.txt demo.labels.txt
exit
```

两个文件传完后，回到 PowerShell 执行切换。切换会重启本组推理服务，同组同学正在使用时先打个招呼。

```powershell
ssh lab_c1g03@10.254.30.107 "atlas-yolo activate demo"
ssh lab_c1g03@10.254.30.107 "atlas-yolo status"
```

看到 `"model": "demo"` 和 `"ready": true` 后，用第 1 节的图片请求再跑一次。新模型加载失败时，服务会尝试恢复上一版，用 `status` 确认当前模型和就绪状态。

## 3. 重启、切回出厂模型和反馈

重启当前模型，或者切回出厂模型时，按需执行对应的一行。

```powershell
ssh lab_c1g03@10.254.30.107 "atlas-yolo restart"
ssh lab_c1g03@10.254.30.107 "atlas-yolo activate factory"
```

验证结束后，在第一个窗口按 `Ctrl+C` 关闭隧道即可。

如果某一步失败，请反馈卡住的命令、终端完整报错，以及 `atlas-yolo status` 的输出。能正常跑完的话，发一下切换后的模型名和一条推理结果，便于确认上传、切换和推理都已跑通。

## 4. 通过电脑接小车相机

电脑需要同时能 SSH 到 Atlas 和小车，小车上需要已部署上手包的车端工具。查看小车本机的 `ip -br -4 addr`，确认无线网卡的实际 IPv4。下文的 `$robot` 填这个小车地址，`10.254.30.107` 是 Atlas 的地址。

**保留两条隧道。** 第一个 PowerShell 窗口保持第 1 节的 Atlas 隧道。第二个窗口连接小车，把小车本机的 `8765` 转发到电脑上的 `18765`。两个窗口都保持打开。

```powershell
$robot = '填写小车实际无线 IPv4'
ssh -NT -o ExitOnForwardFailure=yes -R 127.0.0.1:8765:127.0.0.1:18765 "ubuntu@$robot"
```

**给车端写入令牌。** 在第三个 PowerShell 窗口同样设置 `$robot`，把令牌直接传到小车供相机桥接程序读取。

```powershell
$robot = '填写小车实际无线 IPv4'
$token = ssh lab_c1g03@10.254.30.107 "atlas-yolo token"
if ($LASTEXITCODE -ne 0 -or -not $token) { throw "获取推理令牌失败" }
$token.Trim() | ssh "ubuntu@$robot" 'umask 077; mkdir -p ~/.config/tb4-atlas && cat > ~/.config/tb4-atlas/127.0.0.1.token && chmod 600 ~/.config/tb4-atlas/127.0.0.1.token'
if ($LASTEXITCODE -ne 0) { throw "写入车端推理令牌失败" }
ssh "ubuntu@$robot"
```

**在小车上启动相机桥接。** 原版桥接脚本只接受局域网 IPv4。第一次使用隧道时，在刚登录的车端终端执行以下命令，让它也接受 `127.0.0.1`。修改前会保存原文件。

```bash
python3 - <<'PY'
from pathlib import Path
path = Path.home() / "tb4_start" / "atlas_bridge.py"
original = "    if not any(ip in ipaddress.IPv4Network(net)"
updated = '    if str(ip) != "127.0.0.1" and not any(ip in ipaddress.IPv4Network(net)'
source = path.read_text(encoding="utf-8")
if updated not in source:
    if source.count(original) != 1:
        raise SystemExit("车端桥接脚本版本不同，请把这个报错发给助教。")
    changed = source.replace(original, updated, 1)
    compile(changed, str(path), "exec")
    backup = path.with_name(path.name + ".before-loopback")
    if not backup.exists():
        backup.write_bytes(path.read_bytes())
    path.write_text(changed, encoding="utf-8")
PY
curl -fsS http://127.0.0.1:8765/health
```

看到 `"status": "ready"` 后，在同一车端终端运行下面的命令并保持窗口打开。

```bash
bash ~/tb4_start/run.sh atlas-start 127.0.0.1
```

再开一个 PowerShell 窗口，连接同一辆车并检查是否收到相机识别结果。

```powershell
$robot = '填写小车实际无线 IPv4'
ssh "ubuntu@$robot" 'bash ~/tb4_start/run.sh atlas-check'
```

如果车端 `/health` 失败，先看前两个隧道窗口是否还在运行。如果反向隧道提示 `remote port forwarding failed`，把完整报错发给助教，便于确认车端端口占用和 SSH 转发设置。
