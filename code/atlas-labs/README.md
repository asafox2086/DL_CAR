# Atlas 四项课程实验

[实验报告 PDF](../../atlas-labs/report.pdf) · [报告插图](../../atlas-labs/figures/) · [板端记录](records/board/) · [本地训练与评估记录](records/local/)

四项实验共用 [client.py](client.py)。这里把课程包中重复的客户端合并到同一目录，保留每次板端返回的 JSON、生成图和检测图。实验四的本地训练、模型转换和视频分析代码在 [yolo26_lab](yolo26_lab/)。

## 离线查看结果

在本目录运行 `python verify.py` 即可用标准库读取各项结果。脚本核对扩散输出的 SHA-256、检测输入与标注的对应关系、训练集和验证集的划分、两轮对照实验的初始条件以及车流事件数。

| 报告章节 | 输入和方法 | 结果与原始文件 |
| --- | --- | --- |
| 一、CNN 分类 | [纸板](assets/cnn.png)、[玻璃](assets/cnn/glass.jpg) | [两次预测](records/board/cnn/)分别为 Cardboard 54.36%、Paper 34.04%。第二张图的 Glass 概率为 0.12%。 |
| 二、DDIM 扩散 | 固定种子 42，比较 32 步与 8 步。固定 32 步，比较种子 42 与 43。 | [三张生成图与采样记录](records/board/diffusion/)包含初始噪声摘要、时间步和各步耗时。 |
| 三、Transformer | [三条金融文本](atlas_direct.py)分别描述营收上升、营收下降、召开董事会。 | [单句及批量预测](records/board/transformer/)中三句依次为 bullish 94.06%、bearish 96.73%、neutral 98.67%。 |
| 四、YOLO26n 检测 | [5 张 COCO 图像](assets/yolo26/)，对 192047 另做 3 次计时。 | [检测框与置信度](records/board/detection/)及[连续计时](records/board/detection/timing/)。按返回字段 `inference_ms` 计算，平均推理耗时为 375.183 ms。 |

板端检测使用课程部署的 `course.yolo26n`，版本 `relu-coco-20261125`，后端为 `onnxruntime-cpu`。下文的 ReLU 训练使用本组电脑，权重与导出文件的摘要见 [checkpoints.sha256](records/local/checkpoints.sha256)。车载实时识别属于小车实验，使用单独的服务。

## 在课程板上复跑

以下 PowerShell 命令从本目录开始。客户端依赖 Python 3.12、OpenSSH 和 PyZMQ。把 `ATLAS_BOARD` 设为课程分配的用户名与主机名，格式为 `用户名@主机别名`。非默认端口在个人 OpenSSH 配置中设置。登录信息由 SSH 在本机读取。

```powershell
python -m pip install -r requirements.txt
python client.py --help
python client.py --board $env:ATLAS_BOARD cnn 1
python client.py --board $env:ATLAS_BOARD cnn 2
python client.py --board $env:ATLAS_BOARD diffusion --all
python client.py --board $env:ATLAS_BOARD transformer --all
Get-ChildItem .\assets\yolo26\*.jpg | ForEach-Object {
    python client.py --board $env:ATLAS_BOARD detection --image $_.FullName
}
```

- [atlas_ssh.py](atlas_ssh.py) 为 CNN、目标检测分别转发板端 5560 和 5564 端口。[AIRemote 客户端](client_src/)负责收发数据。省略样例编号和图片时，客户端查询当前服务信息。检测样例 1、2 对应本组实测的 343466、192047。
- [atlas_direct.py](atlas_direct.py) 通过课程板的 `atlas-lab` 命令运行扩散和 Transformer 固定样例，并核对模型、版本与返回格式。各项模型和服务由课程镜像提供。
- 课堂账号的结果默认写入 `~/Atlas课程/<实验名>/results/`。普通账号通过 AIRemote 得到的结果写入当前目录的 `results/`。以终端打印的 `output` 为准。[fixtures](fixtures/) 是课程参考输出，[records/board](records/board/) 是本组采集结果。

## 直接使用本组模型

| 模型 | 用途 |
| --- | --- |
| [baseline/best.pt](models/baseline/best.pt) | SiLU 基线，复查原始结构的检测结果。 |
| [relu/best.pt](models/relu/best.pt) | SPPF 输出使用 ReLU 的训练检查点，供复查和导出。 |
| [relu/best.onnx](models/relu/best.onnx) | ReLU 版静态 ONNX，可直接在 CPU 推理。 |

在本目录运行 `python verify.py` 对照[公开文件的 SHA-256](models/SHA256SUMS)。公开版将训练时的本机路径改成相对路径，两份 PyTorch 检查点各有 712 份张量存储，逐份比对一致。ONNX 的计算图及其中 227 个初始张量与原始文件一致。每组训练的 `last.pt` 与 `best.pt` 摘要相同，因此各保留一份。原始训练摘要归档在 [records/local](records/local/checkpoints.sha256)。

安装下节的本地依赖与 Ultralytics 后，在本目录运行以下命令可直接对样例图推理。默认结果保存在 `runs/detect/`。使用 PyTorch 检查点前请核实来源与校验和。

```powershell
yolo detect predict model=models/relu/best.onnx source=assets/yolo26/000000192047.jpg imgsz=640 conf=0.25 device=cpu
```

三个模型均来自 Ultralytics YOLO26n，按 [AGPL-3.0](yolo26_lab/Ultralytics-AGPL-3.0.txt) 提供。下节给出对应源码版本、补丁、数据划分和构建命令。

## 复现实验四的本地部分

使用单独的 Python 3.12 环境。先在本目录准备数据与固定版本的 Ultralytics 源码。下载数据时，[prepare_data.py](yolo26_lab/prepare_data.py) 会校验 COCO128 压缩包和 32 张验证图片的摘要。已有课程数据包时，可在该命令后附加 `--archive 文件路径 --val-images 图片目录` 读取本地文件。

```powershell
python yolo26_lab/prepare_data.py --output data/yolo26-coco
git clone --branch v8.4.215 --depth 1 https://github.com/ultralytics/ultralytics.git yolo26_lab/ultralytics
Set-Location yolo26_lab/ultralytics
python -m pip install -r ../requirements-local.txt -e .
Invoke-WebRequest https://github.com/ultralytics/assets/releases/download/v8.4.0/yolo26n.pt -OutFile yolo26n.pt
$expected = (Get-Content ../SHA256SUMS -First 1).Split(' ')[0]
if ((Get-FileHash yolo26n.pt -Algorithm SHA256).Hash -ne $expected) { throw '初始权重校验失败' }
```

后续命令均在 `yolo26_lab/ultralytics` 运行。先跑原版 SiLU，再用[本组的单行补丁](yolo26_lab/sppf-relu.patch)将 SPPF 的输出卷积激活改为 ReLU。两版都从同一初始权重训练 2 轮，输入边长 320，批量 4，随机种子 42。导出使用静态 640 × 640 输入和 ONNX opset 17。

```powershell
python ../train_compare.py --variant baseline
python ../predict_compare.py --variant baseline
git apply --check ../sppf-relu.patch
git apply ../sppf-relu.patch
python ../train_compare.py --variant relu
python ../predict_compare.py --variant relu
python ../predict_compare.py --variant onnx
python ../low_light.py
python ../low_light.py --repair --gamma 0.45 --out runs/low-light/gamma045
python ../low_light.py --repair --gamma 0.60 --out runs/low-light/gamma060
python ../traffic_count.py
python ../traffic_count.py --gate 0.03 0.52 0.74 --out runs/traffic/moved
```

结果写入 `runs/`。对照本组记录时，可按下表核查。

| 环节 | 本组观察 | 对应数据 |
| --- | --- | --- |
| 训练 | SiLU 和 ReLU 的召回率分别为 33.78% 和 40.41%，mAP50 分别为 40.80% 和 43.85%。 | [训练配置、逐轮 CSV 与指标](records/local/yolo26-compare/) · [128 张训练图与 32 张验证图清单](records/local/split_manifest.json) |
| 导出 | 对同一组 32 张验证图比较 SiLU、ReLU 和 ReLU ONNX 的输出框。 | [逐图预测 JSON](records/local/inspection/) |
| 低照度 | 在 328 个标注目标中，原图命中 84 个，暗图命中 65 个。[Gamma 查表变换](yolo26_lab/low_light_task.py)取 0.45、0.60 时分别命中 50、63 个。 | [逐图匹配与汇总](records/local/low-light/) |
| 车流 | 用 YOLO26n 初始权重和 ByteTrack 跟踪同一段 200 帧视频。计数线从画面高度的 66% 下移至 74%，过线数由 1 变为 2。 | [原视频](yolo26_lab/video_samples/traffic.mp4) · [66% 录像与记录](records/local/traffic/default/) · [74% 录像与记录](records/local/traffic/moved/) |

## 来源

- 课程提供的 AIRemote 3.0.0 客户端见[来源说明](client_src/SOURCE.txt)和 [Apache 2.0 许可](client_src/LICENSE-AIRemote.txt)。
- Ultralytics [v8.4.215](https://github.com/ultralytics/ultralytics/tree/v8.4.215) 对应提交 `826874177e5f87f83114f36248c7102d9c10e6c5`。补丁和初始权重的许可见 [AGPL-3.0](yolo26_lab/Ultralytics-AGPL-3.0.txt)。
- [COCO 验证集标注与来源](yolo26_lab/coco_val32.json) · [检测样例出处](assets/yolo26/图片来源.md) · [车流视频来源与 CC0 许可](yolo26_lab/video_samples/traffic-source.md)
