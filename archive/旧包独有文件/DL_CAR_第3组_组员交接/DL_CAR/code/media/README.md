# 实验录像离线复现

## Atlas 标注视频

[export_atlas.py](export_atlas.py) 读取已归档的相机原图、瓶框和板端耗时，按照源时间戳重建两段标注录像。程序只访问本地文件，适合在电脑上复核识别过程。

在仓库根目录运行以下命令。使用 Python 3.10 或更新版本，选择一个新目录保存输出。

```sh
python -m pip install "Pillow>=10.1" imageio-ffmpeg
python code/media/export_atlas.py ../dl-car-replay
```

| 记录 | 原始输入 | 导出视频 |
|---|---|---|
| 抓放全程 | [376 张原图、逐帧 CSV 和检测 JSONL](../../data/trial/) | [atlas-trial.mp4](../../media/videos/atlas-trial.mp4)，960 帧，96.0 秒 |
| 桌面实时识别 | [45 张原图](../../data/recognition/live-rgb/)和[检测结果](../../data/recognition/live-45.json) | [bottle-live.mp4](../../media/videos/bottle-live.mp4)，116 帧，11.6 秒 |

源图宽 640、高 480 像素。每个检测框沿用日志中的原图坐标，白色细线配深灰描边。下方增加 56 像素高的白色信息栏，显示模型、时间、源帧序号、推理耗时和往返耗时。导出以 10 fps 编码，相邻源图之间按时间间隔重复显示，最后一张保留 0.3 秒。复核识别次数请按源图序号统计。

导出前检查记录数量、抓放图像路径及时间戳。目录已有同名视频时，程序会提示另选目录。Windows 优先选用 Arial 和 Consolas，其他环境可使用 DejaVu 或 Pillow 自带字体。不同字体和编码器版本会影响文件摘要。

## 肘关节实测回放

[export_elbow.py](export_elbow.py) 使用与上文相同的依赖。默认使用 Windows 微软雅黑字体。其他环境可通过 `--font` 和 `--bold` 传入支持中文的常规和粗体字体文件路径。

```sh
python code/media/export_elbow.py ../dl-car-replay
```

- [三段肘部点动](../../media/videos/elbow.mp4)按[片段时间表](elbow-frames.json)匹配[点动采样 CSV](../../data/robot/E03-elbow-samples.csv)与 155 张车载原图。每秒输出 12 帧，画面左侧为原图，右侧为夹爪边缘局部放大，曲线为编码器位置。共 203 帧实测画面，片尾附 6 秒汇总。
- [连续键控回放](../../media/videos/elbow-trace.mp4)读取[五轴实测记录](../turtlebot/arm_observations/arm_trace_20261212T090700729827Z.json)中的 253 个肘部采样点。上方展示操作前后两张实车静帧，下方按采样时间回放相对起点的偏转角，每秒输出 20 帧。另有[角度表](../../data/robot/elbow-continuous.tsv)用于复核。

两段肘部录像共用[源图目录](elbow-rgb/)，只保留出现在回放中的 157 张不同图片。复用同一张图片时，时间表只保存一份。视频编码使用 imageio-ffmpeg 自带的 FFmpeg。归档版本的复核环境为 Windows、Python 3.12、Pillow 13.0.0 和 imageio-ffmpeg 0.8.2。
