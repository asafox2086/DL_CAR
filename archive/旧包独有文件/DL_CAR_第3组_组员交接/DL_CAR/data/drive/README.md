# 底盘运动与相机采样

[移动与识别演示](../../media/videos/drive-and-detect.mp4) 的前 15.2 秒依次播放四段底盘实录，后 11.6 秒接入[瓶身实时识别](../../media/videos/bottle-live.mp4)。四段底盘原片共 152 帧，每秒 10 帧。

| 片段起点 | 动作 | 原片 | 原始记录 | 位移 / cm | 航向变化 / ° |
|---|---|---|---|---:|---:|
| 0.0 s | 直行 | [33 帧](drive_1212_022321/drive.avi) | [314 条里程计](drive_1212_022321/drive.json) | 3.897 | +0.393 |
| 3.3 s | 直行 | [38 帧](drive_1212_022426/drive.avi) | [271 条里程计](drive_1212_022426/drive.json) | 6.278 | −0.217 |
| 7.1 s | 左转 | [42 帧](drive_1212_022524/drive.avi) | [318 条里程计](drive_1212_022524/drive.json) | 0.210 | +13.335 |
| 11.3 s | 直行 | [39 帧](drive_1212_022611/drive.avi) | [321 条里程计](drive_1212_022611/drive.json) | 3.603 | +0.465 |

## 里程计复核

四份 `drive.json` 共含 1,224 条里程计样本（`odom`）和 264 条控制记录（`commands`）。`frames` 按视频顺序保存每帧的纳秒时间戳。

`odom` 每行第 3、4 列为平面坐标（米），第 5 列为航向角（弧度）。取首末两行坐标的直线距离乘以 100 得到位移，航向角之差换算为度。四段结果均与[运动汇总](../robot/movement-summary.json)一致，末帧里程计的线速度和角速度均为零。

## 独立相机采样

两段视频各 60 帧，分辨率为 640 × 480，每秒 10 帧。时间戳按帧排列，单位为纳秒。

- [地面场景](ground_capture_1212/camera.avi) · [时间戳](ground_capture_1212/stamps.json) · [识别抽帧](../recognition/ground_capture_1212/)
- [空瓶场景](bottle_video_1212/camera.avi) · [时间戳](bottle_video_1212/stamps.json)
