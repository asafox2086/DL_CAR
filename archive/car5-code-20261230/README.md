# 5 号车车端代码快照（2026-12-30 16:41 本地时间）

来源：`ubuntu@10.255.0.248:~/tb4_start`
打包文件：`.work/car5-code-20261230.tar.gz`
SHA256：`0f11221fa5bcc29c44f18fc41165086a172de23e54e20cfc01808d7a44220171`

## 当前关键配置

- `bottle_pick_profile.json`
  - target.x = 0.42894025070167546（已回退到原始标定）
  - target.y = -0.00296871753594094（已回退到原始标定）
  - target.z = 0.06901564536611438
  - jaw_open = 3096, jaw_closed = 2446
- `mission_arm.json`
  - poses: 侧面高位 [2745,757,2300,1191,3096] → 抓取高位 [4083,760,2300,1193,3096]
  - pick_sha 已按回退后的 profile 重新计算
- 运行：当前没有 MissionTrial 进程。

## 代码中仍保留的非目标修改

- 视觉连续两帧确认
- 相机/Atlas/雷达 raw 订阅与显式反序列化
- ROI 扩大回退（仅当前 bbox 内）
- 深度配对 200ms 门限
- 目标跳变门控（连续 3 次一致可重新锁定）
- 前进单步上限 20cm；较大容差
- 机械臂侧面/抓取高位 2300；夹后抬升到 3000（回程会回到 2300 的旧逻辑仍需注意）
- 保留所有 hazard/电压/电流/限位保护

## 目录内容

- `tb4/`：当前车端 Python 包
- `run.sh`, `save_map.sh`, `install_arm_home.sh`, `tb4-arm-home.service`
- `arm_config.json`, `bottle_pick_profile.json`, `mission_arm.json`, `mission_zones.json`, `bottle_pick_draft.json`, `passive_wrist_arm_calibration.json`, `identity.json`, `SHA256.json`
- `reports/`：快照时的日志与报告 JSON
