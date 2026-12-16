# E03 · 联合模型静态碰撞核验

本目录是离线几何测试。输入为模型关节坐标，输出为几何表面的接触状态和最近间距。模型来源为上级目录的 `combined_checked_unverified.urdf`，坐标系为 `base_link`。实车运动授权需要独立的安装位姿、关节映射和现场障碍物核验。以下数值仅描述模型。

## 已运行的基准

取四个转动关节和夹爪平动关节的模型坐标为零，底盘关节也取零。读取 7 个机械臂链接和 7 个车体链接的碰撞几何，使用 FCL 进行 49 对静态查询。碰撞几何包括 7 个 STL、1 个 DAE 和 6 个基本几何体。每个网格的散列和三角面数保存在 `regression.json`。

| 对象 | 最接近的机械臂链接 | 模型表面间距 |
| --- | --- | ---: |
| 雷达 | omx_link2 | 6.00 mm |
| 车身 | omx_link1 | 28.80 mm |
| 相机 | omx_link2 | 29.31 mm |

另在模型坐标系放入两个 40 mm 立方体，共计 63 对查询。近盒与主夹指表面相交，远盒与最近夹指间距 939.30 mm。14 项回归测试覆盖原始模型、盒体接触与分离、已知 50 mm 间隙、旋转关节局部轴、两指联动、输入维度和数值边界。

## 复核方法

在本目录使用 Python 3.12 运行以下命令。依赖版本以 `regression.json` 为准。项目运行环境优先读取工作区 `tmp/collision_deps` 下的隔离依赖。

```powershell
python -m pip install -r requirements.txt
python check_scene.py neutral.json
python check_scene.py fixtures.json
python regression.py
```

`q` 包含 `omx_joint1` 至 `omx_joint4` 的弧度值和 `omx_gripper` 的单指平动量（米），副指遵循 URDF 的 mimic 关系。可选 `boxes` 接受名称、三维中心 `center_m`、三边长度 `size_m`、相对车体的滚转俯仰偏航 `rpy_rad`。机身坐标、障碍物位置与尺寸均用米。两个示例文件展示了输入形式。

`neutral_result.json` 和 `fixtures_result.json` 保留逐对结果。计算使用三角网格表面和基本几何体，距离零取作表面接触提示。适用范围为某一模型姿态下机械臂各链接相对于底盘各链接和所给盒体的静态查询。网格完全包覆、线缆、臂内自碰、真实安装偏置及连续轨迹需要额外核验。
