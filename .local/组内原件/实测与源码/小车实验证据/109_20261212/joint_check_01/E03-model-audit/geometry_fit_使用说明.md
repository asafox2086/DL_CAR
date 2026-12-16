# 安装位姿拟合 · 离线草稿

1. 在机械臂固定安装座选取至少三个分散且不共线的同名基准点。以 `omx_world` 与 `base_link` 两个坐标系分别测量同一组点，单位统一为毫米。建议保留独立复测点。
2. 保存为 UTF-8 CSV，首行为 `arm_x_mm,arm_y_mm,arm_z_mm,base_x_mm,base_y_mm,base_z_mm`，每行依次填入同一点在两个坐标系中的 XYZ。
3. 在本目录运行 `python -B geometry_fit.py points.csv`，依赖 NumPy。程序使用无缩放刚体最小二乘拟合，向终端输出 `base_link_mm = R × arm_mm + xyz_mm` 的安装平移、旋转矩阵与 RPY 弧度值，旋转顺序为 Rz(yaw) Ry(pitch) Rx(roll)。
4. 对照逐点欧氏残差、均方根和最大残差复核对应关系。`worst_row_1based` 从第一行数据算起。结果供现场复核，实际误差由量具精度和独立复测决定。

合成数据回归命令为 `python -B geometry_fit_tests.py -v`。四组测试涵盖已知刚体变换、三点共面、点数不足、共线或重合、非有限值、尺度改变和镜像。
