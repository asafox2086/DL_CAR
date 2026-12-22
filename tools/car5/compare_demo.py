"""Read-only check of the existing car 5 demonstration. Run from ~/tb4_start."""
import hashlib
import json
from pathlib import Path
import time

DEMO = Path.home() / "tb4_group3_23009403/previous_install/reports/demo_pick_20261221"
PLAN_HASH = "fcb85bea4c6e855df4c1ec0c63464f3aa607bd6e15df838b34f2b6dde966e88e"
REF_HASH = "a3505e2f870f23d72c6102932783d48df134113600f06f0a23adce6f5ecd6913"
AXES = (11, 12, 13, 14, 15)


def load_demo(directory):
    raw = (directory / "plan.json").read_bytes()
    dry = json.loads((directory / "dry_run.json").read_bytes())
    ref = (directory / "reference.jpg").read_bytes()
    if (hashlib.sha256(raw).hexdigest() != PLAN_HASH or dry.get("plan_sha256") != PLAN_HASH
            or dry.get("mode") != "air-dry" or hashlib.sha256(ref).hexdigest() != REF_HASH):
        raise ValueError("车端原计划、参考图或空载记录与归档不一致")
    return json.loads(raw), ref


def compare(hover, positions, volts):
    if not (len(hover) == len(positions) == len(volts) == len(AXES)):
        raise ValueError("需要五个关节的数据")
    for number, start, actual, voltage in zip(AXES, hover, positions, volts):
        if abs(actual - start) > 12:
            yield f"{number} 号偏离原高位 {actual-start:+d} 刻度（原程序容差 ±12）"
        if not 10.8 <= voltage <= 13.5:
            yield f"{number} 号供电 {voltage:.1f} V 超出 10.8～13.5 V"


def read_arm(plan):
    from arm_keyboard import Arm
    serial = plan["binding"]["serial"]
    port = Path("/dev/serial/by-id") / serial
    if not port.is_char_device():
        raise RuntimeError("原记录的机械臂串口未连接")
    arm = Arm(port)
    try:
        modes = {str(i): arm.drive_modes[i] for i in AXES}
        offsets = {str(i): arm.read(i, 20, 4) for i in AXES}
        if plan["binding"] != dict(serial=port.name, modes=modes, offsets=offsets):
            raise ValueError("串口、驱动模式或零点偏移与原记录不符")
        print("【本车旧记录】串口、五轴驱动模式及偏移一致，空载记录关联的计划摘要一致。")
        pos = [arm.read(i, 132, 4) for i in AXES]
        pos = [p if p < 2**31 else p-2**32 for p in pos]
        volts = [arm.read(i, 144, 2) / 10 for i in AXES]
        print(f"【11～15 号】原高位 {plan['hover']}，实测 {pos}，电压 {volts} V")
        problems = list(compare(plan["hover"], pos, volts))
        for i in AXES:
            if arm.read(i, 70, 1):
                problems.append(f"{i} 号报告硬件错误")
        return problems
    finally:
        arm.port.closePort()


def scene(image, ref):
    import cv2
    if image.shape[0] != image.shape[1] or ref.shape != (250, 250, 3):
        raise ValueError("图像比例或参考图尺寸不符")
    frame = cv2.resize(image, (250, 250), interpolation=cv2.INTER_AREA)
    bg = cv2.matchTemplate(frame[15:142, 8:126], ref[15:142, 8:126], cv2.TM_CCOEFF_NORMED)
    score = cv2.matchTemplate(frame[189:249, 157:229], ref[198:235, 167:215], cv2.TM_CCOEFF_NORMED)
    _, label, _, (x, y) = cv2.minMaxLoc(score)
    x, y = x + 157, y + 189
    print(f"【参考图比对】背景 {bg[0,0]:.3f}，标签 {label:.3f}，标签左上角 ({x}, {y})")
    return bg[0, 0] >= .92 and label >= .70 and 160 <= x <= 174 and 192 <= y <= 204


def camera_check(reference):
    import cv2
    import numpy as np
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    ref = cv2.imdecode(np.frombuffer(reference, np.uint8), cv2.IMREAD_COLOR)
    if ref is None:
        raise ValueError("参考图读取失败")
    rclpy.init()
    node = rclpy.create_node("car5_demo_comparison")
    results = []
    last = 0

    def receive(msg):
        nonlocal last
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        age = node.get_clock().now().nanoseconds - stamp
        if stamp <= last or not -400_000_000 < age < 1_500_000_000:
            return
        last = stamp
        if msg.encoding not in ("rgb8", "bgr8"):
            raise ValueError("不支持的相机编码")
        pixels = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        image = pixels[:, :msg.width*3].reshape(msg.height, msg.width, 3)
        if not results:
            print(f"【画面】实时 {msg.width}×{msg.height}，换算到 250×250 仅供比较")
        results.append(scene(image if msg.encoding == "bgr8" else image[:, :, ::-1], ref))

    try:
        node.create_subscription(Image, "/oakd/rgb/preview/image_raw", receive, qos_profile_sensor_data)
        deadline = time.monotonic()+8
        while len(results) < 3 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.2)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    if len(results) != 3:
        raise RuntimeError("实时图像不足三帧，请检查 RgbdCheck")
    return all(results)


def main():
    plan, ref = load_demo(DEMO)
    problems = read_arm(plan)
    if not camera_check(ref):
        problems.append("三帧背景或瓶身标签与原固定工位不匹配")
    for problem in problems:
        print("【差异】" + problem)
    print("【只读】结果仅用于比较固定工位。实际抓放须由现场人员另行验收。")
    return 2 if problems else 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (ValueError, RuntimeError, KeyError, OSError, ImportError) as exc:
        print("【比对停止】", exc)
        raise SystemExit(2)
