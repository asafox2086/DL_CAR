#!/usr/bin/env python3
"""Loopback-only operator panel for the supervised joint controller."""

import argparse
from datetime import datetime, timezone
import fcntl
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import secrets
import signal
import threading
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CompressedImage

from arm_control import Arm, KEYS, ROOT, Station, identity, manual_jog, port


class Operator:
    def __init__(self):
        self.lock = threading.Lock()
        self.issued = 0.0
        self.motors = {}
        self.camera = None
        self.ready = False
        self.enabled = False
        self.owner = None
        self.sequence = -1
        self.key = None
        self.last_press = 0.0
        self.notice = "等待本车状态"
        self.recorded = 0

    @property
    def closed(self):
        with self.lock:
            return not self.enabled

    def read(self):
        with self.lock:
            if self.enabled and time.monotonic() - self.last_press <= 0.22:
                return self.key
            return None

    def disable(self, notice):
        with self.lock:
            self.enabled = False
            self.key = None
            self.notice = notice

    def publish(self, motors, ready=True):
        with self.lock:
            self.motors = motors
            self.ready = ready
            self.issued = time.monotonic()

    def snapshot(self):
        with self.lock:
            return {
                "ready": self.ready and time.monotonic() - self.issued < 0.8,
                "enabled": self.enabled,
                "issued": time.monotonic(),
                "motors": self.motors,
                "notice": self.notice,
                "recorded": self.recorded,
            }

    def command(self, packet):
        action = packet.get("action")
        client, number = packet.get("client"), packet.get("sequence")
        if not isinstance(client, str) or not 1 <= len(client) <= 80 or type(number) is not int:
            raise ValueError("请求无效")
        with self.lock:
            if client == self.owner and number <= self.sequence:
                return
            if action == "disable":
                self.enabled = False
                self.key = None
                self.notice = "已停止点动"
                if client == self.owner:
                    self.sequence = number
                return
            if action == "release":
                if client == self.owner:
                    self.key = None
                    self.sequence = number
                return
            issued = packet.get("issued")
            if type(issued) not in (int, float) or not math.isfinite(issued):
                raise ValueError("缺少有效的网页状态")
            if not 0 <= time.monotonic() - issued <= 0.55:
                raise ValueError("网页状态已过期")
            if not self.ready or time.monotonic() - self.issued >= 0.8:
                raise ValueError("本车反馈未就绪")
            if action == "enable" and not self.enabled:
                if packet.get("onsite") is not True:
                    raise ValueError("请先确认现场可见且动作范围净空")
                self.enabled = True
                self.owner, self.sequence = client, number
                self.key = None
                self.notice = "已启用，按住单轴按钮点动"
                return
            if action != "jog" or not self.enabled or client != self.owner:
                raise ValueError("当前网页未启用操作")
            key = packet.get("key")
            if not isinstance(key, str) or key not in KEYS:
                raise ValueError("关节按钮无效")
            self.sequence = number
            self.key, self.last_press = key, time.monotonic()

    def image(self, msg):
        if "jpeg" not in msg.format.lower():
            return
        stamp = msg.header.stamp
        with self.lock:
            self.camera = (time.monotonic(), stamp.sec * 10**9 + stamp.nanosec, bytes(msg.data))


class Capture:
    def __init__(self, operator, directory):
        self.operator = operator
        self.directory = directory
        self.next_sample = 0.0
        self.last_frame = None
        self.count = 0

    def observe(self, motors):
        self.operator.publish(motors)
        now = time.monotonic()
        if now < self.next_sample:
            return
        self.next_sample = now + 0.25
        with self.operator.lock:
            frame = self.operator.camera
        row = {"encoder_stamp_ns": time.time_ns(), "motors": motors}
        if frame and now - frame[0] < 0.35 and frame[1] != self.last_frame:
            if abs(row["encoder_stamp_ns"] - frame[1]) <= 350_000_000:
                name = f"frame_{self.count:05d}.jpg"
                (self.directory / name).write_bytes(frame[2])
                row.update(camera_stamp_ns=frame[1], image=name)
                self.last_frame = frame[1]
        with (self.directory / "samples.jsonl").open("a", encoding="utf-8") as log:
            log.write(json.dumps(row, ensure_ascii=False) + "\n")
        self.count += 1
        with self.operator.lock:
            self.operator.recorded = self.count


class Handler(BaseHTTPRequestHandler):
    def send(self, code, content, mime="application/json; charset=utf-8"):
        self.send_response(code)
        self.send_header("Content-Type", mime)
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header(
            "Content-Security-Policy",
            f"default-src 'none'; script-src 'nonce-{self.server.nonce}'; "
            f"style-src 'nonce-{self.server.nonce}'; img-src 'self'; connect-src 'self'; "
            "form-action 'none'; base-uri 'none'; frame-ancestors 'none'",
        )
        self.send_header("Content-Length", str(len(content)))
        self.end_headers()
        self.wfile.write(content)

    def reply(self, code, data):
        self.send(code, json.dumps(data, ensure_ascii=False).encode())

    def valid_host(self):
        return self.headers.get("Host") == self.server.host

    def do_GET(self):
        if not self.valid_host():
            return self.reply(403, {"error": "仅接受本机链接"})
        path = self.path.split("?", 1)[0]
        operator = self.server.operator
        if path == "/":
            return self.send(200, self.server.page, "text/html; charset=utf-8")
        if path == "/api/state":
            return self.reply(200, operator.snapshot())
        if path == "/api/camera.jpg":
            with operator.lock:
                frame = operator.camera
            if frame and time.monotonic() - frame[0] < 1.0:
                return self.send(200, frame[2], "image/jpeg")
        self.reply(404, {"error": "暂时没有数据"})

    def do_POST(self):
        if (
            not self.valid_host()
            or self.path != "/api/control"
            or self.headers.get("Origin") != f"http://{self.server.host}"
            or not secrets.compare_digest(
                self.headers.get("X-Arm-Token", ""), self.server.token
            )
        ):
            return self.reply(403, {"error": "控制请求被拒绝"})
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 < size <= 1024 or self.headers.get("Content-Type") != "application/json":
                raise ValueError("请求格式无效")
            packet = json.loads(self.rfile.read(size))
            if not isinstance(packet, dict):
                raise ValueError("请求无效")
            self.server.operator.command(packet)
        except (ValueError, TimeoutError) as error:
            return self.reply(409, {"error": str(error)})
        self.reply(200, {"ok": True})

    def log_message(self, *_):
        pass


class Server(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def get_request(self):
        connection, address = super().get_request()
        connection.settimeout(1.0)
        return connection, address


def serve(port_number):
    identity()
    device = port()
    station = Station()
    operator = Operator()
    arm = None
    try:
        station.ready()
        station.node.create_subscription(
            CompressedImage,
            "/oakd/rgb/preview/image_raw/compressed",
            operator.image,
            qos_profile_sensor_data,
        )
        with (ROOT / "keyboard.lock").open("a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            arm = Arm(device)
            directory = (
                ROOT / "reports" / datetime.now(timezone.utc).strftime("arm_web_%Y%m%d_%H%M%S")
            )
            directory.mkdir(parents=True)
            capture = Capture(operator, directory)
            with Server(("127.0.0.1", port_number), Handler) as server:
                server.operator = operator
                server.host = f"127.0.0.1:{port_number}"
                server.token, server.nonce = secrets.token_hex(24), secrets.token_hex(24)
                page = (ROOT / "arm_web.html").read_text(encoding="utf-8")
                server.page = (
                    page.replace("__TOKEN__", server.token)
                    .replace("__NONCE__", server.nonce)
                    .encode()
                )
                thread = threading.Thread(target=server.serve_forever, daemon=True)
                thread.start()
                print(f"http://{server.host}/  {directory}", flush=True)
                try:
                    while rclpy.ok():
                        try:
                            rclpy.spin_once(station.node, timeout_sec=0.08)
                            station.verify()
                            operator.publish(arm.sample(require_torque=True))
                            if not operator.closed:
                                manual_jog(arm, station, keys=operator, observe=capture.observe)
                        except (RuntimeError, OSError) as error:
                            operator.publish({}, ready=False)
                            operator.disable(str(error))
                            time.sleep(0.2)
                finally:
                    server.shutdown()
    finally:
        if arm:
            arm.port.closePort()
        station.node.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8092)
    args = parser.parse_args()

    def stop(*_):
        raise KeyboardInterrupt

    for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(signum, stop)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        serve(args.port)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
